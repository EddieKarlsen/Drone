#include <limits.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drone/offboard_link.h>
#include <drone/sim_imu.h>
#include <drone/telemetry_link.h>

#include "airframe.hpp"
#include "altitude.hpp"
#include "commander.hpp"
#include "estimator.hpp"
#include "flight_control.hpp"
#include "mixer.hpp"
#include "offboard.hpp"
#include "state.hpp"

LOG_MODULE_REGISTER(drone_fc, LOG_LEVEL_INF);

namespace {

constexpr int kNumMotors = airframe::kNumRotors;
constexpr uint32_t kSensorTimeoutMs = 1000;  // logga om sim:en tystnar
constexpr int64_t kLogPeriodUs = 1000000;    // statuslogg 1 Hz (sim-tid)

const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));
const struct device *const baro = DEVICE_DT_GET(DT_ALIAS(baro0));

// Motor 0..3 i samma ordning som sim:ens thruster_names, se overlay.
#define MOTOR_PWM_SPEC(node_id, prop, idx) PWM_DT_SPEC_GET_BY_IDX(node_id, idx),
const struct pwm_dt_spec motors[] = {
    DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, MOTOR_PWM_SPEC)};
static_assert(ARRAY_SIZE(motors) == kNumMotors, "devicetree ska ha 4 motorer");

struct ImuSample {
    float accel[3];  // specifik kraft, kroppsram, m/s^2
    float gyro[3];   // kroppsram, rad/s
    int64_t timestamp_us;
};

// Ground truth från sim — finns bara i simulering. Estimatorn tar höjd och
// hastighet härifrån, och jämför sina filter mot den.
struct GroundTruth {
    float quat[4];  // x, y, z, w
    float pos_m[3];
    float vel_m_s[3];
};

struct SensorFrame {
    ImuSample imu;
    GroundTruth truth;
};

// Estimator -> control: det regleringen flyger på, plus filtrens egna
// skattningar för telemetrin. De skiljer sig när regleringen flyger på
// facit (CONFIG_DRONE_*_GROUND_TRUTH). NaN = filtret inte initierat.
struct EstimatorOutput {
    StateEstimate state;
    float filter_rpy[3];
    float filter_altitude_m;
    float filter_climb_rate_m_s;
};

// Control -> mixer: önskad kraft/moment i kroppsramen.
struct ControlOutput {
    mixer::Wrench wrench;
    bool motors_armed;  // false: duty 0 på alla motorer, mixern förbigås
    int64_t timestamp_us;
};

const mixer::Mixer<kNumMotors> motor_mixer(airframe::kRotors, airframe::kThrustMinN,
                                           airframe::kThrustMaxN);

K_MSGQ_DEFINE(sensor_msgq, sizeof(SensorFrame), 4, alignof(SensorFrame));
K_MSGQ_DEFINE(state_msgq, sizeof(EstimatorOutput), 4, alignof(EstimatorOutput));
K_MSGQ_DEFINE(control_msgq, sizeof(ControlOutput), 4, alignof(ControlOutput));

K_SEM_DEFINE(imu_drdy_sem, 0, 1);

void imu_drdy_handler(const struct device *, const struct sensor_trigger *)
{
    k_sem_give(&imu_drdy_sem);
}

bool get_floats(enum sensor_channel chan, float *dst, size_t n)
{
    struct sensor_value val[4];
    if (sensor_channel_get(imu, chan, val) != 0) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        dst[i] = sensor_value_to_float(&val[i]);
    }
    return true;
}

// float -> heltal för loggning, utan UB: mättar och visar NaN som INT_MIN.
int log_int(float v)
{
    if (isnan(v)) {
        return INT_MIN;
    }
    return int(fminf(fmaxf(v, -2.0e9f), 2.0e9f));
}

// Väntar på DRDY från IMU:n (i sim: ett nytt state-paket från Isaac Lab,
// vilket gör att hela pipelinen går i takt med fysiksteget).
void sensor_thread_fn(void *, void *, void *)
{
    if (!device_is_ready(imu)) {
        LOG_ERR("IMU %s inte redo", imu->name);
        return;
    }
    static const struct sensor_trigger drdy = {
        .type = SENSOR_TRIG_DATA_READY,
        .chan = SENSOR_CHAN_ALL,
    };
    sensor_trigger_set(imu, &drdy, imu_drdy_handler);

    while (true) {
        if (k_sem_take(&imu_drdy_sem, K_MSEC(kSensorTimeoutMs)) != 0) {
            LOG_INF("väntar på sim ...");
            continue;
        }
        if (sensor_sample_fetch(imu) != 0) {
            continue;
        }

        SensorFrame frame{};
        struct sensor_value t;
        const bool ok =
            get_floats(SENSOR_CHAN_ACCEL_XYZ, frame.imu.accel, 3) &&
            get_floats(SENSOR_CHAN_GYRO_XYZ, frame.imu.gyro, 3) &&
            get_floats(SENSOR_CHAN_GAME_ROTATION_VECTOR, frame.truth.quat, 4) &&
            get_floats(static_cast<sensor_channel>(SENSOR_CHAN_SIM_POS_XYZ), frame.truth.pos_m, 3) &&
            get_floats(static_cast<sensor_channel>(SENSOR_CHAN_SIM_VEL_XYZ), frame.truth.vel_m_s, 3) &&
            sensor_channel_get(imu, static_cast<sensor_channel>(SENSOR_CHAN_SIM_TIME), &t) == 0;
        if (!ok) {
            LOG_WRN_ONCE("kunde inte läsa IMU-kanalerna, samplet hoppas över");
            continue;
        }
        frame.imu.timestamp_us = int64_t(t.val1) * 1000000 + t.val2;

        k_msgq_put(&sensor_msgq, &frame, K_NO_WAIT);
    }
}

estimator::AttitudeFilter attitude_filter{estimator::Config{}};
estimator::AltitudeFilter altitude_filter{estimator::AltitudeConfig{}};
// Horisontell acceleration för attitydfiltrets accelerationskompensation,
// deriverad ur samma hastighet som regleringen flyger på.
estimator::HorizontalAccel accel_xy{estimator::HorizontalAccelConfig{}};
// Loggprefix: syns det "(skugga)" flyger regleringen på facit.
constexpr const char *kAltitudeMode =
    IS_ENABLED(CONFIG_DRONE_ALTITUDE_GROUND_TRUTH) ? " (skugga)" : "";

// Ett nytt barometersampel, om det finns. Barometern går långsammare än
// IMU:n och sample_fetch ger -ENODATA när inget nytt har kommit.
bool read_baro(float &pressure_pa, int64_t &timestamp_us)
{
    if (sensor_sample_fetch(baro) != 0) {
        return false;
    }
    struct sensor_value p, t;
    if (sensor_channel_get(baro, SENSOR_CHAN_PRESS, &p) != 0 ||
        sensor_channel_get(baro, static_cast<sensor_channel>(SENSOR_CHAN_SIM_TIME), &t) != 0) {
        return false;
    }
    pressure_pa = float(sensor_value_to_double(&p) * 1000.0);  // kPa -> Pa
    timestamp_us = int64_t(t.val1) * 1000000 + t.val2;
    return true;
}

// Attityd och rates från komplementärfiltret på gyro och accelerometer
// (estimator.hpp), med accelerationskompensation från den horisontella
// hastigheten (CONFIG_DRONE_ATTITUDE_ACCEL_COMP). Med CONFIG_DRONE_ATTITUDE_GROUND_TRUTH används facit även
// för attityden.
//
// Höjd och vz från höjdfiltret (altitude.hpp) på accelerometern,
// attitydskattningen och barometern. Innan filtret är initierat är de NaN:
// commandern räknar då sensorerna som ogiltiga och armar inte. Med
// CONFIG_DRONE_ALTITUDE_GROUND_TRUTH tas de från facit, och filtret körs i
// skuggläge. Horisontell hastighet kommer alltid från facit (på hårdvara:
// GPS eller optiskt flöde).
void estimator_thread_fn(void *, void *, void *)
{
    SensorFrame frame;
    int64_t last_us = 0;
    int64_t last_log_us = -kLogPeriodUs;
    float max_err_rad = 0.0f;
    float max_alt_err_m = 0.0f;
    float max_vz_err_m_s = 0.0f;
    const bool have_baro = device_is_ready(baro);
    if (!have_baro) {
        LOG_ERR("barometer %s inte redo, höjdfiltret körs inte", baro->name);
    }
    while (true) {
        if (k_msgq_get(&sensor_msgq, &frame, K_FOREVER) == 0) {
            const float dt_s =
                attitude_filter.initialized() ? float(frame.imu.timestamp_us - last_us) * 1e-6f : 0.0f;
            last_us = frame.imu.timestamp_us;
            accel_xy.update(frame.truth.vel_m_s, dt_s);
            const bool comp = IS_ENABLED(CONFIG_DRONE_ATTITUDE_ACCEL_COMP) && accel_xy.valid();
            attitude_filter.update(frame.imu.accel, frame.imu.gyro, dt_s, comp ? accel_xy.accel() : nullptr);

            // Prediktera fram till det här samplet, korrigera sedan med
            // barometern. Initieras först när attityden finns.
            altitude_filter.predict(frame.imu.accel, attitude_filter.quat(), dt_s);
            float pressure_pa;
            int64_t baro_us;
            if (have_baro && attitude_filter.initialized() && read_baro(pressure_pa, baro_us)) {
                altitude_filter.correct(estimator::pressure_to_altitude(pressure_pa), baro_us);
            }

            float truth_rpy[3];
            quat_to_euler(frame.truth.quat, truth_rpy);
            StateEstimate state{};
            if (IS_ENABLED(CONFIG_DRONE_ATTITUDE_GROUND_TRUTH)) {
                for (int i = 0; i < 3; i++) {
                    state.attitude_rad[i] = truth_rpy[i];
                    state.rate_rad_s[i] = frame.imu.gyro[i];
                }
            } else {
                attitude_filter.euler(state.attitude_rad);
                for (int i = 0; i < 3; i++) {
                    state.rate_rad_s[i] = attitude_filter.rate()[i];
                }
            }

            // Skattningsfelet mot facit (bara i sim), största per sekund.
            float est_rpy[3];
            attitude_filter.euler(est_rpy);
            max_err_rad = fmaxf(max_err_rad, fmaxf(fabsf(est_rpy[0] - truth_rpy[0]),
                                                   fabsf(est_rpy[1] - truth_rpy[1])));
            if (altitude_filter.initialized()) {
                max_alt_err_m = fmaxf(max_alt_err_m,
                                      fabsf(altitude_filter.altitude() - frame.truth.pos_m[2]));
                max_vz_err_m_s = fmaxf(max_vz_err_m_s,
                                       fabsf(altitude_filter.climb_rate() - frame.truth.vel_m_s[2]));
            }
            if (frame.imu.timestamp_us - last_log_us >= kLogPeriodUs) {
                last_log_us = frame.imu.timestamp_us;
                const float *b = attitude_filter.gyro_bias();
                LOG_INF("attitydfilter: max fel roll/pitch %d mrad, yaw-fel %d mrad, "
                        "gyrobias [%d %d %d] mrad/s",
                        log_int(max_err_rad * 1000),
                        log_int(control::wrap_pi(est_rpy[2] - truth_rpy[2]) * 1000),
                        log_int(b[0] * 1000), log_int(b[1] * 1000), log_int(b[2] * 1000));
                max_err_rad = 0.0f;
                if (altitude_filter.initialized()) {
                    LOG_INF("höjdfilter%s: h=%d mm (facit %d), max fel h %d mm, "
                            "vz %d mm/s, accelbias %d mm/s², kastade %u", kAltitudeMode,
                            log_int(altitude_filter.altitude() * 1000),
                            log_int(frame.truth.pos_m[2] * 1000), log_int(max_alt_err_m * 1000),
                            log_int(max_vz_err_m_s * 1000),
                            log_int(altitude_filter.accel_bias() * 1000),
                            altitude_filter.rejected());
                } else {
                    LOG_INF("höjdfilter%s: väntar på barometer", kAltitudeMode);
                }
                max_alt_err_m = 0.0f;
                max_vz_err_m_s = 0.0f;
            }

            if (IS_ENABLED(CONFIG_DRONE_ALTITUDE_GROUND_TRUTH)) {
                state.altitude_m = frame.truth.pos_m[2];
                state.climb_rate_m_s = frame.truth.vel_m_s[2];
            } else if (altitude_filter.initialized()) {
                state.altitude_m = altitude_filter.altitude();
                state.climb_rate_m_s = altitude_filter.climb_rate();
            } else {
                state.altitude_m = NAN;
                state.climb_rate_m_s = NAN;
            }
            state.velocity_xy_m_s[0] = frame.truth.vel_m_s[0];
            state.velocity_xy_m_s[1] = frame.truth.vel_m_s[1];
            state.timestamp_us = frame.imu.timestamp_us;

            EstimatorOutput out{};
            out.state = state;
            for (int i = 0; i < 3; i++) {
                out.filter_rpy[i] = attitude_filter.initialized() ? est_rpy[i] : NAN;
            }
            out.filter_altitude_m = altitude_filter.initialized() ? altitude_filter.altitude() : NAN;
            out.filter_climb_rate_m_s = altitude_filter.initialized() ? altitude_filter.climb_rate() : NAN;
            k_msgq_put(&state_msgq, &out, K_NO_WAIT);
        }
    }
}

// Motortest (CONFIG_DRONE_MIXER_TEST): korta pulser av moment kring x, y, z
// och sedan thrust, för att verifiera mixer, rotorlayout och tecken mot
// sim:en. Kör sim:en i viktlöshet (--zero-g) så att marken inte stör.
// Förväntat: roll+/pitch+/yaw+ ger positiv ändring av gyro x/y/z, och
// thrust ger positiv vz.
mixer::Wrench mixer_test_wrench(const StateEstimate &state)
{
    struct Phase {
        const char *name;
        mixer::Wrench pulse;
    };
    static const Phase phases[] = {
        {"roll+", {0.0f, {0.1f, 0.0f, 0.0f}}},
        {"pitch+", {0.0f, {0.0f, 0.1f, 0.0f}}},
        {"yaw+", {0.0f, {0.0f, 0.0f, 0.1f}}},
        {"thrust", {4.0f, {0.0f, 0.0f, 0.0f}}},
    };
    constexpr int64_t kStartUs = 1000000;   // låt sim:en sätta sig först
    constexpr int64_t kPhaseUs = 2000000;
    constexpr int64_t kPulseUs = 200000;
    static int64_t t0_us = -1;
    static float rate_before[3];
    static float vz_before;
    static int logged = -1;

    if (t0_us < 0) {
        t0_us = state.timestamp_us;
        LOG_INF("motortest: start om %lld ms", kStartUs / 1000);
    }
    const int64_t t = state.timestamp_us - t0_us - kStartUs;
    const int idx = t < 0 ? -1 : int(t / kPhaseUs);
    if (idx < 0 || idx >= int(ARRAY_SIZE(phases))) {
        if (idx == int(ARRAY_SIZE(phases)) && logged < idx) {
            logged = idx;
            LOG_INF("motortest: klart");
        }
        return {};
    }
    const Phase &ph = phases[idx];
    const int64_t t_in = t - int64_t(idx) * kPhaseUs;

    if (t_in < kPulseUs && logged < idx * 2) {
        logged = idx * 2;
        for (int a = 0; a < 3; a++) {
            rate_before[a] = state.rate_rad_s[a];
        }
        vz_before = state.climb_rate_m_s;
        float f[kNumMotors];
        motor_mixer.mix(ph.pulse, f);
        LOG_INF("motortest %s: thrust per motor [%d %d %d %d] mN", ph.name, int(f[0] * 1000),
                int(f[1] * 1000), int(f[2] * 1000), int(f[3] * 1000));
    }
    if (t_in < kPulseUs) {
        return ph.pulse;
    }
    if (logged < idx * 2 + 1) {
        logged = idx * 2 + 1;
        LOG_INF("motortest %s: Δgyro=[%d %d %d] mrad/s Δvz=%d mm/s", ph.name,
                int((state.rate_rad_s[0] - rate_before[0]) * 1000),
                int((state.rate_rad_s[1] - rate_before[1]) * 1000),
                int((state.rate_rad_s[2] - rate_before[2]) * 1000),
                int((state.climb_rate_m_s - vz_before) * 1000));
    }
    return {};
}

commander::Commander flight_commander{commander::Config{}};
commander::Mission mission{commander::Mission::Config{}};
control::FlightController flight_controller{control::default_config()};
offboard::Receiver offboard_receiver{offboard::Config{}};
bool control_was_active = false;
int64_t last_control_us = 0;

// Nya paket från planeraren, mottagna nu (FC-tid). Offboard-transporten
// finns bara när den är konfigurerad (i sim: UDP).
void poll_offboard(int64_t now_us)
{
#ifdef CONFIG_DRONE_OFFBOARD_UDP
    struct offboard_packet pkt;
    while (k_msgq_get(&offboard_msgq, &pkt, K_NO_WAIT) == 0) {
        const offboard::Packet p = {{pkt.velocity_xy[0], pkt.velocity_xy[1]}, pkt.altitude_m, pkt.yaw_rad};
        if (offboard_receiver.receive(p, now_us)) {
            if (offboard_receiver.received() == 1) {
                LOG_INF("offboard: första börvärdet");
            }
        } else if (offboard_receiver.rejected() % 100 == 1) {
            LOG_WRN("ogiltigt offboard-paket kastat, %u totalt", offboard_receiver.rejected());
        }
    }
#else
    ARG_UNUSED(now_us);
#endif
}

void log_mode_change(commander::Mode from, commander::Mode to)
{
    if (from == to) {
        return;
    }
    if (to == commander::Mode::kFailsafe) {
        LOG_WRN("läge %s -> FAILSAFE (%s), motorerna av", commander::mode_name(from),
                commander::fault_name(flight_commander.fault()));
    } else {
        LOG_INF("läge %s -> %s", commander::mode_name(from), commander::mode_name(to));
    }
}

// Commander + uppdrag för ett sample. Returnerar vad mixern ska göra.
ControlOutput run_commander(const StateEstimate &state)
{
    const commander::Mode before = flight_commander.mode();
    // Thrusten från förra reglersteget, för landningsdetekteringen.
    const float thrust_n = control_was_active ? flight_controller.thrust_n() : 0.0f;
    poll_offboard(state.timestamp_us);
    const commander::OffboardSetpoint sp = offboard_receiver.setpoint(state.timestamp_us);
    commander::Output o = flight_commander.update({state.timestamp_us, state.attitude_rad[0],
                                                   state.attitude_rad[1], state.altitude_m,
                                                   state.climb_rate_m_s, thrust_n},
                                                  sp);
    commander::Command cmd;
    if (IS_ENABLED(CONFIG_DRONE_AUTO_MISSION) &&
        mission.step(state.timestamp_us, o.mode, cmd, sp.valid) && flight_commander.request(cmd)) {
        o = flight_commander.output();
    }
    log_mode_change(before, o.mode);

    ControlOutput out{};
    out.timestamp_us = state.timestamp_us;
    out.motors_armed = o.motors_armed;
    if (o.control_active) {
        // dt från sim-tid: sim och FC går i lockstep men inte i realtid.
        // Första steget efter att regleringen slagits på har inget dt.
        float dt_s = 0.0f;
        if (!control_was_active) {
            flight_controller.reset(state.attitude_rad[2]);
        } else {
            dt_s = float(state.timestamp_us - last_control_us) * 1e-6f;
        }
        last_control_us = state.timestamp_us;
        const control::Setpoint csp = {o.altitude_setpoint_m,
                                       {o.velocity_setpoint_m_s[0], o.velocity_setpoint_m_s[1]},
                                       o.offboard, o.yaw_setpoint_rad};
        out.wrench = flight_controller.update(state, csp, dt_s);
    }
    control_was_active = o.control_active;
    return out;
}

// Ett telemetripaket per reglersteg (telemetry_link.h), före motorpaketet.
void send_telemetry(const EstimatorOutput &est, const ControlOutput &out)
{
#ifdef CONFIG_DRONE_TELEMETRY_UDP
    const commander::Output o = flight_commander.output();
    struct telemetry_packet pkt = {};
    pkt.timestamp_us = uint64_t(est.state.timestamp_us);
    pkt.mode = uint8_t(o.mode);
    pkt.fault = uint8_t(flight_commander.fault());
    pkt.flags = uint8_t((out.motors_armed ? TELEMETRY_FLAG_ARMED : 0) |
                        (IS_ENABLED(CONFIG_DRONE_ATTITUDE_GROUND_TRUTH) ? TELEMETRY_FLAG_ATTITUDE_GT : 0) |
                        (IS_ENABLED(CONFIG_DRONE_ALTITUDE_GROUND_TRUTH) ? TELEMETRY_FLAG_ALTITUDE_GT : 0));
    for (int i = 0; i < 3; i++) {
        pkt.filter_rpy[i] = est.filter_rpy[i];
    }
    pkt.filter_altitude_m = est.filter_altitude_m;
    pkt.filter_climb_rate_m_s = est.filter_climb_rate_m_s;
    pkt.altitude_setpoint_m = o.altitude_setpoint_m;
    pkt.velocity_setpoint_xy[0] = o.velocity_setpoint_m_s[0];
    pkt.velocity_setpoint_xy[1] = o.velocity_setpoint_m_s[1];
    pkt.yaw_setpoint_rad = o.yaw_setpoint_rad;
    pkt.thrust_n = o.control_active ? flight_controller.thrust_n() : 0.0f;
    pkt.climb_setpoint_m_s = o.control_active ? flight_controller.climb_setpoint_m_s() : 0.0f;
    telemetry_send(&pkt);
#else
    ARG_UNUSED(est);
    ARG_UNUSED(out);
#endif
}

// Väntar på state från estimatorn. Kommer inget inom
// CONFIG_DRONE_SENSOR_TIMEOUT_MS (väggklocka) räknas sensorerna som borta:
// commandern går till failsafe och motorerna stängs av direkt, utan att
// vänta på nästa sample.
void control_thread_fn(void *, void *, void *)
{
    EstimatorOutput est;
    const StateEstimate &state = est.state;
    int64_t last_log_us = -kLogPeriodUs;
    while (true) {
        if (k_msgq_get(&state_msgq, &est, K_MSEC(CONFIG_DRONE_SENSOR_TIMEOUT_MS)) != 0) {
            const commander::Mode before = flight_commander.mode();
            const commander::Output o = flight_commander.sensor_timeout();
            if (o.mode != before) {
                log_mode_change(before, o.mode);
                const ControlOutput off{};
                k_msgq_put(&control_msgq, &off, K_NO_WAIT);
            }
            continue;
        }
        if (state.timestamp_us - last_log_us >= kLogPeriodUs) {
            last_log_us = state.timestamp_us;
            const commander::Output o = flight_commander.output();
            LOG_INF("t=%lld ms %s rpy=[%d %d %d] mrad alt=%d/%d mm vz=%d mm/s vxy=[%d %d] mm/s "
                    "thrust=%d mN",
                    state.timestamp_us / 1000, commander::mode_name(o.mode),
                    log_int(state.attitude_rad[0] * 1000), log_int(state.attitude_rad[1] * 1000),
                    log_int(state.attitude_rad[2] * 1000), log_int(state.altitude_m * 1000),
                    log_int(o.altitude_setpoint_m * 1000), log_int(state.climb_rate_m_s * 1000),
                    log_int(state.velocity_xy_m_s[0] * 1000), log_int(state.velocity_xy_m_s[1] * 1000),
                    o.control_active ? log_int(flight_controller.thrust_n() * 1000) : 0);
            if (o.offboard) {
                LOG_INF("offboard: vsp=[%d %d] mm/s yaw_sp=%d mrad", log_int(o.velocity_setpoint_m_s[0] * 1000),
                        log_int(o.velocity_setpoint_m_s[1] * 1000), log_int(o.yaw_setpoint_rad * 1000));
            }
        }

        ControlOutput out{};
        if (IS_ENABLED(CONFIG_DRONE_MIXER_TEST)) {
            // Motortestet går förbi commandern (ingen arm, ingen failsafe).
            out.timestamp_us = state.timestamp_us;
            out.motors_armed = true;
            out.wrench = mixer_test_wrench(state);
        } else {
            out = run_commander(state);
            send_telemetry(est, out);
        }
        k_msgq_put(&control_msgq, &out, K_NO_WAIT);
    }
}

// Kraft/moment -> thrust per rotor (mixer.hpp) -> duty (airframe.hpp) -> PWM.
void mixer_thread_fn(void *, void *, void *)
{
    if (!motor_mixer.valid()) {
        LOG_ERR("airframe-geometrin går inte att invertera");
        return;
    }
    for (const auto &m : motors) {
        if (!pwm_is_ready_dt(&m)) {
            LOG_ERR("motor-PWM %s inte redo", m.dev->name);
            return;
        }
    }

    ControlOutput in;
    while (true) {
        if (k_msgq_get(&control_msgq, &in, K_FOREVER) == 0) {
            // Disarmad: duty 0 direkt. Mixern skulle annars lyfta thrusten
            // för att kunna ge ett begärt moment, och motorerna snurra.
            float duty[kNumMotors] = {};
            if (in.motors_armed) {
                float thrust_n[kNumMotors];
                motor_mixer.mix(in.wrench, thrust_n);
                for (int i = 0; i < kNumMotors; i++) {
                    duty[i] = fminf(fmaxf(airframe::thrust_to_duty(thrust_n[i]), 0.0f), 1.0f);
                }
            }
            // Skrivs i ordning 0..3: sim-PWM:en skickar paketet på sista kanalen.
            for (int i = 0; i < kNumMotors; i++) {
                pwm_set_pulse_dt(&motors[i], uint32_t(duty[i] * float(motors[i].period)));
            }
        }
    }
}

}  // namespace

// K_THREAD_DEFINE gör en C-cast av entry-funktionen inuti Zephyr-makrot.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
K_THREAD_DEFINE(sensor_tid, 2048, sensor_thread_fn, NULL, NULL, NULL, 5, 0, 0);
// Estimatorn loggar skattningsfelet en gång per sekund (samma skäl som
// control nedan).
K_THREAD_DEFINE(estimator_tid, 2048, estimator_thread_fn, NULL, NULL, NULL, 5, 0, 0);
// Control: regulatorkedjan är ca 500 byte (-fstack-usage), och
// LOG_MODE_IMMEDIATE formaterar loggraderna i den här tråden (240+ byte
// till). 1024 blir för snålt på riktig hårdvara. På native_sim går det inte
// att mäta: trådarna kör på värdens pthread-stackar.
K_THREAD_DEFINE(control_tid, 2048, control_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(mixer_tid, 1024, mixer_thread_fn, NULL, NULL, NULL, 5, 0, 0);
#pragma GCC diagnostic pop

int main(void)
{
    LOG_INF("drone_fc booting: sensor -> estimator -> control -> mixer");
    return 0;
}
