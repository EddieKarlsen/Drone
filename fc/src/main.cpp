#include <limits.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drone/sim_imu.h>

#include "airframe.hpp"
#include "commander.hpp"
#include "mixer.hpp"

LOG_MODULE_REGISTER(drone_fc, LOG_LEVEL_INF);

namespace {

constexpr int kNumMotors = airframe::kNumRotors;
constexpr uint32_t kSensorTimeoutMs = 1000;  // logga om sim:en tystnar
constexpr int64_t kLogPeriodUs = 1000000;    // statuslogg 1 Hz (sim-tid)

const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));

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

// Ground truth från sim — finns bara i simulering. Estimatorn använder
// den tills komplementärfiltret finns (PROJECT_GOALS.md fas 1).
struct GroundTruth {
    float quat[4];  // x, y, z, w
    float pos_m[3];
    float vel_m_s[3];
};

struct SensorFrame {
    ImuSample imu;
    GroundTruth truth;
};

struct StateEstimate {
    float attitude_rad[3];  // roll, pitch, yaw
    float rate_rad_s[3];    // roll-, pitch-, yaw-rate (kroppsram)
    float altitude_m;
    float climb_rate_m_s;
    int64_t timestamp_us;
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
K_MSGQ_DEFINE(state_msgq, sizeof(StateEstimate), 4, alignof(StateEstimate));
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

// Kvaternion (x, y, z, w) -> roll/pitch/yaw (ZYX-Euler).
void quat_to_euler(const float q[4], float rpy[3])
{
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    rpy[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    const float sinp = 2.0f * (w * y - z * x);
    rpy[1] = fabsf(sinp) >= 1.0f ? copysignf(float(M_PI) / 2.0f, sinp) : asinf(sinp);
    rpy[2] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

// TODO(fas 1): komplementärfilter på imu.accel/imu.gyro. Använder just nu
// ground truth för attityd/höjd för att isolera kontrollproblemet.
void estimator_thread_fn(void *, void *, void *)
{
    SensorFrame frame;
    while (true) {
        if (k_msgq_get(&sensor_msgq, &frame, K_FOREVER) == 0) {
            StateEstimate state{};
            quat_to_euler(frame.truth.quat, state.attitude_rad);
            for (int i = 0; i < 3; i++) {
                state.rate_rad_s[i] = frame.imu.gyro[i];
            }
            state.altitude_m = frame.truth.pos_m[2];
            state.climb_rate_m_s = frame.truth.vel_m_s[2];
            state.timestamp_us = frame.imu.timestamp_us;
            k_msgq_put(&state_msgq, &state, K_NO_WAIT);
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
    commander::Output o = flight_commander.update({state.timestamp_us, state.attitude_rad[0],
                                                   state.attitude_rad[1], state.altitude_m,
                                                   state.climb_rate_m_s});
    commander::Command cmd;
    if (IS_ENABLED(CONFIG_DRONE_AUTO_MISSION) && mission.step(state.timestamp_us, o.mode, cmd) &&
        flight_commander.request(cmd)) {
        o = flight_commander.output();
    }
    log_mode_change(before, o.mode);

    ControlOutput out{};
    out.timestamp_us = state.timestamp_us;
    out.motors_armed = o.motors_armed;
    // TODO(fas 1): kaskad-PID (rate -> attityd -> höjd) när o.control_active,
    // mot o.altitude_setpoint_m. Nollställ regulatorerna när control_active
    // slår om. Använd state.timestamp_us (sim-tid) för dt, inte k_uptime.
    return out;
}

// Väntar på state från estimatorn. Kommer inget inom
// CONFIG_DRONE_SENSOR_TIMEOUT_MS (väggklocka) räknas sensorerna som borta:
// commandern går till failsafe och motorerna stängs av direkt, utan att
// vänta på nästa sample.
void control_thread_fn(void *, void *, void *)
{
    StateEstimate state;
    int64_t last_log_us = -kLogPeriodUs;
    while (true) {
        if (k_msgq_get(&state_msgq, &state, K_MSEC(CONFIG_DRONE_SENSOR_TIMEOUT_MS)) != 0) {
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
            LOG_INF("t=%lld ms %s rpy=[%d %d %d] mrad alt=%d mm vz=%d mm/s",
                    state.timestamp_us / 1000, commander::mode_name(flight_commander.mode()),
                    log_int(state.attitude_rad[0] * 1000), log_int(state.attitude_rad[1] * 1000),
                    log_int(state.attitude_rad[2] * 1000), log_int(state.altitude_m * 1000),
                    log_int(state.climb_rate_m_s * 1000));
        }

        ControlOutput out{};
        if (IS_ENABLED(CONFIG_DRONE_MIXER_TEST)) {
            // Motortestet går förbi commandern (ingen arm, ingen failsafe).
            out.timestamp_us = state.timestamp_us;
            out.motors_armed = true;
            out.wrench = mixer_test_wrench(state);
        } else {
            out = run_commander(state);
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
K_THREAD_DEFINE(estimator_tid, 1024, estimator_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(control_tid, 1024, control_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(mixer_tid, 1024, mixer_thread_fn, NULL, NULL, NULL, 5, 0, 0);
#pragma GCC diagnostic pop

int main(void)
{
    LOG_INF("drone_fc booting: sensor -> estimator -> control -> mixer");
    return 0;
}
