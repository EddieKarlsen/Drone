#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "airframe.hpp"
#include "commander.hpp"
#include "estimator.hpp"
#include "flight_control.hpp"
#include "mixer.hpp"
#include "state.hpp"

namespace {

constexpr float kDt = 0.01f;
constexpr float kG = 9.81f;
constexpr float kDeg = float(M_PI) / 180.0f;
constexpr float kHoverThrust = airframe::kMassKg * kG;

StateEstimate level(float alt = 1.0f)
{
    StateEstimate s{};
    s.altitude_m = alt;
    return s;
}

}  // namespace

ZTEST_SUITE(control, NULL, NULL, NULL, NULL, NULL);

// --- Enhetstester --------------------------------------------------------------

ZTEST(control, test_wrap_pi)
{
    zassert_within(control::wrap_pi(0.0f), 0.0f, 1e-6f);
    zassert_within(control::wrap_pi(3.0f * float(M_PI) / 2.0f), -float(M_PI) / 2.0f, 1e-5f);
    zassert_within(control::wrap_pi(-3.0f * float(M_PI) / 2.0f), float(M_PI) / 2.0f, 1e-5f);
    zassert_within(control::wrap_pi(7.0f * float(M_PI)), -float(M_PI), 1e-4f);
    zassert_within(control::wrap_pi(NAN), 0.0f, 1e-6f);
}

// I jämvikt (nivå, på höjden, stilla) ska thrusten bära exakt vikten.
ZTEST(control, test_hover_thrust_is_weight)
{
    control::FlightController fc(control::default_config());
    fc.reset(0.0f);
    const mixer::Wrench w = fc.update(level(), 1.0f, kDt);
    zassert_within(w.thrust_n, kHoverThrust, 1e-3f);
    for (float t : w.torque_nm) {
        zassert_within(t, 0.0f, 1e-6f);
    }
}

ZTEST(control, test_climb_setpoint_is_limited)
{
    const control::Config cfg = control::default_config();
    control::FlightController fc(cfg);
    fc.reset(0.0f);
    fc.update(level(0.0f), 10.0f, kDt);
    zassert_within(fc.climb_setpoint_m_s(), cfg.max_climb_m_s, 1e-6f);
    zassert_true(fc.thrust_n() > kHoverThrust, "ska stiga");
    fc.update(level(10.0f), 0.0f, kDt);
    zassert_within(fc.climb_setpoint_m_s(), -cfg.max_descent_m_s, 1e-6f);
}

ZTEST(control, test_tilt_compensation)
{
    control::FlightController fc(control::default_config());
    fc.reset(0.0f);
    StateEstimate s = level();
    s.attitude_rad[0] = 30.0f * kDeg;
    zassert_within(fc.update(s, 1.0f, kDt).thrust_n, kHoverThrust / cosf(30.0f * kDeg), 1e-2f);
    // Över 60° växer inte kompensationen mer (×2).
    s.attitude_rad[0] = 80.0f * kDeg;
    zassert_within(fc.update(s, 1.0f, kDt).thrust_n, 2.0f * kHoverThrust, 1e-2f);
}

// Tecknen: en lutning eller rotation åt ena hållet ska ge moment åt det andra.
ZTEST(control, test_torque_opposes_attitude_error)
{
    for (int axis = 0; axis < 3; axis++) {
        control::FlightController fc(control::default_config());
        fc.reset(0.0f);
        StateEstimate s = level();
        s.attitude_rad[axis] = 0.1f;
        const mixer::Wrench w = fc.update(s, 1.0f, kDt);
        zassert_true(w.torque_nm[axis] < 0.0f, "axel %d: %f", axis, double(w.torque_nm[axis]));
    }
}

// Hastighetsloopen: rör sig drönaren åt ett håll ska den luta mot det
// andra. Med kroppens z upp ger positiv pitch thrust mot +x och positiv
// roll thrust mot -y (vid yaw 0).
ZTEST(control, test_velocity_hold_tilts_against_motion)
{
    const struct {
        float vx, vy, yaw;
        int axis;      // 0 = roll, 1 = pitch
        float sign;    // förväntat tecken på momentet
    } cases[] = {
        {1.0f, 0.0f, 0.0f, 1, -1.0f},   // +x -> pitch ner (mot -x)
        {0.0f, 1.0f, 0.0f, 0, +1.0f},   // +y -> roll upp (thrust mot -y)
        // Kurs 90°: världens +x är drönarens högersida (-y i kroppen).
        {1.0f, 0.0f, float(M_PI) / 2.0f, 0, -1.0f},
    };
    for (const auto &c : cases) {
        control::FlightController fc(control::default_config());
        fc.reset(c.yaw);
        StateEstimate s = level();
        s.attitude_rad[2] = c.yaw;
        s.velocity_xy_m_s[0] = c.vx;
        s.velocity_xy_m_s[1] = c.vy;
        const mixer::Wrench w = fc.update(s, 1.0f, kDt);
        zassert_true(w.torque_nm[c.axis] * c.sign > 0.0f, "v=(%f, %f) yaw=%f axel %d: %f",
                     double(c.vx), double(c.vy), double(c.yaw), c.axis, double(w.torque_nm[c.axis]));
        zassert_within(w.torque_nm[1 - c.axis], 0.0f, 1e-4f);
    }
}

// Tilt-börvärdet ska begränsas även vid stor hastighet, på båda axlarna.
ZTEST(control, test_tilt_setpoint_is_limited)
{
    const control::Config cfg = control::default_config();
    control::FlightController fc(cfg);
    fc.reset(0.0f);
    StateEstimate s = level();
    s.velocity_xy_m_s[0] = -100.0f;  // vill pitcha framåt
    s.velocity_xy_m_s[1] = -100.0f;  // vill rolla mot -y, alltså negativ roll
    s.attitude_rad[1] = cfg.max_tilt_rad;   // redan vid gränsen
    s.attitude_rad[0] = -cfg.max_tilt_rad;
    const mixer::Wrench w = fc.update(s, 1.0f, kDt);
    zassert_within(w.torque_nm[0], 0.0f, 1e-3f, "roll %f", double(w.torque_nm[0]));
    zassert_within(w.torque_nm[1], 0.0f, 1e-3f, "pitch %f", double(w.torque_nm[1]));
}

// Yaw-felet ska ta kortaste vägen runt: från -179° till +179° är det 2°
// bakåt, inte 358° framåt.
ZTEST(control, test_yaw_error_wraps)
{
    control::FlightController fc(control::default_config());
    fc.reset(179.0f * kDeg);
    StateEstimate s = level();
    s.attitude_rad[2] = -179.0f * kDeg;
    const mixer::Wrench w = fc.update(s, 1.0f, kDt);
    zassert_true(w.torque_nm[2] < 0.0f, "yaw-moment %f", double(w.torque_nm[2]));
    zassert_true(fabsf(w.torque_nm[2]) < 0.01f, "litet fel ska ge litet moment");
}

// Stort vinkelfel: rate-börvärdet ska begränsas. Roterar drönaren redan
// med max-rate åt rätt håll ska det inte komma något extra moment.
ZTEST(control, test_rate_setpoint_is_limited)
{
    const control::Config cfg = control::default_config();
    control::FlightController fc(cfg);
    fc.reset(0.0f);
    StateEstimate s = level();
    s.attitude_rad[0] = -1.0f;  // kp·fel = 4 rad/s, över gränsen 3
    s.rate_rad_s[0] = cfg.max_rate_rad_s[0];
    zassert_within(fc.update(s, 1.0f, kDt).torque_nm[0], 0.0f, 1e-3f);
}

ZTEST(control, test_reset_clears_state)
{
    control::FlightController fc(control::default_config());
    fc.reset(0.0f);
    // Litet höjdfel: P-delen mättar inte, så climb-I:n byggs upp.
    StateEstimate s = level(0.9f);
    s.rate_rad_s[1] = 1.0f;
    for (int i = 0; i < 200; i++) {
        fc.update(s, 1.0f, kDt);
    }
    zassert_true(fc.thrust_n() > kHoverThrust + 1.0f, "I ska ha byggts upp");
    fc.reset(0.0f);
    const mixer::Wrench w = fc.update(level(), 1.0f, kDt);
    zassert_within(w.thrust_n, kHoverThrust, 1e-3f, "climb-I ska vara nollställd");
    zassert_within(w.torque_nm[1], 0.0f, 1e-6f, "rate-I ska vara nollställd");
}

ZTEST(control, test_non_finite_state_gives_finite_wrench)
{
    control::FlightController fc(control::default_config());
    fc.reset(0.0f);
    fc.update(level(), 1.0f, kDt);
    StateEstimate s = level();
    s.attitude_rad[0] = NAN;
    s.rate_rad_s[2] = INFINITY;
    s.altitude_m = NAN;
    const mixer::Wrench w = fc.update(s, 1.0f, kDt);
    zassert_true(isfinite(w.thrust_n));
    for (float t : w.torque_nm) {
        zassert_true(isfinite(t));
    }
}

// --- Closed loop: 6-DOF-modell -------------------------------------------------
//
// Stel kropp med kvaternion-attityd och gyroskopiska termer, fyra motorer
// som i Isaac (första ordningens fördröjning på varvtalet, √thrust, 80 ms
// upp och 5 ms ner), allokering från airframe.hpp och en plan mark vid z = 0.

namespace {

struct Quad {
    float pos[3] = {};
    float vel[3] = {};
    float q[4] = {0.0f, 0.0f, 0.0f, 1.0f};  // x, y, z, w (kropp -> värld)
    float w[3] = {};                       // kroppsram
    float thrust[airframe::kNumRotors] = {};
    float mass_kg = airframe::kMassKg;
    float tau_up_s = 0.08f;
    float disturbance_nm[3] = {0.02f, -0.015f, 0.01f};
    float acc_w[3] = {};  // verklig acceleration senaste delsteget (värld)

    // IMU-fel: konstant gyrobias och vitt brus (standardavvikelse).
    float gyro_bias[3] = {};
    float gyro_noise = 0.005f;   // rad/s
    float accel_noise = 0.05f;   // m/s²
    uint32_t rng = 12345u;

    void step(const float (&cmd)[airframe::kNumRotors], float dt)
    {
        constexpr int kSub = 10;
        const float h = dt / kSub;
        for (int k = 0; k < kSub; k++) {
            substep(cmd, h);
        }
    }

    void substep(const float (&cmd)[airframe::kNumRotors], float h)
    {
        float total = 0.0f;
        float tq[3] = {disturbance_nm[0], disturbance_nm[1], disturbance_nm[2]};
        for (int i = 0; i < airframe::kNumRotors; i++) {
            const float target = fminf(fmaxf(cmd[i], airframe::kThrustMinN), airframe::kThrustMaxN);
            const float tau = target > thrust[i] ? tau_up_s : 0.005f;
            float rpm = sqrtf(thrust[i]);
            rpm += (sqrtf(target) - rpm) * h / tau;
            thrust[i] = rpm * rpm;
            const airframe::Rotor &r = airframe::kRotors[i];
            total += thrust[i];
            tq[0] += r.y_m * thrust[i];
            tq[1] += -r.x_m * thrust[i];
            tq[2] += r.yaw_coeff * thrust[i];
        }

        // ω' = I⁻¹ (τ - ω × Iω)
        const float *in = airframe::kInertiaKgM2;
        const float iw[3] = {in[0] * w[0], in[1] * w[1], in[2] * w[2]};
        const float gyro[3] = {w[1] * iw[2] - w[2] * iw[1], w[2] * iw[0] - w[0] * iw[2],
                               w[0] * iw[1] - w[1] * iw[0]};
        for (int a = 0; a < 3; a++) {
            w[a] += (tq[a] - gyro[a]) / in[a] * h;
        }

        // q' = ½ q ⊗ (ω, 0)
        const float x = q[0], y = q[1], z = q[2], qw = q[3];
        const float dq[4] = {
            0.5f * (qw * w[0] + y * w[2] - z * w[1]),
            0.5f * (qw * w[1] + z * w[0] - x * w[2]),
            0.5f * (qw * w[2] + x * w[1] - y * w[0]),
            0.5f * (-x * w[0] - y * w[1] - z * w[2]),
        };
        float n = 0.0f;
        for (int i = 0; i < 4; i++) {
            q[i] += dq[i] * h;
            n += q[i] * q[i];
        }
        n = sqrtf(n);
        for (float &c : q) {
            c /= n;
        }

        // Kroppens z-axel i världen = tredje kolumnen i R(q).
        const float zb[3] = {2.0f * (q[0] * q[2] + q[3] * q[1]), 2.0f * (q[1] * q[2] - q[3] * q[0]),
                             1.0f - 2.0f * (q[0] * q[0] + q[1] * q[1])};
        for (int a = 0; a < 3; a++) {
            acc_w[a] = total * zb[a] / mass_kg - (a == 2 ? kG : 0.0f);
            vel[a] += acc_w[a] * h;
            pos[a] += vel[a] * h;
        }
        // Marken: står still, plant.
        if (pos[2] <= 0.0f) {
            pos[2] = 0.0f;
            if (vel[2] < 0.0f) {
                for (int a = 0; a < 3; a++) {
                    vel[a] = 0.0f;
                    w[a] = 0.0f;
                    acc_w[a] = 0.0f;
                }
                q[0] = q[1] = 0.0f;
                n = sqrtf(q[2] * q[2] + q[3] * q[3]);
                q[2] /= n;
                q[3] /= n;
            }
        }
    }

    // Ungefär normalfördelat brus (summa av fyra likformiga), deterministiskt.
    float noise(float stddev)
    {
        float sum = 0.0f;
        for (int i = 0; i < 4; i++) {
            rng = rng * 1664525u + 1013904223u;
            sum += float(rng >> 8) / float(1u << 24);
        }
        return (sum - 2.0f) / 0.5774f * stddev;
    }

    // Vad IMU:n mäter: gyro = ω + bias + brus, accel = specifik kraft
    // R(q)ᵀ·(a + g·ẑ) + brus. I luften är det bara thrusten längs kroppens z
    // (inget luftmotstånd), precis som i Isaac.
    void imu(float gyro[3], float accel[3])
    {
        const float x = q[0], y = q[1], z = q[2], qw = q[3];
        const float f[3] = {acc_w[0], acc_w[1], acc_w[2] + kG};
        const float col[3][3] = {
            {1.0f - 2.0f * (y * y + z * z), 2.0f * (x * y + qw * z), 2.0f * (x * z - qw * y)},
            {2.0f * (x * y - qw * z), 1.0f - 2.0f * (x * x + z * z), 2.0f * (y * z + qw * x)},
            {2.0f * (x * z + qw * y), 2.0f * (y * z - qw * x), 1.0f - 2.0f * (x * x + y * y)},
        };
        for (int a = 0; a < 3; a++) {
            gyro[a] = w[a] + gyro_bias[a] + noise(gyro_noise);
            accel[a] = col[a][0] * f[0] + col[a][1] * f[1] + col[a][2] * f[2] + noise(accel_noise);
        }
    }

    StateEstimate estimate(int64_t t_us) const
    {
        StateEstimate s{};
        quat_to_euler(q, s.attitude_rad);
        for (int a = 0; a < 3; a++) {
            s.rate_rad_s[a] = w[a];
        }
        s.altitude_m = pos[2];
        s.climb_rate_m_s = vel[2];
        s.velocity_xy_m_s[0] = vel[0];
        s.velocity_xy_m_s[1] = vel[1];
        s.timestamp_us = t_us;
        return s;
    }
};

struct FlightLog {
    bool reached_hover = false;
    float max_alt_m = 0.0f;
    float hover_alt_err_m = 0.0f;  // största |fel| efter 1 s i HOVER
    float hover_tilt_rad = 0.0f;
    float max_tilt_rad = 0.0f;
    float yaw_drift_rad = 0.0f;
    float drift_xy_m = 0.0f;
    float est_err_rad = 0.0f;  // största roll/pitch-fel i skattningen
    bool failsafe = false;
};

// Samma kedja som FC:n: (filter ->) commander + uppdrag -> regulator ->
// mixer -> duty, mot modellen. Med use_filter kommer attityd och rates
// från komplementärfiltret på modellens IMU, annars från facit. Loggen
// bedömer alltid den verkliga flygningen.
FlightLog fly_mission(Quad &quad, float duration_s, bool use_filter = false)
{
    estimator::AttitudeFilter filter{estimator::Config{}};
    commander::Commander cmdr{commander::Config{}};
    commander::Mission mission{commander::Mission::Config{}};
    control::FlightController ctrl(control::default_config());
    const mixer::Mixer<airframe::kNumRotors> mix(airframe::kRotors, airframe::kThrustMinN,
                                                 airframe::kThrustMaxN);
    FlightLog log;
    bool was_active = false;
    int64_t hover_since_us = -1;
    const int steps = int(duration_s / kDt);

    for (int k = 1; k <= steps; k++) {
        const int64_t t_us = int64_t(k) * 10000;
        const StateEstimate truth = quad.estimate(t_us);
        StateEstimate s = truth;
        if (use_filter) {
            float gyro[3], accel[3];
            quad.imu(gyro, accel);
            filter.update(accel, gyro, kDt);
            filter.euler(s.attitude_rad);
            for (int a = 0; a < 3; a++) {
                s.rate_rad_s[a] = filter.rate()[a];
            }
        }
        commander::Output o = cmdr.update({t_us, s.attitude_rad[0], s.attitude_rad[1], s.altitude_m,
                                           s.climb_rate_m_s});
        commander::Command cmd;
        if (mission.step(t_us, o.mode, cmd) && cmdr.request(cmd)) {
            o = cmdr.output();
        }

        mixer::Wrench w{};
        if (o.control_active) {
            if (!was_active) {
                ctrl.reset(s.attitude_rad[2]);
            }
            w = ctrl.update(s, o.altitude_setpoint_m, was_active ? kDt : 0.0f);
        }
        was_active = o.control_active;

        float f[airframe::kNumRotors] = {};
        if (o.motors_armed) {
            mix.mix(w, f);
        }
        quad.step(f, kDt);

        const float tilt = fmaxf(fabsf(truth.attitude_rad[0]), fabsf(truth.attitude_rad[1]));
        log.max_alt_m = fmaxf(log.max_alt_m, truth.altitude_m);
        log.max_tilt_rad = fmaxf(log.max_tilt_rad, tilt);
        log.yaw_drift_rad = fmaxf(log.yaw_drift_rad, fabsf(truth.attitude_rad[2]));
        log.est_err_rad = fmaxf(log.est_err_rad, fmaxf(fabsf(s.attitude_rad[0] - truth.attitude_rad[0]),
                                                       fabsf(s.attitude_rad[1] - truth.attitude_rad[1])));
        log.drift_xy_m = fmaxf(log.drift_xy_m, sqrtf(quad.pos[0] * quad.pos[0] + quad.pos[1] * quad.pos[1]));
        log.failsafe |= o.mode == commander::Mode::kFailsafe;
        if (o.mode == commander::Mode::kHover) {
            log.reached_hover = true;
            if (hover_since_us < 0) {
                hover_since_us = t_us;
            }
            if (t_us - hover_since_us > 1000000) {
                log.hover_alt_err_m = fmaxf(log.hover_alt_err_m, fabsf(truth.altitude_m - o.altitude_setpoint_m));
                log.hover_tilt_rad = fmaxf(log.hover_tilt_rad, tilt);
            }
        }
    }
    zassert_true(mission.done(), "uppdraget ska vara klart");
    zassert_equal(cmdr.mode(), commander::Mode::kDisarmed, "läge %s", commander::mode_name(cmdr.mode()));
    return log;
}

void check_flight(const FlightLog &log, const char *name, float max_yaw_rad = 5.0f * kDeg)
{
    TC_PRINT("%s: topp %d mm, hover-fel %d mm, hover-lutning %d mrad, max lutning %d mrad, "
             "yaw %d mrad, drift %d mm, skattningsfel %d mrad\n",
             name, int(log.max_alt_m * 1000), int(log.hover_alt_err_m * 1000),
             int(log.hover_tilt_rad * 1000), int(log.max_tilt_rad * 1000),
             int(log.yaw_drift_rad * 1000), int(log.drift_xy_m * 1000), int(log.est_err_rad * 1000));
    zassert_false(log.failsafe, "%s: failsafe", name);
    zassert_true(log.reached_hover, "%s: nådde aldrig HOVER", name);
    zassert_true(log.max_alt_m < 1.15f, "%s: översläng", name);
    zassert_true(log.hover_alt_err_m < 0.05f, "%s: höjdfel i hover", name);
    zassert_true(log.hover_tilt_rad < 3.0f * kDeg, "%s: lutning i hover", name);
    zassert_true(log.max_tilt_rad < 10.0f * kDeg, "%s: lutning under flygningen", name);
    zassert_true(log.yaw_drift_rad < max_yaw_rad, "%s: yaw-drift", name);
    zassert_true(log.drift_xy_m < 0.5f, "%s: glidning i x/y", name);
}

}  // namespace

// Hela fas 1-uppdraget: arm, takeoff till 1 m, hover 5 s, land, disarm.
ZTEST(control, test_closed_loop_mission)
{
    Quad quad;
    check_flight(fly_mission(quad, 20.0f), "nominell");
}

// Robusthet: modellen avviker från det regulatorn tror (tyngre, långsammare
// motorer, större störning). Ska fortfarande klara uppdraget.
ZTEST(control, test_closed_loop_mission_robust)
{
    Quad quad;
    quad.mass_kg = 1.2f * airframe::kMassKg;
    quad.tau_up_s = 0.1f;
    quad.disturbance_nm[0] = 0.05f;
    quad.disturbance_nm[1] = -0.05f;
    check_flight(fly_mission(quad, 20.0f), "robust");
}

// Med komplementärfiltret i loopen: attityden skattas från modellens
// gyro och accelerometer (med brus) i stället för att tas från facit.
ZTEST(control, test_closed_loop_mission_with_filter)
{
    Quad quad;
    const FlightLog log = fly_mission(quad, 20.0f, true);
    check_flight(log, "filter");
    zassert_true(log.est_err_rad < 2.0f * kDeg, "skattningsfel %f", double(log.est_err_rad));
}

// Filter + avvikande modell + gyrobias. Yaw-biasen kan filtret inte
// skatta (ingen magnetometer), så yaw driver med ungefär bias·tid.
ZTEST(control, test_closed_loop_mission_with_filter_robust)
{
    Quad quad;
    quad.mass_kg = 1.2f * airframe::kMassKg;
    quad.tau_up_s = 0.1f;
    quad.disturbance_nm[0] = 0.05f;
    quad.disturbance_nm[1] = -0.05f;
    quad.gyro_bias[0] = 0.02f;
    quad.gyro_bias[1] = -0.015f;
    quad.gyro_bias[2] = 0.005f;
    quad.gyro_noise = 0.01f;
    quad.accel_noise = 0.2f;
    const FlightLog log = fly_mission(quad, 20.0f, true);
    check_flight(log, "filter robust", 0.005f * 20.0f + 3.0f * kDeg);
    zassert_true(log.est_err_rad < 3.0f * kDeg, "skattningsfel %f", double(log.est_err_rad));
}
