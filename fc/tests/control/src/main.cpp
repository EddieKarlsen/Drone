#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "airframe.hpp"
#include "altitude.hpp"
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
        zassert_true(w.torque_nm[c.axis] * c.sign > 0.0f, "v=(%f, %f) yaw=%f axel %d: %f", double(c.vx), double(c.vy),
                     double(c.yaw), c.axis, double(w.torque_nm[c.axis]));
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

// --- Börvärde för hastighet och yaw (offboard) ----------------------------------

namespace {

control::Setpoint setpoint(float alt, float vx, float vy, bool has_yaw = false, float yaw = 0.0f)
{
    return {alt, {vx, vy}, has_yaw, yaw};
}

}  // namespace

// Stillastående med ett hastighetsbörvärde: drönaren ska luta mot det.
// Positiv pitch ger thrust mot +x och negativ roll thrust mot +y (yaw 0).
ZTEST(control, test_velocity_setpoint_tilts_toward_it)
{
    const struct {
        float vx, vy, yaw;
        int axis;    // 0 = roll, 1 = pitch
        float sign;  // förväntat tecken på momentet
    } cases[] = {
        {1.0f, 0.0f, 0.0f, 1, +1.0f},
        {0.0f, 1.0f, 0.0f, 0, -1.0f},
        // Kurs 90°: världens +x är drönarens högersida (-y i kroppen).
        {1.0f, 0.0f, float(M_PI) / 2.0f, 0, +1.0f},
    };
    for (const auto &c : cases) {
        control::FlightController fc(control::default_config());
        fc.reset(c.yaw);
        StateEstimate s = level();
        s.attitude_rad[2] = c.yaw;
        const mixer::Wrench w = fc.update(s, setpoint(1.0f, c.vx, c.vy), kDt);
        zassert_true(w.torque_nm[c.axis] * c.sign > 0.0f, "sp=(%f, %f) yaw=%f axel %d: %f", double(c.vx), double(c.vy),
                     double(c.yaw), c.axis, double(w.torque_nm[c.axis]));
        zassert_within(w.torque_nm[1 - c.axis], 0.0f, 1e-4f);
    }
}

// Rör sig drönaren redan med börvärdet ska hastighetsloopen inte luta den
// (utan börvärdesvikt: då är P-delen noll när felet är noll).
ZTEST(control, test_velocity_setpoint_reached_gives_level)
{
    control::Config cfg = control::default_config();
    cfg.velocity.setpoint_weight = 1.0f;
    control::FlightController fc(cfg);
    fc.reset(0.0f);
    StateEstimate s = level();
    s.velocity_xy_m_s[0] = 1.0f;
    s.velocity_xy_m_s[1] = -0.5f;
    const mixer::Wrench w = fc.update(s, setpoint(1.0f, 1.0f, -0.5f), kDt);
    zassert_within(w.torque_nm[0], 0.0f, 1e-6f);
    zassert_within(w.torque_nm[1], 0.0f, 1e-6f);
}

// Med börvärdesvikt b ser P-delen b·börvärdet. En nystartad regulator som
// redan har farten r bromsar därför först med kp·(1 − b)·r, tills I-delen
// har byggt upp samma värde. Jämvikten i closed loop är densamma (v = r,
// I = kp·(1 − b)·r), se test_closed_loop_offboard_goto.
ZTEST(control, test_velocity_setpoint_weight_brakes_until_integral_builds)
{
    const control::Config cfg = control::default_config();
    zassert_true(cfg.velocity.setpoint_weight < 1.0f);
    control::FlightController fc(cfg);
    fc.reset(0.0f);
    StateEstimate s = level();
    s.velocity_xy_m_s[0] = 1.0f;
    const mixer::Wrench w = fc.update(s, setpoint(1.0f, 1.0f, 0.0f), kDt);
    zassert_true(w.torque_nm[1] < 0.0f, "ska bromsa i x (negativ pitch): %f", double(w.torque_nm[1]));
    zassert_within(w.torque_nm[0], 0.0f, 1e-6f);
}

// Den gamla signaturen är hastighet 0 och låst yaw.
ZTEST(control, test_altitude_only_update_is_zero_velocity_setpoint)
{
    control::FlightController a(control::default_config());
    control::FlightController b(control::default_config());
    a.reset(0.2f);
    b.reset(0.2f);
    StateEstimate s = level(0.8f);
    s.velocity_xy_m_s[0] = 0.3f;
    s.velocity_xy_m_s[1] = -0.2f;
    s.attitude_rad[2] = 0.1f;
    s.rate_rad_s[0] = 0.5f;
    for (int i = 0; i < 50; i++) {
        const mixer::Wrench wa = a.update(s, 1.0f, kDt);
        const mixer::Wrench wb = b.update(s, setpoint(1.0f, 0.0f, 0.0f), kDt);
        zassert_within(wa.thrust_n, wb.thrust_n, 1e-6f);
        for (int k = 0; k < 3; k++) {
            zassert_within(wa.torque_nm[k], wb.torque_nm[k], 1e-6f);
        }
    }
}

// Ett yaw-börvärde ersätter den låsta kursen, och gäller kvar när
// börvärdet slutar komma (drönaren håller den kurs den fick sist).
ZTEST(control, test_yaw_setpoint_replaces_locked_yaw)
{
    control::FlightController fc(control::default_config());
    fc.reset(0.0f);
    const StateEstimate s = level();
    zassert_true(fc.update(s, setpoint(1.0f, 0.0f, 0.0f, true, 0.5f), kDt).torque_nm[2] > 0.0f);
    zassert_true(fc.update(s, 1.0f, kDt).torque_nm[2] > 0.0f, "håller 0,5 rad");
    zassert_true(fc.update(s, setpoint(1.0f, 0.0f, 0.0f, true, -0.5f), kDt).torque_nm[2] < 0.0f);
}

ZTEST(control, test_yaw_setpoint_is_wrapped)
{
    control::FlightController fc(control::default_config());
    fc.reset(0.0f);
    StateEstimate s = level();
    s.attitude_rad[2] = 179.0f * kDeg;
    // -179° som 181°: 2° framåt, inte 358° bakåt.
    const mixer::Wrench w = fc.update(s, setpoint(1.0f, 0.0f, 0.0f, true, 181.0f * kDeg), kDt);
    zassert_true(w.torque_nm[2] > 0.0f && w.torque_nm[2] < 0.01f, "yaw-moment %f", double(w.torque_nm[2]));
}

// The yaw setpoint the controller actually flies (for telemetry): the
// heading locked at reset, replaced by a planner setpoint, and held after
// the planner stops. Always reported in [-π, π].
ZTEST(control, test_yaw_setpoint_is_reported)
{
    control::FlightController fc(control::default_config());
    const StateEstimate s = level();
    fc.reset(0.3f);
    zassert_within(fc.yaw_setpoint_rad(), 0.3f, 1e-6f);
    fc.update(s, setpoint(1.0f, 0.0f, 0.0f, true, 1.2f), kDt);
    zassert_within(fc.yaw_setpoint_rad(), 1.2f, 1e-6f);
    fc.update(s, 1.0f, kDt);
    zassert_within(fc.yaw_setpoint_rad(), 1.2f, 1e-6f, "held after the planner stops");
    fc.update(s, setpoint(1.0f, 0.0f, 0.0f, true, 181.0f * kDeg), kDt);
    zassert_within(fc.yaw_setpoint_rad(), -179.0f * kDeg, 1e-5f, "wrapped");
    fc.reset(-181.0f * kDeg);
    zassert_within(fc.yaw_setpoint_rad(), 179.0f * kDeg, 1e-5f, "wrapped at reset");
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
    float tau_down_s = 0.005f;
    float inertia_scale = 1.0f;  // verklig tröghet / airframe.hpp
    // Tidsfördröjning i hela steg mellan kommando och motorer (filter, ESC,
    // kommunikation). 0 = kommandot gäller redan under nästa steg.
    int delay_steps = 0;
    static constexpr int kMaxDelaySteps = 4;
    float delayed[kMaxDelaySteps][airframe::kNumRotors] = {};
    float disturbance_nm[3] = {0.02f, -0.015f, 0.01f};
    float acc_w[3] = {};  // verklig acceleration senaste delsteget (värld)
    // Medelacceleration över senaste steget (värld), = Δv/dt. Det är vad
    // IMU:n mäter: den tar även med stöten när marken stoppar drönaren
    // inom ett delsteg, vilket acc_w (nollad i marken) inte gör.
    float acc_step_w[3] = {};

    // IMU-fel: konstant gyrobias och vitt brus (standardavvikelse).
    float gyro_bias[3] = {};
    float gyro_noise = 0.005f;   // rad/s
    float accel_noise = 0.05f;   // m/s²
    uint32_t rng = 12345u;

    // Barometer: sann höjd + vitt brus + linjär drift, som höjd i m.
    float baro_noise = 0.5f;      // m
    float baro_drift_m_s = 0.0f;  // m/s

    void step(const float (&cmd_in)[airframe::kNumRotors], float dt)
    {
        // Fördröjningen: kör det äldsta kommandot i kön, lägg det nya sist.
        float cmd[airframe::kNumRotors];
        for (int i = 0; i < airframe::kNumRotors; i++) {
            cmd[i] = cmd_in[i];
        }
        if (delay_steps > 0) {
            for (int i = 0; i < airframe::kNumRotors; i++) {
                cmd[i] = delayed[0][i];
                for (int d = 0; d + 1 < delay_steps; d++) {
                    delayed[d][i] = delayed[d + 1][i];
                }
                delayed[delay_steps - 1][i] = cmd_in[i];
            }
        }
        constexpr int kSub = 10;
        const float h = dt / kSub;
        const float v0[3] = {vel[0], vel[1], vel[2]};
        for (int k = 0; k < kSub; k++) {
            substep(cmd, h);
        }
        for (int a = 0; a < 3; a++) {
            acc_step_w[a] = (vel[a] - v0[a]) / dt;
        }
    }

    void substep(const float (&cmd)[airframe::kNumRotors], float h)
    {
        float total = 0.0f;
        float tq[3] = {disturbance_nm[0], disturbance_nm[1], disturbance_nm[2]};
        for (int i = 0; i < airframe::kNumRotors; i++) {
            const float target = fminf(fmaxf(cmd[i], airframe::kThrustMinN), airframe::kThrustMaxN);
            const float tau = target > thrust[i] ? tau_up_s : tau_down_s;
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
        const float in[3] = {airframe::kInertiaKgM2[0] * inertia_scale, airframe::kInertiaKgM2[1] * inertia_scale,
                             airframe::kInertiaKgM2[2] * inertia_scale};
        const float iw[3] = {in[0] * w[0], in[1] * w[1], in[2] * w[2]};
        const float gyro[3] = {w[1] * iw[2] - w[2] * iw[1], w[2] * iw[0] - w[0] * iw[2], w[0] * iw[1] - w[1] * iw[0]};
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
        const float f[3] = {acc_step_w[0], acc_step_w[1], acc_step_w[2] + kG};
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

    float baro(int64_t t_us) { return pos[2] + baro_drift_m_s * float(t_us) * 1e-6f + noise(baro_noise); }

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
    float est_alt_err_m = 0.0f;   // största höjdfel i skattningen (efter arm)
    float est_vz_err_m_s = 0.0f;  // största vz-fel i skattningen (efter arm)
    int64_t armed_us = -1;
    int64_t land_us = -1;
    int64_t disarmed_us = -1;     // efter landningen
    int64_t touchdown_us = -1;    // verklig markkontakt i LAND
    // Vad landningsdetekteringen ser efter touchdown: skattad höjd över
    // markreferensen och |vz|, och andel steg där båda villkoren håller.
    float landed_alt_min_m = 1e9f, landed_alt_max_m = -1e9f, landed_vz_max_m_s = 0.0f;
    int landed_steps = 0, landed_ok_steps = 0;
    bool failsafe = false;
    bool mission_done = false;
    // Sista steget i OFFBOARD: verklig position och kurs.
    bool offboard = false;
    float offboard_max_speed_m_s = 0.0f;  // största horisontella fart i OFFBOARD
    float offboard_est_err_rad = 0.0f;    // största roll/pitch-fel i OFFBOARD
    float offboard_end_pos[3] = {};
    float offboard_end_yaw_rad = 0.0f;
    commander::Mode final_mode = commander::Mode::kDisarmed;
    // Kvadratsummor för RMS: höjdfelet i hover (efter 1 s) och
    // höjdskattningens fel (efter arm). RMS går att jämföra med σ.
    float hover_alt_sq = 0.0f;
    int hover_n = 0;
    float est_alt_sq = 0.0f;
    int est_alt_n = 0;

    float hover_alt_rms_m() const { return hover_n ? sqrtf(hover_alt_sq / float(hover_n)) : 0.0f; }
    float est_alt_rms_m() const { return est_alt_n ? sqrtf(est_alt_sq / float(est_alt_n)) : 0.0f; }
};

// Samma kedja som FC:n: (filter ->) commander + uppdrag -> regulator ->
// mixer -> duty, mot modellen. Med use_filter kommer attityd och rates
// från komplementärfiltret på modellens IMU, annars från facit. Med
// use_baro kommer höjd och vz från höjdfiltret (accelerometer + barometer
// 25 Hz). Innan det är initierat är höjden NaN, så att commandern inte
// armar på en höjd som inte finns. Loggen bedömer alltid den verkliga
// flygningen.
//
// planner (valfri) spelar companion computer: den får modellens facit och
// tiden och ger ett offboard-börvärde, som i FC:n kommer från offboard.hpp.
//
// accel_comp: attitydfiltret får den horisontella accelerationen, deriverad
// ur hastigheten som FC:n flyger på (facit, som i sim:en), precis som i
// FC:ns estimator-tråd.
using Planner = commander::OffboardSetpoint (*)(const Quad &quad, int64_t t_us);

FlightLog fly_mission(Quad &quad, float duration_s, bool use_filter = false, bool use_baro = false,
                      Planner planner = nullptr, bool accel_comp = true)
{
    estimator::AttitudeFilter filter{estimator::Config{}};
    estimator::HorizontalAccel accel_xy{estimator::HorizontalAccelConfig{}};
    estimator::AltitudeFilter alt_filter{estimator::AltitudeConfig{}};
    commander::Commander cmdr{commander::Config{}};
    commander::Mission mission{commander::Mission::Config{}};
    control::FlightController ctrl(control::default_config());
    const mixer::Mixer<airframe::kNumRotors> mix(airframe::kRotors, airframe::kThrustMinN, airframe::kThrustMaxN);
    FlightLog log;
    float arm_alt_m = 0.0f;
    bool was_active = false;
    int64_t hover_since_us = -1;
    const int steps = int(duration_s / kDt);

    for (int k = 1; k <= steps; k++) {
        const int64_t t_us = int64_t(k) * 10000;
        const StateEstimate truth = quad.estimate(t_us);
        StateEstimate s = truth;
        float gyro[3], accel[3];
        if (use_filter || use_baro) {
            quad.imu(gyro, accel);
        }
        if (use_filter) {
            accel_xy.update(truth.velocity_xy_m_s, kDt);
            filter.update(accel, gyro, kDt, accel_comp && accel_xy.valid() ? accel_xy.accel() : nullptr);
            filter.euler(s.attitude_rad);
            for (int a = 0; a < 3; a++) {
                s.rate_rad_s[a] = filter.rate()[a];
            }
        }
        if (use_baro) {
            // Som i FC:ns estimator-tråd: prediktera, sedan korrigera.
            alt_filter.predict(accel, use_filter ? filter.quat() : quad.q, kDt);
            if (k % 4 == 0) {
                alt_filter.correct(quad.baro(t_us), t_us);
            }
            s.altitude_m = alt_filter.initialized() ? alt_filter.altitude() : NAN;
            s.climb_rate_m_s = alt_filter.initialized() ? alt_filter.climb_rate() : NAN;
        }
        const commander::OffboardSetpoint sp = planner ? planner(quad, t_us) : commander::OffboardSetpoint{};
        commander::Output o = cmdr.update({t_us, s.attitude_rad[0], s.attitude_rad[1], s.altitude_m, s.climb_rate_m_s,
                                           was_active ? ctrl.thrust_n() : 0.0f},
                                          sp);
        commander::Command cmd;
        if (mission.step(t_us, o.mode, cmd, sp.valid) && cmdr.request(cmd)) {
            o = cmdr.output();
        }

        mixer::Wrench w{};
        if (o.control_active) {
            if (!was_active) {
                ctrl.reset(s.attitude_rad[2]);
            }
            const control::Setpoint csp = {o.altitude_setpoint_m,
                                           {o.velocity_setpoint_m_s[0], o.velocity_setpoint_m_s[1]},
                                           o.offboard,
                                           o.yaw_setpoint_rad};
            w = ctrl.update(s, csp, was_active ? kDt : 0.0f);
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
        if (o.motors_armed && log.armed_us < 0) {
            log.armed_us = t_us;
            arm_alt_m = s.altitude_m;  // commanderns markreferens
        }
        if (o.mode == commander::Mode::kLand && log.land_us < 0) {
            log.land_us = t_us;
        }
        if (log.land_us >= 0 && o.mode == commander::Mode::kDisarmed && log.disarmed_us < 0) {
            log.disarmed_us = t_us;
        }
        if (o.mode == commander::Mode::kLand && quad.pos[2] <= 0.0f) {
            if (log.touchdown_us < 0) {
                log.touchdown_us = t_us;
            }
            const commander::Config cc{};
            const float above = s.altitude_m - arm_alt_m;
            log.landed_alt_min_m = fminf(log.landed_alt_min_m, above);
            log.landed_alt_max_m = fmaxf(log.landed_alt_max_m, above);
            log.landed_vz_max_m_s = fmaxf(log.landed_vz_max_m_s, fabsf(s.climb_rate_m_s));
            log.landed_steps++;
            if (ctrl.thrust_n() < cc.landed_max_thrust_n && fabsf(s.climb_rate_m_s) < cc.landed_speed_m_s) {
                log.landed_ok_steps++;
            }
        }
        if (log.armed_us >= 0 && isfinite(s.altitude_m)) {
            const float err = s.altitude_m - truth.altitude_m;
            log.est_alt_err_m = fmaxf(log.est_alt_err_m, fabsf(err));
            log.est_alt_sq += err * err;
            log.est_alt_n++;
            log.est_vz_err_m_s = fmaxf(log.est_vz_err_m_s, fabsf(s.climb_rate_m_s - truth.climb_rate_m_s));
        }
        if (o.mode == commander::Mode::kOffboard) {
            log.offboard = true;
            for (int a = 0; a < 3; a++) {
                log.offboard_end_pos[a] = quad.pos[a];
            }
            log.offboard_end_yaw_rad = truth.attitude_rad[2];
            log.offboard_max_speed_m_s =
                fmaxf(log.offboard_max_speed_m_s, sqrtf(quad.vel[0] * quad.vel[0] + quad.vel[1] * quad.vel[1]));
            log.offboard_est_err_rad =
                fmaxf(log.offboard_est_err_rad, fmaxf(fabsf(s.attitude_rad[0] - truth.attitude_rad[0]),
                                                      fabsf(s.attitude_rad[1] - truth.attitude_rad[1])));
        }
        if (o.mode == commander::Mode::kHover) {
            log.reached_hover = true;
            if (hover_since_us < 0) {
                hover_since_us = t_us;
            }
            if (t_us - hover_since_us > 1000000) {
                const float err = truth.altitude_m - o.altitude_setpoint_m;
                log.hover_alt_err_m = fmaxf(log.hover_alt_err_m, fabsf(err));
                log.hover_alt_sq += err * err;
                log.hover_n++;
                log.hover_tilt_rad = fmaxf(log.hover_tilt_rad, tilt);
            }
        }
    }
    log.mission_done = mission.done();
    log.final_mode = cmdr.mode();
    return log;
}

void assert_flight(const FlightLog &log, const char *name, float max_yaw_rad, float max_hover_err_m, float max_alt_m,
                   float max_drift_m);

void check_flight(const FlightLog &log, const char *name, float max_yaw_rad = 5.0f * kDeg,
                  float max_hover_err_m = 0.05f, float max_alt_m = 1.15f, float max_drift_m = 0.5f)
{
    TC_PRINT(
        "%s: topp %d mm, hover-fel %d mm, hover-lutning %d mrad, max lutning %d mrad, "
        "yaw %d mrad, drift %d mm, skattningsfel %d mrad\n",
        name, int(log.max_alt_m * 1000), int(log.hover_alt_err_m * 1000), int(log.hover_tilt_rad * 1000),
        int(log.max_tilt_rad * 1000), int(log.yaw_drift_rad * 1000), int(log.drift_xy_m * 1000),
        int(log.est_err_rad * 1000));
    TC_PRINT(
        "%s: höjdskattning max fel %d mm / %d mm/s, arm %d ms, land %d ms, disarm %d ms, "
        "slutläge %s\n",
        name, int(log.est_alt_err_m * 1000), int(log.est_vz_err_m_s * 1000), int(log.armed_us / 1000),
        int(log.land_us / 1000), int(log.disarmed_us / 1000), commander::mode_name(log.final_mode));
    if (log.touchdown_us >= 0) {
        TC_PRINT(
            "%s: touchdown %d ms, på marken: skattad höjd över markref [%d, %d] mm, "
            "max |vz| %d mm/s, landad-villkoret uppfyllt %d %% av stegen\n",
            name, int(log.touchdown_us / 1000), int(log.landed_alt_min_m * 1000), int(log.landed_alt_max_m * 1000),
            int(log.landed_vz_max_m_s * 1000), log.landed_steps ? 100 * log.landed_ok_steps / log.landed_steps : 0);
    }
    assert_flight(log, name, max_yaw_rad, max_hover_err_m, max_alt_m, max_drift_m);
}

void assert_flight(const FlightLog &log, const char *name, float max_yaw_rad, float max_hover_err_m, float max_alt_m,
                   float max_drift_m)
{
    zassert_true(log.mission_done, "%s: uppdraget ska vara klart", name);
    zassert_equal(log.final_mode, commander::Mode::kDisarmed, "%s: slutläge %s", name,
                  commander::mode_name(log.final_mode));
    zassert_false(log.failsafe, "%s: failsafe", name);
    zassert_true(log.reached_hover, "%s: nådde aldrig HOVER", name);
    zassert_true(log.max_alt_m < max_alt_m, "%s: översläng", name);
    zassert_true(log.hover_alt_err_m < max_hover_err_m, "%s: höjdfel i hover", name);
    zassert_true(log.hover_tilt_rad < 3.0f * kDeg, "%s: lutning i hover", name);
    zassert_true(log.max_tilt_rad < 10.0f * kDeg, "%s: lutning under flygningen", name);
    zassert_true(log.yaw_drift_rad < max_yaw_rad, "%s: yaw-drift", name);
    zassert_true(log.drift_xy_m < max_drift_m, "%s: glidning i x/y", name);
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

// --- Med höjdfiltret i loopen --------------------------------------------------
//
// Hela skattningen som på FC:n: attitydfiltret och höjdfiltret (accelerometer
// + barometer 25 Hz). Utan barometerbrus ska flygningen se ut som med facit.

ZTEST(control, test_closed_loop_mission_with_baro_noise_free)
{
    Quad quad;
    quad.baro_noise = 0.0f;
    const FlightLog log = fly_mission(quad, 20.0f, true, true);
    check_flight(log, "baro brusfri");
    zassert_true(log.est_alt_err_m < 0.02f, "höjdfel %f", double(log.est_alt_err_m));
}

// Barometer med σ = 0,5 m, som i sim:en.
ZTEST(control, test_closed_loop_mission_with_baro)
{
    Quad quad;
    const FlightLog log = fly_mission(quad, 25.0f, true, true);
    check_flight(log, "baro", 5.0f * kDeg, 0.4f, 1.5f);
}

// Barometer med brus och drift, avvikande modell och gyrobias.
ZTEST(control, test_closed_loop_mission_with_baro_robust)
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
    quad.baro_drift_m_s = 0.005f;
    const FlightLog log = fly_mission(quad, 25.0f, true, true);
    // Glidningen: samma gyrobias som i "filter robust" (0,47 m), men drönaren
    // är i luften ca 1,5 s längre (senare arm, högre hover-höjd vid landning).
    // Utan positionshållning (fas 3) växer glidningen med tiden i luften.
    check_flight(log, "baro robust", 0.005f * 25.0f + 3.0f * kDeg, 0.4f, 1.5f, 0.6f);
}

// --- Samma scenario över många seeds -------------------------------------------
//
// Testerna ovan flyger en enda brusrealisering (rng = 12345). Här flygs
// samma scenario med kSeeds olika seeds för IMU- och barometerbruset. Varje
// flygning ska klara samma gränser, och fördelningen över seeds skrivs ut
// (medel, p95 och sämsta), så att gränserna kan sättas efter den i stället
// för efter ett enda utfall. Höjdskattningens RMS ska stämma med
// brusanalysen i altitude.hpp (σ_h ≈ 12 cm vid σ_baro = 0,5 m).

namespace {

constexpr int kSeeds = 20;

struct Spread {
    float v[kSeeds];
    int n = 0;

    void add(float x) { v[n++] = x; }
    float mean() const
    {
        float sum = 0.0f;
        for (int i = 0; i < n; i++) {
            sum += v[i];
        }
        return sum / float(n);
    }
    // p95 som i sim/flight_record.py: det ceil(0,95·n):te minsta värdet.
    float p95() const
    {
        float s[kSeeds];
        for (int i = 0; i < n; i++) {
            s[i] = v[i];
        }
        for (int i = 1; i < n; i++) {  // insättningssortering, n är litet
            for (int j = i; j > 0 && s[j - 1] > s[j]; j--) {
                const float t = s[j];
                s[j] = s[j - 1];
                s[j - 1] = t;
            }
        }
        return s[int(ceilf(0.95f * float(n))) - 1];
    }
    float worst() const
    {
        float w = v[0];
        for (int i = 1; i < n; i++) {
            w = fmaxf(w, v[i]);
        }
        return w;
    }
    void print(const char *name, const char *what) const
    {
        TC_PRINT("%s, %d seeds: %s medel %d, p95 %d, sämsta %d mm\n", name, n, what, int(mean() * 1000),
                 int(p95() * 1000), int(worst() * 1000));
    }
};

struct SeedSweep {
    Spread hover_rms, hover_max, est_rms, est_max, drift;
};

FlightLog sweep_logs[kSeeds];

template <typename Setup>
SeedSweep sweep(const char *name, Setup setup, float max_yaw_rad, float max_drift_m)
{
    // Fördelningen skrivs ut före kontrollerna, så att en seed som inte
    // klarar gränserna syns i sitt sammanhang.
    SeedSweep r;
    for (int i = 0; i < kSeeds; i++) {
        Quad quad;
        setup(quad);
        quad.rng = 1000u + uint32_t(i) * 7919u;
        const FlightLog &log = sweep_logs[i] = fly_mission(quad, 25.0f, true, true);
        r.hover_rms.add(log.hover_alt_rms_m());
        r.hover_max.add(log.hover_alt_err_m);
        r.est_rms.add(log.est_alt_rms_m());
        r.est_max.add(log.est_alt_err_m);
        r.drift.add(log.drift_xy_m);
    }
    r.hover_rms.print(name, "höjdfel i hover, RMS:");
    r.hover_max.print(name, "höjdfel i hover, max:");
    r.est_rms.print(name, "höjdskattning, RMS:");
    r.est_max.print(name, "höjdskattning, max:");
    r.drift.print(name, "glidning i x/y:");
    for (int i = 0; i < kSeeds; i++) {
        assert_flight(sweep_logs[i], name, max_yaw_rad, 0.4f, 1.5f, max_drift_m);
    }
    return r;
}

}  // namespace

// Barometer σ = 0,5 m, som test_closed_loop_mission_with_baro.
ZTEST(control, test_closed_loop_mission_with_baro_seeds)
{
    const SeedSweep r = sweep("baro", [](Quad &) {}, 5.0f * kDeg, 0.5f);
    // RMS över hela flygningen jämfört med σ_h ≈ 12 cm från analysen.
    zassert_true(r.est_rms.mean() > 0.06f && r.est_rms.mean() < 0.18f, "höjdskattning RMS %f",
                 double(r.est_rms.mean()));
}

// Avvikande modell, gyrobias och barometerdrift, som
// test_closed_loop_mission_with_baro_robust.
//
// Glidningsgränsen är satt efter fördelningen, inte efter ett utfall:
// 2026-10-15 gav 20 seeds medel 541, p95 640 och sämsta 664 mm, så 0,6 m
// från enkeltestet (502 mm med rng = 12345) klarar inte 4 av 20. Glidningen
// kommer av gyrobiasen och växer med tiden i luften tills positionen hålls
// (fas 3). 0,75 m = sämsta plus ca 10 %.
ZTEST(control, test_closed_loop_mission_with_baro_robust_seeds)
{
    sweep(
        "baro robust",
        [](Quad &quad) {
            quad.mass_kg = 1.2f * airframe::kMassKg;
            quad.tau_up_s = 0.1f;
            quad.disturbance_nm[0] = 0.05f;
            quad.disturbance_nm[1] = -0.05f;
            quad.gyro_bias[0] = 0.02f;
            quad.gyro_bias[1] = -0.015f;
            quad.gyro_bias[2] = 0.005f;
            quad.gyro_noise = 0.01f;
            quad.accel_noise = 0.2f;
            quad.baro_drift_m_s = 0.005f;
        },
        0.005f * 25.0f + 3.0f * kDeg, 0.75f);
}

// --- Offboard: en planerare med facit flyger drönaren -------------------------
//
// Som companion computer med facit: P på positionsfelet ger ett
// hastighetsbörvärde (begränsat), mot en punkt 3 m bort och 0,5 m upp,
// med kursen 90°. Planeraren skickar mellan 6 och 16 s. Sedan svävar
// drönaren 5 s och landar (uppdraget).

namespace {

constexpr float kTarget[3] = {3.0f, 2.0f, 1.5f};
constexpr float kTargetYaw = float(M_PI) / 2.0f;

commander::OffboardSetpoint goto_planner(const Quad &quad, int64_t t_us)
{
    if (t_us < 6000000 || t_us >= 16000000) {
        return {};
    }
    float v[2] = {0.8f * (kTarget[0] - quad.pos[0]), 0.8f * (kTarget[1] - quad.pos[1])};
    const float speed = sqrtf(v[0] * v[0] + v[1] * v[1]);
    if (speed > 1.5f) {
        v[0] *= 1.5f / speed;
        v[1] *= 1.5f / speed;
    }
    return {true, {v[0], v[1]}, kTarget[2], kTargetYaw};
}

void check_offboard_flight(const FlightLog &log, const Quad &quad, const char *name, float max_end_err_m,
                           float max_alt_err_m)
{
    const float end_err =
        sqrtf(powf(log.offboard_end_pos[0] - kTarget[0], 2.0f) + powf(log.offboard_end_pos[1] - kTarget[1], 2.0f));
    const float landed_err = sqrtf(powf(quad.pos[0] - kTarget[0], 2.0f) + powf(quad.pos[1] - kTarget[1], 2.0f));
    TC_PRINT(
        "%s: slut på offboard: fel %d mm i x/y, höjd %d mm, kurs %d mrad; landad %d mm från "
        "målet; max lutning %d mrad, topp %d mm, max fart %d mm/s, skattningsfel %d mrad\n",
        name, int(end_err * 1000), int(log.offboard_end_pos[2] * 1000), int(log.offboard_end_yaw_rad * 1000),
        int(landed_err * 1000), int(log.max_tilt_rad * 1000), int(log.max_alt_m * 1000),
        int(log.offboard_max_speed_m_s * 1000), int(log.offboard_est_err_rad * 1000));
    zassert_true(log.offboard, "%s: kom aldrig till OFFBOARD", name);
    zassert_false(log.failsafe, "%s: failsafe", name);
    zassert_true(log.mission_done, "%s: uppdraget ska vara klart", name);
    zassert_equal(log.final_mode, commander::Mode::kDisarmed, "%s: slutläge %s", name,
                  commander::mode_name(log.final_mode));
    zassert_true(end_err < max_end_err_m, "%s: nådde inte målet", name);
    zassert_true(fabsf(log.offboard_end_yaw_rad - kTargetYaw) < 5.0f * kDeg, "%s: kurs", name);
    zassert_true(landed_err < 0.5f, "%s: gled efter offboard", name);
    zassert_true(log.max_tilt_rad < 20.0f * kDeg, "%s: lutning", name);
    zassert_true(log.max_alt_m < kTarget[2] + max_alt_err_m, "%s: översläng i höjd", name);
}

}  // namespace

ZTEST(control, test_closed_loop_offboard_goto)
{
    Quad quad;
    const FlightLog log = fly_mission(quad, 30.0f, false, false, goto_planner);
    check_offboard_flight(log, quad, "offboard", 0.1f, 0.25f);
    zassert_true(fabsf(log.offboard_end_pos[2] - kTarget[2]) < 0.05f, "höjd");
    // Planeraren begränsar börvärdet till 1,5 m/s. Med börvärdesvikten slår
    // farten knappt över (1,53 m/s; 1,86 utan, 2026-10-15).
    zassert_true(log.offboard_max_speed_m_s < 1.6f, "fart %f", double(log.offboard_max_speed_m_s));
}

// Värsta fallet i stabilitetsanalysen (fc/analysis/stability.py): +20 %
// massa och tröghet, långsamma motorer åt båda hållen (τ = 100 ms; Isaacs
// är 5 ms nedåt, vilket ger mycket mer marginal) och 20 ms fördröjning
// mellan kommando och motorer. Attityden från facit, så att det är
// regulatorn som provas, och offboard-manövern exciterar hastighetsloopen.
// Med attityd-kp 4 svängde drönaren upp sig till 854 mrad lutning i hover
// (2026-10-15), som analysen förutsade (attitydloopen nästan odämpad,
// hastighetsloopen instabil).
ZTEST(control, test_closed_loop_offboard_goto_worst_case)
{
    Quad quad;
    quad.mass_kg = 1.2f * airframe::kMassKg;
    quad.inertia_scale = 1.2f;
    quad.tau_up_s = 0.1f;
    quad.tau_down_s = 0.1f;
    quad.delay_steps = 2;
    quad.disturbance_nm[0] = 0.05f;
    quad.disturbance_nm[1] = -0.05f;
    const FlightLog log = fly_mission(quad, 30.0f, false, false, goto_planner);
    check_offboard_flight(log, quad, "värsta", 0.15f, 0.3f);
    zassert_true(log.hover_tilt_rad < 3.0f * kDeg, "lutning i hover %f", double(log.hover_tilt_rad));
}

// Hela skattningen i loopen (attityd- och höjdfilter, barometer med brus),
// med accelerationskompensation i attitydfiltret. Höjden är skattad, så den
// verkliga höjden avviker som i hover (±0,3 m). I x/y ska flygningen se ut
// som med facit. Uppmätt 2026-10-15 med attityd-kp 3 och börvärdesvikt 0,7:
// 19 mm från målet (facit 17), max fart 1,51 m/s (facit 1,53; planerarens
// gräns är 1,5) och skattningsfel högst 3 mrad (utan kompensation 100).
// Utan börvärdesvikten var maxfarten 1,86 m/s. Att farten går över planerarens
// 1,5 m/s även med facit är regulatorns egen översläng, inte filtret.
ZTEST(control, test_closed_loop_offboard_goto_with_filters)
{
    Quad quad;
    const FlightLog log = fly_mission(quad, 30.0f, true, true, goto_planner);
    check_offboard_flight(log, quad, "offboard filter", 0.1f, 0.5f);
    zassert_true(fabsf(log.offboard_end_pos[2] - kTarget[2]) < 0.4f, "höjd");
    zassert_true(log.offboard_max_speed_m_s < 1.6f, "fart %f", double(log.offboard_max_speed_m_s));
    zassert_true(log.offboard_est_err_rad < 2.0f * kDeg, "skattningsfel %f", double(log.offboard_est_err_rad));
}

// Samma flygning utan kompensation: problemet som den tar bort. Under
// acceleration i sidled mäter accelerometern bara thrusten, och filtret
// drar skattningen mot "plant" (ca 100 mrad fel). Regulatorn lutar för
// mycket, hastigheten slår över och positionen svänger in långsamt runt
// målet. Uppmätt 2026-10-15 med attityd-kp 3: 434 mm från målet när
// planeraren slutar, 635 mm efter landningen, max fart 2,47 m/s (med
// kompensation: 34 mm, 64 mm, 1,86 m/s). Med kp 4: 156 mm, 278 mm, 2,33 m/s.
// Testet kräver bara att felet syns och att uppdraget ändå avslutas säkert.
ZTEST(control, test_closed_loop_offboard_goto_with_filters_no_accel_comp)
{
    Quad quad;
    const FlightLog log = fly_mission(quad, 30.0f, true, true, goto_planner, false);
    TC_PRINT("offboard filter utan komp: max fart %d mm/s, skattningsfel %d mrad, landad %d mm från start\n",
             int(log.offboard_max_speed_m_s * 1000), int(log.offboard_est_err_rad * 1000),
             int(sqrtf(quad.pos[0] * quad.pos[0] + quad.pos[1] * quad.pos[1]) * 1000));
    zassert_true(log.offboard, "kom aldrig till OFFBOARD");
    zassert_false(log.failsafe, "failsafe");
    zassert_true(log.mission_done, "uppdraget ska vara klart");
    zassert_true(log.offboard_est_err_rad > 3.0f * kDeg, "felet ska synas utan kompensation");
}
