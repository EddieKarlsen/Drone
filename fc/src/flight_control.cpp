#include "flight_control.hpp"

#include <math.h>

#include "airframe.hpp"

namespace control {

namespace {

constexpr float kGravity = 9.81f;

float clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

pid::Config rate_pid(float kp, float ki, float kd, float max_torque_nm)
{
    pid::Config c;
    c.kp = kp;
    c.ki = ki;
    c.kd = kd;
    c.out_min = -max_torque_nm;
    c.out_max = max_torque_nm;
    c.d_cutoff_hz = 20.0f;
    return c;
}

}  // namespace

Config default_config()
{
    Config c{};
    c.rate[0] = rate_pid(0.12f, 0.3f, 0.003f, 0.5f);
    c.rate[1] = rate_pid(0.12f, 0.3f, 0.003f, 0.5f);
    // Yaw-momentet kommer från rotorernas motmoment (0,07 Nm/N), så det
    // finns mycket mindre att ta av.
    c.rate[2] = rate_pid(0.05f, 0.1f, 0.0f, 0.2f);
    // Attityd-kp: attitydloopen ska vara klart långsammare än rate-loopen
    // (som motorfördröjningen begränsar till ca 8 rad/s). Med 4 låg den på
    // 5,5 rad/s, bara 1,4 gånger under, och var nästan odämpad med
    // långsammare motorer, mer tröghet och fördröjning (fasmarginal 9°).
    // Med 3 (1,5 för yaw) är marginalen 67° nominellt och 38° i det fallet.
    // Se fc/analysis/stability.py och test_closed_loop_offboard_goto_worst_case.
    c.attitude_kp[0] = 3.0f;
    c.attitude_kp[1] = 3.0f;
    c.attitude_kp[2] = 1.5f;
    c.max_rate_rad_s[0] = 3.0f;
    c.max_rate_rad_s[1] = 3.0f;
    c.max_rate_rad_s[2] = 1.5f;

    c.velocity.kp = 1.5f;
    c.velocity.ki = 0.5f;
    // Börvärdesvikt: överslängen vid ett hastighetssteg kommer från PI:ns
    // nolla (−ki/kp), inte från stabiliteten. Med b = 0,7 ser P-delen bara
    // 70 % av börvärdet: 22 → 0 % översläng i modellen, 90 % av farten
    // efter 1,6 s i stället för 1,0 s. Återkopplingen är oförändrad, så
    // hover och störningar påverkas inte. Se fc/analysis/stability.py --b.
    c.velocity.setpoint_weight = 0.7f;
    c.velocity.out_min = -3.5f;  // ≈ g·tan(20°)
    c.velocity.out_max = 3.5f;
    c.max_tilt_rad = 0.35f;  // 20°

    c.altitude_kp = 2.0f;
    c.max_climb_m_s = 1.0f;
    c.max_descent_m_s = 0.5f;
    c.climb.kp = 5.0f;
    c.climb.ki = 5.0f;
    c.climb.out_min = -5.0f;
    c.climb.out_max = 5.0f;

    c.mass_kg = airframe::kMassKg;
    c.min_tilt_cos = 0.5f;  // kompensera högst ×2 (60°)
    c.max_thrust_n = float(airframe::kNumRotors) * airframe::kThrustMaxN;
    return c;
}

float wrap_pi(float a)
{
    if (!isfinite(a)) {
        return 0.0f;
    }
    a = fmodf(a + float(M_PI), 2.0f * float(M_PI));
    if (a < 0.0f) {
        a += 2.0f * float(M_PI);
    }
    return a - float(M_PI);
}

FlightController::FlightController(const Config &cfg)
    : cfg_(cfg), rate_{pid::Pid(cfg.rate[0]), pid::Pid(cfg.rate[1]), pid::Pid(cfg.rate[2])},
      climb_(cfg.climb), velocity_{pid::Pid(cfg.velocity), pid::Pid(cfg.velocity)}
{
}

void FlightController::reset(float yaw_setpoint_rad)
{
    for (auto &r : rate_) {
        r.reset();
    }
    climb_.reset();
    for (auto &v : velocity_) {
        v.reset();
    }
    yaw_sp_ = wrap_pi(yaw_setpoint_rad);
    climb_sp_ = 0.0f;
    thrust_n_ = 0.0f;
}

mixer::Wrench FlightController::update(const StateEstimate &s, float altitude_setpoint_m, float dt_s)
{
    return update(s, Setpoint{altitude_setpoint_m, {0.0f, 0.0f}, false, 0.0f}, dt_s);
}

mixer::Wrench FlightController::update(const StateEstimate &s, const Setpoint &sp, float dt_s)
{
    mixer::Wrench w{};
    const float altitude_setpoint_m = sp.altitude_m;
    if (sp.has_yaw) {
        yaw_sp_ = sp.yaw_rad;  // felet wrappas nedan
    }

    // Höjd: P på positionen ger vz-börvärde, PI på vz ger acceleration.
    climb_sp_ = clamp(cfg_.altitude_kp * (altitude_setpoint_m - s.altitude_m),
                      -cfg_.max_descent_m_s, cfg_.max_climb_m_s);
    const float acc = climb_.update(climb_sp_, s.climb_rate_m_s, dt_s);
    // Thrusten verkar längs kroppens z: när drönaren lutar räcker en mindre
    // del till att bära vikten.
    const float tilt_cos = fmaxf(cosf(s.attitude_rad[0]) * cosf(s.attitude_rad[1]), cfg_.min_tilt_cos);
    thrust_n_ = clamp(cfg_.mass_kg * (kGravity + acc) / tilt_cos, 0.0f, cfg_.max_thrust_n);
    w.thrust_n = thrust_n_;

    // Hastighet: önskad acceleration i världen, roterad till drönarens
    // kurs. Kroppens z är upp: positiv pitch lutar thrusten mot +x och
    // positiv roll mot -y.
    const float acc_x = velocity_[0].update(sp.velocity_xy_m_s[0], s.velocity_xy_m_s[0], dt_s);
    const float acc_y = velocity_[1].update(sp.velocity_xy_m_s[1], s.velocity_xy_m_s[1], dt_s);
    const float cy = cosf(s.attitude_rad[2]);
    const float sy = sinf(s.attitude_rad[2]);
    const float acc_fwd = cy * acc_x + sy * acc_y;
    const float acc_left = -sy * acc_x + cy * acc_y;
    const float roll_sp = clamp(-acc_left / kGravity, -cfg_.max_tilt_rad, cfg_.max_tilt_rad);
    const float pitch_sp = clamp(acc_fwd / kGravity, -cfg_.max_tilt_rad, cfg_.max_tilt_rad);

    // Attityd -> rate-börvärde -> moment.
    const float att_error[3] = {
        roll_sp - s.attitude_rad[0],
        pitch_sp - s.attitude_rad[1],
        wrap_pi(yaw_sp_ - s.attitude_rad[2]),
    };
    for (int a = 0; a < 3; a++) {
        const float rate_sp = clamp(cfg_.attitude_kp[a] * att_error[a], -cfg_.max_rate_rad_s[a],
                                    cfg_.max_rate_rad_s[a]);
        w.torque_nm[a] = rate_[a].update(rate_sp, s.rate_rad_s[a], dt_s);
    }
    return w;
}

}  // namespace control
