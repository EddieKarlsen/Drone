#include "estimator.hpp"

#include <math.h>

#include "state.hpp"

namespace estimator {

namespace {

constexpr float kGravity = 9.81f;

bool finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

float clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

}  // namespace

void AttitudeFilter::init_from_accel(const float a[3])
{
    // I vila mäter accelerometern +g längs världens upp-axel, uttryckt i
    // kroppsramen: (-g·sin θ, g·sin φ·cos θ, g·cos φ·cos θ).
    const float roll = atan2f(a[1], a[2]);
    const float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
    // ZYX-Euler med yaw = 0 -> kvaternion.
    const float cr = cosf(roll / 2.0f), sr = sinf(roll / 2.0f);
    const float cp = cosf(pitch / 2.0f), sp = sinf(pitch / 2.0f);
    q_[0] = sr * cp;
    q_[1] = cr * sp;
    q_[2] = -sr * sp;
    q_[3] = cr * cp;
    initialized_ = true;
    align_left_s_ = cfg_.align_time_s;
}

void AttitudeFilter::update(const float accel[3], const float gyro[3], float dt_s, const float accel_xy_w[2])
{
    if (!finite3(accel) || !finite3(gyro) || !isfinite(dt_s)) {
        return;
    }
    const float a_norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    const bool accel_usable = fabsf(a_norm / kGravity - 1.0f) < cfg_.accel_gate;
    if (!initialized_) {
        if (accel_usable) {
            init_from_accel(accel);
        }
        return;
    }
    if (dt_s <= 0.0f || dt_s > cfg_.max_dt_s) {
        return;
    }

    float omega[3] = {gyro[0] - bias_[0], gyro[1] - bias_[1], gyro[2] - bias_[2]};
    for (int i = 0; i < 3; i++) {
        rate_[i] = omega[i];
    }

    const bool aligning = align_left_s_ > 0.0f;
    if (aligning) {
        align_left_s_ -= dt_s;
    }
    if (accel_usable) {
        // Gravitationens upp-riktning i kroppsramen enligt skattningen.
        float v[3];
        world_up_in_body(q_, v);
        if (accel_xy_w != nullptr && isfinite(accel_xy_w[0]) && isfinite(accel_xy_w[1])) {
            // Förväntad specifik kraft i stället: (a_x, a_y, up·f) i världen.
            const float f_up = v[0] * accel[0] + v[1] * accel[1] + v[2] * accel[2];
            const float fw[3] = {accel_xy_w[0], accel_xy_w[1], f_up};
            float fb[3];
            world_to_body(q_, fw, fb);
            const float n = sqrtf(fb[0] * fb[0] + fb[1] * fb[1] + fb[2] * fb[2]);
            if (n > 0.1f * kGravity) {
                for (int i = 0; i < 3; i++) {
                    v[i] = fb[i] / n;
                }
            }
        }
        const float ah[3] = {accel[0] / a_norm, accel[1] / a_norm, accel[2] / a_norm};
        const float e[3] = {ah[1] * v[2] - ah[2] * v[1], ah[2] * v[0] - ah[0] * v[2],
                            ah[0] * v[1] - ah[1] * v[0]};
        const float kp = aligning ? cfg_.kp_align : cfg_.kp;
        for (int i = 0; i < 3; i++) {
            if (!aligning) {
                bias_[i] = clamp(bias_[i] - cfg_.ki * e[i] * dt_s, -cfg_.max_bias_rad_s,
                                 cfg_.max_bias_rad_s);
            }
            omega[i] += kp * e[i];
        }
    }

    // q' = ½ q ⊗ (ω, 0)
    const float x = q_[0], y = q_[1], z = q_[2], w = q_[3];
    const float h = 0.5f * dt_s;
    q_[0] += h * (w * omega[0] + y * omega[2] - z * omega[1]);
    q_[1] += h * (w * omega[1] + z * omega[0] - x * omega[2]);
    q_[2] += h * (w * omega[2] + x * omega[1] - y * omega[0]);
    q_[3] += h * (-x * omega[0] - y * omega[1] - z * omega[2]);
    const float n = sqrtf(q_[0] * q_[0] + q_[1] * q_[1] + q_[2] * q_[2] + q_[3] * q_[3]);
    for (float &c : q_) {
        c /= n;
    }
}

void HorizontalAccel::update(const float vel_xy[2], float dt_s)
{
    if (!isfinite(vel_xy[0]) || !isfinite(vel_xy[1])) {
        have_prev_ = valid_ = false;
        a_[0] = a_[1] = 0.0f;
        return;
    }
    const bool dt_ok = isfinite(dt_s) && dt_s > 0.0f && dt_s <= cfg_.max_dt_s;
    if (have_prev_ && dt_ok) {
        const float k = dt_s / (cfg_.tau_s + dt_s);
        for (int i = 0; i < 2; i++) {
            a_[i] += ((vel_xy[i] - prev_[i]) / dt_s - a_[i]) * k;
        }
        valid_ = true;
    } else {
        valid_ = false;
        a_[0] = a_[1] = 0.0f;
    }
    prev_[0] = vel_xy[0];
    prev_[1] = vel_xy[1];
    have_prev_ = true;
}

void AttitudeFilter::euler(float rpy[3]) const
{
    quat_to_euler(q_, rpy);
}

}  // namespace estimator
