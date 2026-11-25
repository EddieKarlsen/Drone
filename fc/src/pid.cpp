#include "pid.hpp"

#include <math.h>

namespace pid {

namespace {

float clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

}  // namespace

void Pid::reset()
{
    integral_ = 0.0f;
    d_filtered_ = 0.0f;
    prev_measurement_ = 0.0f;
    have_prev_ = false;
    output_ = 0.0f;
    saturated_ = false;
}

float Pid::update(float setpoint, float measurement, float dt_s, float feedforward)
{
    if (!isfinite(setpoint) || !isfinite(measurement) || !isfinite(dt_s) ||
        !isfinite(feedforward) || dt_s <= 0.0f) {
        return output_;
    }
    // Efter ett glapp finns inget meningsfullt dt: varken I eller D det här samplet.
    const bool gap = dt_s > cfg_.max_dt_s;
    if (gap) {
        reset();
    }

    const float error = setpoint - measurement;
    const float p = cfg_.kp * (cfg_.setpoint_weight * setpoint - measurement);

    float d = 0.0f;
    if (have_prev_) {
        const float d_raw = -cfg_.kd * (measurement - prev_measurement_) / dt_s;
        if (cfg_.d_cutoff_hz > 0.0f) {
            const float rc = 1.0f / (2.0f * float(M_PI) * cfg_.d_cutoff_hz);
            d_filtered_ += dt_s / (dt_s + rc) * (d_raw - d_filtered_);
            d = d_filtered_;
        } else {
            d = d_raw;
        }
    }
    prev_measurement_ = measurement;
    have_prev_ = true;

    if (!gap) {
        // Villkorlig integration: integrera inte om utsignalen redan slår i
        // en gräns och felet skulle driva den längre ut.
        const float candidate = integral_ + cfg_.ki * error * dt_s;
        const float unclamped = p + candidate + d + feedforward;
        const bool winding_up = (unclamped > cfg_.out_max && error > 0.0f) ||
                                (unclamped < cfg_.out_min && error < 0.0f);
        if (!winding_up) {
            integral_ = clamp(candidate, cfg_.out_min, cfg_.out_max);
        }
    }

    const float u = p + integral_ + d + feedforward;
    output_ = clamp(u, cfg_.out_min, cfg_.out_max);
    saturated_ = u > cfg_.out_max || u < cfg_.out_min;
    return output_;
}

}  // namespace pid
