#include "altitude.hpp"

#include <math.h>

#include "state.hpp"

namespace estimator {

namespace {

constexpr float kGravity = 9.81f;

float clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

constexpr float kSeaLevelPa = 101325.0f;
constexpr float kIsaScaleM = 44330.77f;
constexpr float kIsaExp = 0.190263f;

}  // namespace

float pressure_to_altitude(float pressure_pa)
{
    return kIsaScaleM * (1.0f - powf(pressure_pa / kSeaLevelPa, kIsaExp));
}

AltitudeFilter::AltitudeFilter(const AltitudeConfig &cfg)
    : cfg_(cfg),
      k1_(3.0f * cfg.omega_rad_s),
      k2_(3.0f * cfg.omega_rad_s * cfg.omega_rad_s),
      k3_(cfg.omega_rad_s * cfg.omega_rad_s * cfg.omega_rad_s)
{
}

void AltitudeFilter::reset_to(float baro_altitude_m, int64_t timestamp_us)
{
    h_ = baro_altitude_m;
    last_baro_us_ = timestamp_us;
    rejected_in_row_ = 0;
}

void AltitudeFilter::predict(const float accel[3], const float q[4], float dt_s)
{
    if (!initialized_ || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > cfg_.max_dt_s) {
        return;
    }
    float up[3];
    world_up_in_body(q, up);
    const float a_z = up[0] * accel[0] + up[1] * accel[1] + up[2] * accel[2] - kGravity;
    // Fångar NaN/inf i både accel och q.
    if (!isfinite(a_z)) {
        return;
    }
    v_ += (a_z - b_) * dt_s;
    h_ += v_ * dt_s;
}

void AltitudeFilter::correct(float baro_altitude_m, int64_t timestamp_us)
{
    if (!isfinite(baro_altitude_m)) {
        return;
    }
    if (init_count_ > 0 && timestamp_us <= last_baro_us_) {
        return;
    }
    const float dt_s = float(timestamp_us - last_baro_us_) * 1e-6f;
    if (!initialized_) {
        // Ett glapp under initieringen: börja om.
        if (init_count_ > 0 && dt_s > cfg_.max_baro_gap_s) {
            init_count_ = 0;
            init_sum_m_ = 0.0f;
        }
        init_sum_m_ += baro_altitude_m;
        last_baro_us_ = timestamp_us;
        if (++init_count_ >= cfg_.init_samples) {
            initialized_ = true;
            reset_to(init_sum_m_ / float(init_count_), timestamp_us);
        }
        return;
    }
    if (dt_s > cfg_.max_baro_gap_s) {
        reset_to(baro_altitude_m, timestamp_us);
        return;
    }
    last_baro_us_ = timestamp_us;

    const float e = baro_altitude_m - h_;
    if (fabsf(e) > cfg_.innovation_gate_m) {
        rejected_total_++;
        if (++rejected_in_row_ >= cfg_.max_rejected) {
            reset_to(baro_altitude_m, timestamp_us);
        }
        return;
    }
    rejected_in_row_ = 0;
    h_ += k1_ * e * dt_s;
    v_ += k2_ * e * dt_s;
    b_ = clamp(b_ - k3_ * e * dt_s, -cfg_.max_accel_bias_m_s2, cfg_.max_accel_bias_m_s2);
}

}  // namespace estimator
