#include "offboard.hpp"

#include <math.h>

namespace offboard {

bool Receiver::receive(const Packet &p, int64_t now_us)
{
    if (!isfinite(p.velocity_xy_m_s[0]) || !isfinite(p.velocity_xy_m_s[1]) || !isfinite(p.altitude_m) ||
        !isfinite(p.yaw_rad)) {
        rejected_++;
        return false;
    }

    commander::OffboardSetpoint sp{};
    sp.valid = true;
    // Riktningen räknas på komponenter normerade med den största, så att
    // normen inte kan överspilla (|v| för stora ändliga värden blir inf).
    const float vx = p.velocity_xy_m_s[0];
    const float vy = p.velocity_xy_m_s[1];
    const float largest = fmaxf(fabsf(vx), fabsf(vy));
    sp.velocity_xy_m_s[0] = vx;
    sp.velocity_xy_m_s[1] = vy;
    if (largest > 0.0f) {
        const float ux = vx / largest;
        const float uy = vy / largest;
        const float norm = hypotf(ux, uy);  // i [1, √2]
        if (largest * norm > cfg_.max_speed_m_s) {
            sp.velocity_xy_m_s[0] = ux / norm * cfg_.max_speed_m_s;
            sp.velocity_xy_m_s[1] = uy / norm * cfg_.max_speed_m_s;
        }
    }
    sp.altitude_m = fminf(fmaxf(p.altitude_m, cfg_.min_altitude_m), cfg_.max_altitude_m);
    sp.yaw_rad = atan2f(sinf(p.yaw_rad), cosf(p.yaw_rad));

    latest_ = sp;
    received_us_ = now_us;
    received_++;
    return true;
}

commander::OffboardSetpoint Receiver::setpoint(int64_t now_us) const
{
    const int64_t age_us = now_us - received_us_;
    // latest_.valid är false tills första paketet kommit.
    if (age_us < 0 || age_us > cfg_.timeout_us) {
        return {};
    }
    return latest_;
}

}  // namespace offboard
