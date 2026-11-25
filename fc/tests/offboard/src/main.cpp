#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "offboard.hpp"

namespace {

constexpr float kTol = 1e-5f;
constexpr int64_t kT0 = 3000000;  // godtycklig FC-tid

offboard::Packet packet(float vx = 0.5f, float vy = -0.25f, float alt = 1.5f, float yaw = 0.3f)
{
    return {{vx, vy}, alt, yaw};
}

}  // namespace

ZTEST_SUITE(offboard, NULL, NULL, NULL, NULL, NULL);

ZTEST(offboard, test_no_setpoint_before_first_packet)
{
    const offboard::Receiver r{offboard::Config{}};
    zassert_false(r.setpoint(0).valid);
    zassert_false(r.setpoint(kT0).valid);
}

ZTEST(offboard, test_packet_gives_setpoint)
{
    offboard::Receiver r{offboard::Config{}};
    zassert_true(r.receive(packet(), kT0));
    const commander::OffboardSetpoint sp = r.setpoint(kT0);
    zassert_true(sp.valid);
    zassert_within(sp.velocity_xy_m_s[0], 0.5f, kTol);
    zassert_within(sp.velocity_xy_m_s[1], -0.25f, kTol);
    zassert_within(sp.altitude_m, 1.5f, kTol);
    zassert_within(sp.yaw_rad, 0.3f, kTol);
    zassert_equal(r.received(), 1u);
    zassert_equal(r.rejected(), 0u);
}

// Giltigt t.o.m. timeout_us efter mottagningen, sedan inte.
ZTEST(offboard, test_setpoint_times_out)
{
    const offboard::Config cfg{};
    offboard::Receiver r{cfg};
    r.receive(packet(), kT0);
    zassert_true(r.setpoint(kT0 + cfg.timeout_us).valid);
    zassert_false(r.setpoint(kT0 + cfg.timeout_us + 1).valid);
}

ZTEST(offboard, test_new_packet_restarts_timeout)
{
    const offboard::Config cfg{};
    offboard::Receiver r{cfg};
    r.receive(packet(), kT0);
    r.receive(packet(1.0f), kT0 + 400000);
    zassert_true(r.setpoint(kT0 + 400000 + cfg.timeout_us).valid);
    zassert_within(r.setpoint(kT0 + 400000).velocity_xy_m_s[0], 1.0f, kTol);
}

// Ett ogiltigt paket kastas och räknas. Det förra börvärdet gäller, och
// timeouten räknas fortfarande från det.
ZTEST(offboard, test_nonfinite_packet_is_rejected)
{
    const offboard::Config cfg{};
    const offboard::Packet bad[] = {
        packet(NAN),
        packet(0.0f, INFINITY),
        packet(0.0f, 0.0f, NAN),
        packet(0.0f, 0.0f, 1.0f, -INFINITY),
    };
    offboard::Receiver r{cfg};
    r.receive(packet(), kT0);
    uint32_t n = 0;
    for (const auto &p : bad) {
        zassert_false(r.receive(p, kT0 + 100000));
        zassert_equal(r.rejected(), ++n);
    }
    zassert_equal(r.received(), 1u);
    const commander::OffboardSetpoint sp = r.setpoint(kT0 + 100000);
    zassert_true(sp.valid);
    zassert_within(sp.velocity_xy_m_s[0], 0.5f, kTol);
    zassert_false(r.setpoint(kT0 + cfg.timeout_us + 1).valid, "kastade paket förnyar inte");
}

ZTEST(offboard, test_nonfinite_first_packet_gives_nothing)
{
    offboard::Receiver r{offboard::Config{}};
    zassert_false(r.receive(packet(NAN), kT0));
    zassert_false(r.setpoint(kT0).valid);
}

// Farten begränsas som vektor: riktningen ska vara kvar.
ZTEST(offboard, test_speed_is_limited_keeping_direction)
{
    offboard::Config cfg{};
    cfg.max_speed_m_s = 2.0f;
    offboard::Receiver r{cfg};
    r.receive(packet(3.0f, -4.0f), kT0);
    const commander::OffboardSetpoint sp = r.setpoint(kT0);
    zassert_within(sp.velocity_xy_m_s[0], 1.2f, kTol);
    zassert_within(sp.velocity_xy_m_s[1], -1.6f, kTol);
    // Under gränsen: oförändrat.
    r.receive(packet(1.0f, 1.0f), kT0);
    zassert_within(r.setpoint(kT0).velocity_xy_m_s[0], 1.0f, kTol);
    zassert_within(r.setpoint(kT0).velocity_xy_m_s[1], 1.0f, kTol);
}

// Stora men ändliga värden: begränsas, inte NaN (ingen överspillning i normen).
ZTEST(offboard, test_huge_speed_is_limited)
{
    offboard::Receiver r{offboard::Config{}};
    zassert_true(r.receive(packet(3e38f, 3e38f), kT0));
    const commander::OffboardSetpoint sp = r.setpoint(kT0);
    zassert_within(sp.velocity_xy_m_s[0], 2.0f / sqrtf(2.0f), 1e-4f);
    zassert_within(sp.velocity_xy_m_s[1], 2.0f / sqrtf(2.0f), 1e-4f);
}

ZTEST(offboard, test_altitude_is_limited)
{
    const offboard::Config cfg{};
    offboard::Receiver r{cfg};
    r.receive(packet(0.0f, 0.0f, -1.0f), kT0);
    zassert_within(r.setpoint(kT0).altitude_m, cfg.min_altitude_m, kTol);
    r.receive(packet(0.0f, 0.0f, 100.0f), kT0);
    zassert_within(r.setpoint(kT0).altitude_m, cfg.max_altitude_m, kTol);
}

ZTEST(offboard, test_yaw_is_wrapped)
{
    offboard::Receiver r{offboard::Config{}};
    r.receive(packet(0.0f, 0.0f, 1.0f, 3.0f * float(M_PI) / 2.0f), kT0);
    zassert_within(r.setpoint(kT0).yaw_rad, -float(M_PI) / 2.0f, 1e-5f);
    r.receive(packet(0.0f, 0.0f, 1.0f, -5.0f * float(M_PI) / 2.0f), kT0);
    zassert_within(r.setpoint(kT0).yaw_rad, -float(M_PI) / 2.0f, 1e-5f);
}

// En FC-tid som går baklänges (ska inte hända) ger inget giltigt börvärde
// i stället för ett som aldrig blir för gammalt.
ZTEST(offboard, test_time_before_reception_is_not_valid)
{
    offboard::Receiver r{offboard::Config{}};
    r.receive(packet(), kT0);
    zassert_false(r.setpoint(kT0 - 1).valid);
}
