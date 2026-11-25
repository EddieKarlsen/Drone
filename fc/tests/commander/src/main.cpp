#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "commander.hpp"

using commander::Command;
using commander::Commander;
using commander::Fault;
using commander::Mission;
using commander::Mode;

namespace {

constexpr int64_t kDtUs = 10000;  // 100 Hz
constexpr float kTol = 1e-4f;
constexpr float kDeg = float(M_PI) / 180.0f;
constexpr float kHoverN = 12.2f;   // m·g för ARL-Robot-1
constexpr float kGroundN = 6.0f;   // regulatorn trycker ner drönaren mot marken

// Matar commandern med sampel i 100 Hz.
struct Rig {
    Commander c{commander::Config{}};
    int64_t t_us = 0;
    float roll = 0.0f;
    float pitch = 0.0f;
    float alt = 0.0f;
    float vz = 0.0f;
    float thrust = kHoverN;
    commander::OffboardSetpoint sp{};  // planerarens börvärde, ogiltigt som default

    commander::Output step(int64_t dt_us = kDtUs)
    {
        t_us += dt_us;
        return c.update({t_us, roll, pitch, alt, vz, thrust}, sp);
    }
    commander::Output run(int64_t duration_us)
    {
        commander::Output o = c.output();
        for (int64_t t = 0; t < duration_us; t += kDtUs) {
            o = step();
        }
        return o;
    }
    // Friska sensorer i 1 s (räknat från första samplet) och sedan Arm.
    void arm()
    {
        run(1010000);
        zassert_true(c.request(Command::kArm));
    }
    void fly_to_hover()
    {
        arm();
        zassert_true(c.request(Command::kTakeoff));
        alt = 1.0f;  // perfekt regulator: står på målhöjden när rampen når dit
        run(3000000);
        zassert_equal(c.mode(), Mode::kHover);
    }
    // Ett giltigt börvärde: 1,5 m över marken, på väg mot +x, kurs 90°.
    void offboard_on() { sp = {true, {1.0f, -0.5f}, 1.5f, float(M_PI) / 2.0f}; }
};

}  // namespace

ZTEST_SUITE(commander, NULL, NULL, NULL, NULL, NULL);

// --- Arm ---------------------------------------------------------------------

ZTEST(commander, test_starts_disarmed)
{
    Rig r;
    const commander::Output o = r.c.output();
    zassert_equal(o.mode, Mode::kDisarmed);
    zassert_false(o.motors_armed);
    zassert_false(o.control_active);
    zassert_equal(r.c.fault(), Fault::kNone);
}

ZTEST(commander, test_arm_needs_healthy_sensors)
{
    Rig r;
    zassert_false(r.c.request(Command::kArm), "inga sampel än");
    r.run(500000);
    zassert_false(r.c.request(Command::kArm), "friska i bara 0,5 s");
    r.run(510000);
    zassert_true(r.c.request(Command::kArm));
    const commander::Output o = r.c.output();
    zassert_equal(o.mode, Mode::kIdle);
    zassert_true(o.motors_armed);
    zassert_false(o.control_active, "IDLE: motorerna på tomgång, ingen reglering");
}

ZTEST(commander, test_arm_refused_when_tilted_or_moving)
{
    Rig r;
    r.roll = 15.0f * kDeg;
    r.run(1100000);
    zassert_false(r.c.request(Command::kArm));
    r.roll = 0.0f;
    r.pitch = -15.0f * kDeg;
    r.step();
    zassert_false(r.c.request(Command::kArm));
    r.pitch = 0.0f;
    r.vz = 0.5f;
    r.step();
    zassert_false(r.c.request(Command::kArm));
    r.vz = 0.2f;  // inom vz-bruset med barometer
    r.step();
    zassert_true(r.c.request(Command::kArm));
    zassert_true(r.c.request(Command::kDisarm));
    r.vz = 0.0f;
    r.step();
    zassert_true(r.c.request(Command::kArm));
}

ZTEST(commander, test_arm_refused_when_already_armed)
{
    Rig r;
    r.arm();
    zassert_false(r.c.request(Command::kArm));
}

// --- Takeoff, hover, land ----------------------------------------------------

ZTEST(commander, test_takeoff_only_from_idle)
{
    Rig r;
    r.run(1100000);
    zassert_false(r.c.request(Command::kTakeoff), "inte armerad");
    zassert_true(r.c.request(Command::kArm));
    zassert_true(r.c.request(Command::kTakeoff));
    zassert_false(r.c.request(Command::kTakeoff), "redan i TAKEOFF");
}

ZTEST(commander, test_takeoff_ramps_setpoint_from_ground)
{
    Rig r;
    r.alt = 0.3f;  // markhöjd (spawn-höjd i sim:en)
    r.arm();
    zassert_true(r.c.request(Command::kTakeoff));
    commander::Output o = r.c.output();
    zassert_true(o.control_active);
    zassert_within(o.altitude_setpoint_m, 0.3f, kTol);

    o = r.run(1000000);
    zassert_within(o.altitude_setpoint_m, 0.3f + 0.5f, 1e-3f, "0,5 m/s i 1 s");
    o = r.run(2000000);
    zassert_within(o.altitude_setpoint_m, 1.3f, kTol, "ska stanna vid målet");
    zassert_equal(o.mode, Mode::kTakeoff, "drönaren har inte nått höjden");

    r.alt = 1.25f;
    o = r.step();
    zassert_equal(o.mode, Mode::kHover);
    zassert_within(o.altitude_setpoint_m, 1.3f, kTol);
}

ZTEST(commander, test_land_ramps_down_and_disarms)
{
    Rig r;
    r.fly_to_hover();
    zassert_true(r.c.request(Command::kLand));
    commander::Output o = r.c.output();
    zassert_equal(o.mode, Mode::kLand);
    zassert_within(o.altitude_setpoint_m, 1.0f, kTol, "från uppmätt höjd");

    o = r.run(1000000);
    zassert_within(o.altitude_setpoint_m, 0.7f, 1e-3f, "0,3 m/s i 1 s");
    o = r.run(6000000);
    zassert_within(o.altitude_setpoint_m, -1.0f, kTol, "golv en meter under marken");
    zassert_equal(o.mode, Mode::kLand, "thrusten är fortfarande hover-thrust");

    // Låg thrust men sjunker fortfarande: inte landad.
    r.alt = 0.02f;
    r.vz = -0.3f;
    r.thrust = kGroundN;
    o = r.run(2000000);
    zassert_equal(o.mode, Mode::kLand, "rör sig fortfarande");

    r.vz = 0.0f;
    o = r.run(900000);
    zassert_equal(o.mode, Mode::kLand, "landad i under 1 s");
    o = r.run(200000);
    zassert_equal(o.mode, Mode::kDisarmed);
    zassert_false(o.motors_armed);
    zassert_equal(r.c.fault(), Fault::kNone);
}

namespace {

// Står på marken i LAND: vz 0, regulatorn har tryckt ner thrusten.
Rig landing_rig()
{
    Rig r;
    r.fly_to_hover();
    zassert_true(r.c.request(Command::kLand));
    r.alt = 0.0f;
    r.vz = 0.0f;
    return r;
}

}  // namespace

// Stillastående i hover-thrust (t.ex. lutad mot ett hinder): inte landad.
ZTEST(commander, test_not_landed_with_hover_thrust)
{
    Rig r = landing_rig();
    r.run(5000000);
    zassert_equal(r.c.mode(), Mode::kLand);
}

// Höjden spelar ingen roll: barometern kan visa ±0,3 m på marken.
ZTEST(commander, test_landed_regardless_of_altitude)
{
    const float alts[] = {0.4f, -0.4f};
    for (float a : alts) {
        Rig r = landing_rig();
        r.alt = a;
        r.thrust = kGroundN;
        r.run(1100000);
        zassert_equal(r.c.mode(), Mode::kDisarmed, "alt %f", double(a));
    }
}

// Enstaka brustoppar i vz (var tionde sampel) nollställer inte timern: de
// drar bara av lika mycket som de tar, så det tar ca 1,25 s i stället för 1.
ZTEST(commander, test_landed_tolerates_vz_noise)
{
    Rig r = landing_rig();
    r.thrust = kGroundN;
    for (int i = 0; i < 120; i++) {
        r.vz = i % 10 == 0 ? 0.4f : 0.05f;
        r.step();
    }
    zassert_equal(r.c.mode(), Mode::kLand, "1,2 s: inte än");
    for (int i = 0; i < 10; i++) {
        r.vz = 0.05f;
        r.step();
    }
    zassert_equal(r.c.mode(), Mode::kDisarmed);
}

// Mest brus: timern kommer aldrig upp i 1 s.
ZTEST(commander, test_not_landed_when_mostly_moving)
{
    Rig r = landing_rig();
    r.thrust = kGroundN;
    for (int i = 0; i < 1000; i++) {
        r.vz = i % 2 == 0 ? 0.5f : 0.0f;
        r.step();
    }
    zassert_equal(r.c.mode(), Mode::kLand);
}

// Timern startar om när LAND börjar: tid med låg thrust innan räknas inte.
ZTEST(commander, test_landed_timer_starts_in_land)
{
    Rig r;
    r.fly_to_hover();
    r.thrust = kGroundN;
    r.vz = 0.0f;
    r.run(2000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    zassert_true(r.c.request(Command::kLand));
    r.run(900000);
    zassert_equal(r.c.mode(), Mode::kLand);
    r.run(200000);
    zassert_equal(r.c.mode(), Mode::kDisarmed);
}

// En andra landning börjar om timern: annars skulle den disarma direkt.
ZTEST(commander, test_second_landing_needs_full_time)
{
    Rig r = landing_rig();
    r.thrust = kGroundN;
    r.run(1100000);
    zassert_equal(r.c.mode(), Mode::kDisarmed);
    r.thrust = kHoverN;
    r.alt = 0.0f;
    r.run(1100000);
    zassert_true(r.c.request(Command::kArm));
    zassert_true(r.c.request(Command::kTakeoff));
    r.alt = 1.0f;
    r.run(3000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    zassert_true(r.c.request(Command::kLand));
    r.thrust = kGroundN;
    r.vz = 0.0f;
    r.run(500000);
    zassert_equal(r.c.mode(), Mode::kLand);
}

ZTEST(commander, test_nonfinite_thrust_triggers_failsafe)
{
    Rig r;
    r.fly_to_hover();
    r.thrust = NAN;
    r.step();
    zassert_equal(r.c.mode(), Mode::kFailsafe);
    zassert_equal(r.c.fault(), Fault::kSensorInvalid);
}

// Land mitt i stigningen: börvärdet ligger före drönaren och ska börja
// från uppmätt höjd, annars ger det en knuff uppåt.
ZTEST(commander, test_land_during_takeoff_starts_at_measured_altitude)
{
    Rig r;
    r.arm();
    zassert_true(r.c.request(Command::kTakeoff));
    r.run(1500000);
    zassert_true(r.c.output().altitude_setpoint_m > 0.7f);
    r.alt = 0.4f;
    r.step();
    zassert_true(r.c.request(Command::kLand));
    zassert_within(r.c.output().altitude_setpoint_m, 0.4f, kTol);
}

ZTEST(commander, test_land_only_when_flying)
{
    Rig r;
    zassert_false(r.c.request(Command::kLand));
    r.arm();
    zassert_false(r.c.request(Command::kLand), "IDLE: står redan på marken");
}

ZTEST(commander, test_disarm_always_accepted)
{
    Rig r;
    r.fly_to_hover();
    zassert_true(r.c.request(Command::kDisarm));
    zassert_equal(r.c.mode(), Mode::kDisarmed);
    zassert_false(r.c.output().motors_armed);
}

// --- Failsafe ----------------------------------------------------------------

ZTEST(commander, test_sensor_timeout_triggers_failsafe)
{
    Rig r;
    r.fly_to_hover();
    const commander::Output o = r.c.sensor_timeout();
    zassert_equal(o.mode, Mode::kFailsafe);
    zassert_false(o.motors_armed);
    zassert_false(o.control_active);
    zassert_equal(r.c.fault(), Fault::kSensorTimeout);
}

ZTEST(commander, test_sensor_gap_triggers_failsafe)
{
    Rig r;
    r.arm();
    r.step(40000);
    zassert_equal(r.c.mode(), Mode::kIdle, "40 ms är inom gränsen");
    r.step(60000);
    zassert_equal(r.c.mode(), Mode::kFailsafe);
    zassert_equal(r.c.fault(), Fault::kSensorGap);
}

ZTEST(commander, test_invalid_sample_triggers_failsafe)
{
    const float bad[] = {NAN, INFINITY};
    for (float b : bad) {
        Rig r;
        r.fly_to_hover();
        r.alt = b;
        r.step();
        zassert_equal(r.c.mode(), Mode::kFailsafe);
        zassert_equal(r.c.fault(), Fault::kSensorInvalid);
    }
}

ZTEST(commander, test_tilt_triggers_failsafe)
{
    Rig r;
    r.fly_to_hover();
    r.roll = 70.0f * kDeg;
    r.run(100000);
    zassert_equal(r.c.mode(), Mode::kHover, "kort lutning är ok");
    r.roll = 0.0f;
    r.step();
    r.pitch = -70.0f * kDeg;
    r.run(150000);
    zassert_equal(r.c.mode(), Mode::kHover, "timern ska börja om");
    r.run(100000);
    zassert_equal(r.c.mode(), Mode::kFailsafe);
    zassert_equal(r.c.fault(), Fault::kTilt);
}

// Även på marken med motorerna på tomgång: vält = av.
ZTEST(commander, test_tilt_in_idle_triggers_failsafe)
{
    Rig r;
    r.arm();
    r.roll = 90.0f * kDeg;
    r.run(300000);
    zassert_equal(r.c.mode(), Mode::kFailsafe);
}

// Fel när drönaren är disarmad: ingen failsafe, men arm spärras tills
// sensorerna varit friska i 1 s igen.
ZTEST(commander, test_fault_while_disarmed_blocks_arm)
{
    Rig r;
    r.run(1100000);
    r.c.sensor_timeout();
    zassert_equal(r.c.mode(), Mode::kDisarmed);
    zassert_equal(r.c.fault(), Fault::kNone);
    r.run(500000);
    zassert_false(r.c.request(Command::kArm));
    r.run(510000);
    zassert_true(r.c.request(Command::kArm));
}

ZTEST(commander, test_failsafe_is_latched_until_healthy)
{
    Rig r;
    r.fly_to_hover();
    r.c.sensor_timeout();
    zassert_false(r.c.request(Command::kArm));
    zassert_false(r.c.request(Command::kTakeoff));
    zassert_false(r.c.request(Command::kLand));

    r.run(900000);
    zassert_equal(r.c.mode(), Mode::kFailsafe);
    r.run(200000);
    zassert_equal(r.c.mode(), Mode::kDisarmed, "friska i 1 s: tillbaka till DISARMED");
    zassert_false(r.c.output().motors_armed, "armar aldrig av sig själv");
    zassert_equal(r.c.fault(), Fault::kSensorTimeout, "orsaken ska finnas kvar");
}

ZTEST(commander, test_disarm_accepted_in_failsafe)
{
    Rig r;
    r.fly_to_hover();
    r.c.sensor_timeout();
    zassert_true(r.c.request(Command::kDisarm));
    zassert_equal(r.c.mode(), Mode::kDisarmed);
}

ZTEST(commander, test_repeated_faults_restart_healthy_timer)
{
    Rig r;
    r.fly_to_hover();
    r.c.sensor_timeout();
    for (int i = 0; i < 5; i++) {
        r.run(800000);
        r.c.sensor_timeout();
    }
    zassert_equal(r.c.mode(), Mode::kFailsafe);
    r.run(1100000);
    zassert_equal(r.c.mode(), Mode::kDisarmed);
}

// --- Offboard ----------------------------------------------------------------

ZTEST(commander, test_offboard_only_from_hover_with_setpoint)
{
    Rig r;
    r.offboard_on();
    r.step();
    zassert_false(r.c.request(Command::kOffboard), "DISARMED");
    r.arm();
    zassert_false(r.c.request(Command::kOffboard), "IDLE");
    zassert_true(r.c.request(Command::kTakeoff));
    r.step();
    zassert_false(r.c.request(Command::kOffboard), "TAKEOFF");
    r.alt = 1.0f;
    r.run(3000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    r.sp.valid = false;
    r.step();
    zassert_false(r.c.request(Command::kOffboard), "HOVER utan börvärde");
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    zassert_equal(r.c.mode(), Mode::kOffboard);
    zassert_false(r.c.request(Command::kOffboard), "redan i OFFBOARD");
}

// I OFFBOARD styr planeraren: hastighet och yaw går rakt igenom, och höjden
// räknas från markhöjden vid arm (barometern ger en godtycklig offset).
ZTEST(commander, test_offboard_output_follows_setpoint)
{
    Rig r;
    r.alt = 0.4f;  // markhöjden enligt höjdfiltret
    r.arm();
    zassert_true(r.c.request(Command::kTakeoff));
    r.alt = 1.4f;
    r.run(3000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));

    const commander::Output o = r.step();
    zassert_equal(o.mode, Mode::kOffboard);
    zassert_true(o.motors_armed);
    zassert_true(o.control_active);
    zassert_true(o.offboard);
    zassert_within(o.velocity_setpoint_m_s[0], 1.0f, kTol);
    zassert_within(o.velocity_setpoint_m_s[1], -0.5f, kTol);
    zassert_within(o.yaw_setpoint_rad, float(M_PI) / 2.0f, kTol);
    zassert_within(o.altitude_setpoint_m, 0.4f + 1.5f, kTol);

    // Ett nytt börvärde gäller direkt.
    r.sp.altitude_m = 2.0f;
    r.sp.velocity_xy_m_s[0] = 0.0f;
    const commander::Output o2 = r.step();
    zassert_within(o2.altitude_setpoint_m, 0.4f + 2.0f, kTol);
    zassert_within(o2.velocity_setpoint_m_s[0], 0.0f, kTol);
}

// Utanför OFFBOARD ska planeraren inte kunna styra, även om den skickar.
ZTEST(commander, test_no_offboard_output_outside_offboard)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    const commander::Output o = r.step();
    zassert_equal(o.mode, Mode::kHover);
    zassert_false(o.offboard);
    zassert_within(o.velocity_setpoint_m_s[0], 0.0f, kTol);
    zassert_within(o.velocity_setpoint_m_s[1], 0.0f, kTol);
    zassert_within(o.altitude_setpoint_m, 1.0f, kTol);
}

// Lost setpoints: back to HOVER with the motors on, holding the planner's
// last altitude setpoint rather than the estimated altitude, which can be
// off by decimetres with barometer noise and would make the drone jump.
ZTEST(commander, test_offboard_lost_returns_to_hover)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    r.alt = 1.3f;  // on the way to 1.5 m
    r.step();
    r.sp.valid = false;
    const commander::Output o = r.step();
    zassert_equal(o.mode, Mode::kHover);
    zassert_true(o.motors_armed);
    zassert_true(o.control_active);
    zassert_false(o.offboard);
    zassert_within(o.altitude_setpoint_m, 1.5f, kTol);
    zassert_within(o.velocity_setpoint_m_s[0], 0.0f, kTol);
    zassert_equal(r.c.fault(), Fault::kNone);
}

// The held altitude is the planner's latest setpoint, and it stays put in
// HOVER while the estimate moves.
ZTEST(commander, test_offboard_lost_holds_latest_altitude_setpoint)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    r.sp.altitude_m = 2.0f;  // the planner changes its mind
    r.alt = 1.8f;
    r.step();
    r.sp.valid = false;
    r.alt = 2.4f;  // estimate jumps with barometer noise
    commander::Output o = r.step();
    zassert_equal(o.mode, Mode::kHover);
    zassert_within(o.altitude_setpoint_m, 2.0f, kTol);
    r.alt = 1.9f;
    o = r.run(1000000);
    zassert_equal(o.mode, Mode::kHover);
    zassert_within(o.altitude_setpoint_m, 2.0f, kTol);
}

ZTEST(commander, test_land_from_offboard)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    r.alt = 1.5f;
    r.step();
    zassert_true(r.c.request(Command::kLand));
    const commander::Output o = r.step();
    zassert_equal(o.mode, Mode::kLand);
    zassert_false(o.offboard);
    zassert_true(o.altitude_setpoint_m < 1.5f, "rampar ner från uppmätt höjd");
}

ZTEST(commander, test_failsafe_in_offboard)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    r.roll = 70.0f * kDeg;
    r.run(300000);
    zassert_equal(r.c.mode(), Mode::kFailsafe);
    zassert_equal(r.c.fault(), Fault::kTilt);
    zassert_false(r.c.output().motors_armed);
    zassert_false(r.c.output().offboard);
}

ZTEST(commander, test_sensor_timeout_in_offboard)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    const commander::Output o = r.c.sensor_timeout();
    zassert_equal(o.mode, Mode::kFailsafe);
    zassert_false(o.motors_armed);
}

ZTEST(commander, test_disarm_in_offboard)
{
    Rig r;
    r.fly_to_hover();
    r.offboard_on();
    r.step();
    zassert_true(r.c.request(Command::kOffboard));
    zassert_true(r.c.request(Command::kDisarm));
    zassert_equal(r.c.mode(), Mode::kDisarmed);
    zassert_false(r.c.output().motors_armed);
}

// --- Mission -----------------------------------------------------------------

namespace {

// Kör commander + uppdrag med en perfekt regulator (höjden följer
// börvärdet). Returnerar antal Arm-begäranden som accepterats.
int run_mission(Rig &r, Mission &m, int64_t duration_us)
{
    int arms = 0;
    for (int64_t t = 0; t < duration_us; t += kDtUs) {
        const commander::Output o = r.step();
        if (o.control_active) {
            r.alt = o.altitude_setpoint_m > 0.0f ? o.altitude_setpoint_m : 0.0f;
            // På marken med börvärdet under: regulatorn trycker ner thrusten.
            r.thrust = o.altitude_setpoint_m < 0.0f ? kGroundN : kHoverN;
        }
        Command cmd;
        if (m.step(r.t_us, r.c.mode(), cmd, r.sp.valid) && r.c.request(cmd) && cmd == Command::kArm) {
            arms++;
        }
    }
    return arms;
}

}  // namespace

ZTEST(commander, test_mission_full_sequence)
{
    Rig r;
    Mission m{Mission::Config{}};
    // 1 s till arm, 1 s idle, ca 2 s stigning, 5 s hover, ca 3,7 s landning
    // och 1 s landad.
    const int arms = run_mission(r, m, 20000000);
    zassert_equal(arms, 1);
    zassert_true(m.done());
    zassert_equal(r.c.mode(), Mode::kDisarmed);
    zassert_equal(r.c.fault(), Fault::kNone);
}

ZTEST(commander, test_mission_reaches_hover)
{
    Rig r;
    Mission m{Mission::Config{}};
    run_mission(r, m, 5000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    zassert_false(m.done());
}

ZTEST(commander, test_mission_aborts_on_failsafe)
{
    Rig r;
    Mission m{Mission::Config{}};
    run_mission(r, m, 5000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    r.c.sensor_timeout();
    r.alt = 0.0f;
    const int arms = run_mission(r, m, 10000000);
    zassert_true(m.done());
    zassert_equal(arms, 0, "får inte arma igen efter failsafe");
    zassert_equal(r.c.mode(), Mode::kDisarmed);
}

ZTEST(commander, test_mission_aborts_on_disarm)
{
    Rig r;
    Mission m{Mission::Config{}};
    run_mission(r, m, 5000000);
    r.c.request(Command::kDisarm);
    r.alt = 0.0f;
    zassert_equal(run_mission(r, m, 10000000), 0);
    zassert_true(m.done());
}

// Arm nekas (t.ex. lutar) -> uppdraget försöker igen tills det går.
ZTEST(commander, test_mission_retries_arm)
{
    Rig r;
    Mission m{Mission::Config{}};
    r.roll = 20.0f * kDeg;
    zassert_equal(run_mission(r, m, 3000000), 0);
    r.roll = 0.0f;
    zassert_equal(run_mission(r, m, 100000), 1);
}

// Med börvärden lämnar uppdraget över till planeraren så fort HOVER nås,
// och landar inte så länge planeraren styr.
ZTEST(commander, test_mission_hands_over_to_offboard)
{
    Rig r;
    Mission m{Mission::Config{}};
    r.offboard_on();
    run_mission(r, m, 6000000);
    zassert_equal(r.c.mode(), Mode::kOffboard);
    run_mission(r, m, 20000000);
    zassert_equal(r.c.mode(), Mode::kOffboard, "landar inte medan planeraren styr");
    zassert_false(m.done());
}

// Börvärdena tar slut: HOVER, och landning efter hover_time_us som vanligt.
ZTEST(commander, test_mission_lands_after_offboard)
{
    Rig r;
    Mission m{Mission::Config{}};
    r.offboard_on();
    run_mission(r, m, 10000000);
    zassert_equal(r.c.mode(), Mode::kOffboard);
    r.sp.valid = false;
    run_mission(r, m, 4000000);
    zassert_equal(r.c.mode(), Mode::kHover, "hover-tiden räknas från när planeraren slutade");
    const int arms = run_mission(r, m, 12000000);
    zassert_equal(arms, 0);
    zassert_true(m.done());
    zassert_equal(r.c.mode(), Mode::kDisarmed);
    zassert_equal(r.c.fault(), Fault::kNone);
}

// Planeraren kan komma tillbaka under hover-tiden.
ZTEST(commander, test_mission_offboard_can_resume)
{
    Rig r;
    Mission m{Mission::Config{}};
    r.offboard_on();
    run_mission(r, m, 8000000);
    r.sp.valid = false;
    run_mission(r, m, 2000000);
    zassert_equal(r.c.mode(), Mode::kHover);
    r.offboard_on();
    run_mission(r, m, 100000);
    zassert_equal(r.c.mode(), Mode::kOffboard);
}

// Börvärden innan HOVER ändrar inget: uppdraget armar och stiger som vanligt.
ZTEST(commander, test_mission_offboard_waits_for_hover)
{
    Rig r;
    Mission m{Mission::Config{}};
    r.offboard_on();
    run_mission(r, m, 3500000);
    zassert_equal(r.c.mode(), Mode::kTakeoff);
}

// Planeraren landar själv: uppdraget följer med till DISARMED.
ZTEST(commander, test_mission_follows_land_from_offboard)
{
    Rig r;
    Mission m{Mission::Config{}};
    r.offboard_on();
    run_mission(r, m, 8000000);
    zassert_equal(r.c.mode(), Mode::kOffboard);
    zassert_true(r.c.request(Command::kLand));
    r.sp.valid = false;
    run_mission(r, m, 10000000);
    zassert_true(m.done());
    zassert_equal(r.c.mode(), Mode::kDisarmed);
}
