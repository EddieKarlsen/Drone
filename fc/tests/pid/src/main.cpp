#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "airframe.hpp"
#include "pid.hpp"

namespace {

// zassert_within utvärderar sitt första argument två gånger, vilket anropar
// update() två gånger. Det här makrot utvärderar uttrycket en gång.
#define assert_near(expr, expected, tol)                                                           \
    do {                                                                                           \
        const float v_ = (expr);                                                                   \
        zassert_within(v_, expected, tol, #expr " = %f", double(v_));                              \
    } while (0)

constexpr float kTol = 1e-5f;
constexpr float kDt = 0.01f;  // 100 Hz, som sim:ens fysiksteg

pid::Config p_only(float kp)
{
    pid::Config c;
    c.kp = kp;
    c.out_min = -10.0f;
    c.out_max = 10.0f;
    return c;
}

}  // namespace

ZTEST_SUITE(pid, NULL, NULL, NULL, NULL, NULL);

ZTEST(pid, test_zero_error_gives_zero)
{
    pid::Pid p(p_only(2.0f));
    assert_near(p.update(1.0f, 1.0f, kDt), 0.0f, kTol);
}

ZTEST(pid, test_proportional)
{
    pid::Pid p(p_only(2.0f));
    assert_near(p.update(1.0f, 0.25f, kDt), 1.5f, kTol);
    assert_near(p.update(-1.0f, 0.0f, kDt), -2.0f, kTol);
}

ZTEST(pid, test_feedforward_is_added)
{
    pid::Pid p(p_only(2.0f));
    assert_near(p.update(1.0f, 0.5f, kDt, 3.0f), 4.0f, kTol);
}

ZTEST(pid, test_output_is_clamped)
{
    pid::Config c = p_only(100.0f);
    c.out_min = -1.0f;
    c.out_max = 2.0f;
    pid::Pid p(c);
    assert_near(p.update(1.0f, 0.0f, kDt), 2.0f, kTol);
    zassert_true(p.saturated());
    assert_near(p.update(-1.0f, 0.0f, kDt), -1.0f, kTol);
    zassert_true(p.saturated());
    p.update(0.0f, 0.0f, kDt);
    zassert_false(p.saturated());
}

// Feedforward (t.ex. hover-thrust) ska också respektera gränserna.
ZTEST(pid, test_feedforward_is_clamped)
{
    pid::Config c = p_only(0.0f);
    c.out_max = 5.0f;
    pid::Pid p(c);
    assert_near(p.update(0.0f, 0.0f, kDt, 12.0f), 5.0f, kTol);
}

// --- Börvärdesvikt (2-DOF) --------------------------------------------------------
//
// P-delen ser b·börvärdet: u = kp·(b·r − y) + I. I-delen ser hela felet, så
// att regulatorn ändå når börvärdet.

ZTEST(pid, test_setpoint_weight_defaults_to_one)
{
    zassert_within(pid::Config{}.setpoint_weight, 1.0f, 0.0f);
}

ZTEST(pid, test_setpoint_weight_scales_setpoint_in_p)
{
    pid::Config c = p_only(2.0f);
    c.setpoint_weight = 0.5f;
    pid::Pid p(c);
    // kp·(b·r − y) = 2·(0,5·1 − 0,25)
    assert_near(p.update(1.0f, 0.25f, kDt), 0.5f, kTol);
}

// I-delen integrerar hela felet r − y, inte b·r − y.
ZTEST(pid, test_setpoint_weight_does_not_change_integral)
{
    pid::Config c = p_only(0.0f);
    c.ki = 3.0f;
    c.setpoint_weight = 0.3f;
    pid::Pid p(c);
    for (int i = 0; i < 50; i++) {
        p.update(1.0f, 0.5f, kDt);
    }
    zassert_within(p.integral(), 0.75f, 1e-4f);
}

// Med börvärdet 0 (hover) gör vikten ingen skillnad: återkopplingen, och
// därmed stabiliteten och störningsdämpningen, är densamma.
ZTEST(pid, test_setpoint_weight_does_not_change_feedback)
{
    pid::Config c = p_only(1.5f);
    c.ki = 0.5f;
    c.kd = 0.1f;
    pid::Config cw = c;
    cw.setpoint_weight = 0.7f;
    pid::Pid a(c), b(cw);
    for (int i = 0; i < 200; i++) {
        const float y = 0.3f * sinf(float(i) * 0.1f);
        const float ua = a.update(0.0f, y, kDt);
        assert_near(b.update(0.0f, y, kDt), ua, kTol);
    }
}

// Anti-windup gäller fortfarande: mättad utsignal och fel åt samma håll
// ger ingen integration, även när P-delen är nedviktad.
ZTEST(pid, test_setpoint_weight_keeps_anti_windup)
{
    pid::Config c = p_only(1.0f);
    c.ki = 10.0f;
    c.out_max = 0.5f;
    c.setpoint_weight = 0.5f;
    pid::Pid p(c);
    for (int i = 0; i < 100; i++) {
        p.update(2.0f, 0.0f, kDt);
    }
    zassert_true(p.saturated());
    zassert_true(p.integral() <= 0.5f, "I %f", double(p.integral()));
}

ZTEST(pid, test_integral_accumulates)
{
    pid::Config c = p_only(0.0f);
    c.ki = 3.0f;
    pid::Pid p(c);
    float u = 0.0f;
    for (int i = 0; i < 50; i++) {
        u = p.update(1.0f, 0.5f, kDt);
    }
    // ki · e · t = 3 · 0.5 · 0.5 s
    zassert_within(u, 0.75f, 1e-4f);
    zassert_within(p.integral(), 0.75f, 1e-4f);
}

ZTEST(pid, test_reset_clears_integral)
{
    pid::Config c = p_only(0.0f);
    c.ki = 1.0f;
    pid::Pid p(c);
    for (int i = 0; i < 10; i++) {
        p.update(1.0f, 0.0f, kDt);
    }
    zassert_true(p.integral() > 0.0f);
    p.reset();
    zassert_within(p.integral(), 0.0f, kTol);
    zassert_within(p.output(), 0.0f, kTol);
}

// Anti-windup: lång tid i mättnad får inte bygga upp I bortom gränsen, och
// när felet byter tecken ska utsignalen lämna mättnaden direkt.
ZTEST(pid, test_anti_windup)
{
    pid::Config c = p_only(1.0f);
    c.ki = 5.0f;
    c.out_min = -1.0f;
    c.out_max = 1.0f;
    pid::Pid p(c);
    for (int i = 0; i < 1000; i++) {  // 10 s med stort fel
        p.update(10.0f, 0.0f, kDt);
    }
    zassert_true(p.integral() <= c.out_max + kTol);

    // Litet negativt fel: utan anti-windup skulle I (≈ 50) hålla kvar
    // utsignalen i taket i flera sekunder.
    int steps_to_leave = -1;
    for (int i = 0; i < 100; i++) {
        if (p.update(0.0f, 0.5f, kDt) < c.out_max - 1e-3f) {
            steps_to_leave = i;
            break;
        }
    }
    zassert_true(steps_to_leave >= 0 && steps_to_leave <= 1, "lämnade mättnad efter %d steg",
                 steps_to_leave);
}

// Villkorlig integration för sig: feedforward tar upp nästan hela
// utrymmet, så I ska stanna vid det lilla som återstår, inte växa till
// out_max (vilket bara klippningen skulle ge).
ZTEST(pid, test_conditional_integration_stops_at_saturation)
{
    pid::Config c = p_only(0.0f);
    c.ki = 1.0f;
    c.out_max = 1.0f;
    pid::Pid p(c);
    for (int i = 0; i < 500; i++) {
        p.update(1.0f, 0.0f, kDt, 0.9f);
    }
    zassert_true(p.integral() < 0.1f + 0.02f, "I=%f", double(p.integral()));
}

// Samma sak mot den nedre gränsen (symmetrifel är lätta att missa).
ZTEST(pid, test_conditional_integration_stops_at_lower_saturation)
{
    pid::Config c = p_only(0.0f);
    c.ki = 1.0f;
    c.out_min = -1.0f;
    pid::Pid p(c);
    for (int i = 0; i < 500; i++) {
        p.update(-1.0f, 0.0f, kDt, -0.9f);
    }
    zassert_true(p.integral() > -0.1f - 0.02f, "I=%f", double(p.integral()));
    // Felet byter tecken: I får avvecklas trots att utsignalen är mättad.
    const float before = p.integral();
    p.update(0.0f, -1.0f, kDt, -5.0f);
    zassert_true(p.saturated());
    zassert_true(p.integral() > before);
}

// Klippningen av I för sig: feedforward håller utsignalen långt från
// taket, så villkoret slår aldrig till, men I får ändå inte växa obegränsat.
ZTEST(pid, test_integral_is_bounded)
{
    pid::Config c = p_only(0.0f);
    c.ki = 1.0f;
    c.out_max = 1.0f;
    pid::Pid p(c);
    for (int i = 0; i < 1000; i++) {
        p.update(1.0f, 0.0f, kDt, -9.0f);
    }
    zassert_within(p.integral(), c.out_max, kTol, "I=%f", double(p.integral()));
}

// Integratorn ska få avveckla en mättnad (felet drar inåt) även när
// utsignalen är mättad.
ZTEST(pid, test_integral_may_unwind_while_saturated)
{
    pid::Config c = p_only(0.0f);
    c.ki = 1.0f;
    c.out_max = 1.0f;
    pid::Pid p(c);
    for (int i = 0; i < 200; i++) {
        p.update(1.0f, 0.0f, kDt);
    }
    const float before = p.integral();
    p.update(0.0f, 1.0f, kDt, 5.0f);  // ff håller utsignalen i taket
    zassert_true(p.saturated());
    zassert_true(p.integral() < before);
}

// D på mätvärdet: ett steg i börvärdet ska inte ge någon derivata-spik.
ZTEST(pid, test_no_derivative_kick_on_setpoint_step)
{
    pid::Config c = p_only(1.0f);
    c.kd = 1.0f;
    pid::Pid p(c);
    p.update(0.0f, 0.0f, kDt);
    assert_near(p.update(5.0f, 0.0f, kDt), 5.0f, kTol);
}

ZTEST(pid, test_derivative_on_measurement)
{
    pid::Config c = p_only(0.0f);
    c.kd = 0.5f;
    pid::Pid p(c);
    p.update(0.0f, 0.0f, kDt);
    // Mätvärdet stiger 0.02 per steg = 2 /s -> D = -kd · 2 = -1
    assert_near(p.update(0.0f, 0.02f, kDt), -1.0f, 1e-4f);
}

// Första samplet efter reset har inget förra mätvärde: ingen D.
ZTEST(pid, test_no_derivative_on_first_sample)
{
    pid::Config c = p_only(0.0f);
    c.kd = 1.0f;
    pid::Pid p(c);
    assert_near(p.update(0.0f, 100.0f, kDt), 0.0f, kTol);
    p.reset();
    assert_near(p.update(0.0f, -100.0f, kDt), 0.0f, kTol);
}

// Lågpassad D: ett hopp i mätvärdet ger en mindre spik som klingar av.
ZTEST(pid, test_derivative_filter)
{
    pid::Config c = p_only(0.0f);
    c.kd = 1.0f;
    c.d_cutoff_hz = 5.0f;
    c.out_min = -1000.0f;
    c.out_max = 1000.0f;
    pid::Pid p(c);
    p.update(0.0f, 0.0f, kDt);
    const float raw = -1.0f / kDt;  // ofiltrerad D för ett hopp på 1
    const float first = p.update(0.0f, 1.0f, kDt);
    zassert_true(first < 0.0f && first > raw * 0.5f, "D=%f", double(first));
    float prev = first;
    for (int i = 0; i < 20; i++) {
        const float u = p.update(0.0f, 1.0f, kDt);
        zassert_true(fabsf(u) < fabsf(prev), "D ska klinga av");
        prev = u;
    }
}

// Ogiltiga indata får aldrig ge NaN ut eller förstöra tillståndet.
ZTEST(pid, test_non_finite_input_holds_output)
{
    pid::Config c = p_only(1.0f);
    c.ki = 1.0f;
    c.kd = 0.1f;
    pid::Pid p(c);
    const float good = p.update(1.0f, 0.0f, kDt);
    const float integral = p.integral();
    const float bad[] = {NAN, INFINITY, -INFINITY};
    for (float b : bad) {
        assert_near(p.update(b, 0.0f, kDt), good, kTol);
        assert_near(p.update(1.0f, b, kDt), good, kTol);
        assert_near(p.update(1.0f, 0.0f, b), good, kTol);
        assert_near(p.update(1.0f, 0.0f, kDt, b), good, kTol);
    }
    zassert_within(p.integral(), integral, kTol);
    zassert_true(isfinite(p.update(1.0f, 0.0f, kDt)));
}

ZTEST(pid, test_non_positive_dt_holds_output)
{
    pid::Config c = p_only(1.0f);
    c.ki = 1.0f;
    c.kd = 1.0f;
    pid::Pid p(c);
    const float good = p.update(1.0f, 0.0f, kDt);
    assert_near(p.update(1.0f, 0.5f, 0.0f), good, kTol);
    assert_near(p.update(1.0f, 0.5f, -kDt), good, kTol);
}

// Ett långt glapp (sim:en pausad, FC:n tappad) ska nollställa I och D i
// stället för att integrera ett enormt dt.
ZTEST(pid, test_long_dt_resets)
{
    pid::Config c = p_only(0.0f);
    c.ki = 1.0f;
    c.kd = 1.0f;
    c.max_dt_s = 0.1f;
    c.out_min = -100.0f;
    c.out_max = 100.0f;
    pid::Pid p(c);
    for (int i = 0; i < 10; i++) {
        p.update(1.0f, 0.0f, kDt);
    }
    const float u = p.update(1.0f, 50.0f, 5.0f);
    zassert_within(p.integral(), 0.0f, kTol);
    zassert_within(u, 0.0f, kTol, "varken I eller D efter glapp, fick %f", double(u));
}

// Closed loop: rate-loopen för roll mot en enkel modell av drönaren
// (I·ω' = τ - störning, motorerna som första ordningens fördröjning).
// PI(D) ska nå börvärdet utan kvarstående fel trots störmomentet.
ZTEST(pid, test_closed_loop_rate_with_disturbance)
{
    pid::Config c;
    c.kp = 0.08f;
    c.ki = 0.2f;
    c.kd = 0.001f;
    c.d_cutoff_hz = 20.0f;
    c.out_min = -0.5f;
    c.out_max = 0.5f;
    pid::Pid p(c);

    const float inertia = airframe::kInertiaKgM2[0];
    const float motor_tau_s = 0.07f;  // mitt i 50–80 ms (airframe.hpp)
    const float disturbance_nm = 0.02f;
    const float target = 1.0f;  // rad/s
    constexpr int kSubsteps = 10;

    float rate = 0.0f;
    float torque = 0.0f;
    float peak = 0.0f;
    for (int k = 0; k < 300; k++) {  // 3 s
        const float u = p.update(target, rate, kDt);
        zassert_true(isfinite(u));
        const float h = kDt / kSubsteps;
        for (int s = 0; s < kSubsteps; s++) {
            torque += (u - torque) * h / motor_tau_s;
            rate += (torque - disturbance_nm) / inertia * h;
        }
        peak = fmaxf(peak, rate);
    }
    zassert_within(rate, target, 0.01f, "rate=%f", double(rate));
    zassert_true(peak < 1.4f * target, "översläng %f", double(peak));
}
