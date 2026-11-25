#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "estimator.hpp"

namespace {

constexpr float kDt = 0.01f;
constexpr float kG = 9.81f;
constexpr float kDeg = float(M_PI) / 180.0f;

// Vad accelerometern mäter i vila vid roll/pitch (yaw spelar ingen roll).
void accel_at(float roll, float pitch, float a[3])
{
    a[0] = -kG * sinf(pitch);
    a[1] = kG * sinf(roll) * cosf(pitch);
    a[2] = kG * cosf(roll) * cosf(pitch);
}

struct Rpy {
    float r, p, y;
};

Rpy run(estimator::AttitudeFilter &f, const float a[3], const float g[3], float seconds)
{
    for (int i = 0; i < int(seconds / kDt); i++) {
        f.update(a, g, kDt);
    }
    float rpy[3];
    f.euler(rpy);
    return {rpy[0], rpy[1], rpy[2]};
}

}  // namespace

ZTEST_SUITE(estimator, NULL, NULL, NULL, NULL, NULL);

ZTEST(estimator, test_not_initialized_before_first_sample)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    zassert_false(f.initialized());
}

// Första samplet sätter roll/pitch direkt från accelerometern.
ZTEST(estimator, test_initializes_from_accel)
{
    const float cases[][2] = {{0, 0}, {20, 0}, {0, -15}, {-30, 25}};
    for (const auto &c : cases) {
        estimator::AttitudeFilter f{estimator::Config{}};
        float a[3];
        accel_at(c[0] * kDeg, c[1] * kDeg, a);
        const float g[3] = {};
        f.update(a, g, kDt);
        zassert_true(f.initialized());
        float rpy[3];
        f.euler(rpy);
        zassert_within(rpy[0], c[0] * kDeg, 1e-3f, "roll %f", double(rpy[0]));
        zassert_within(rpy[1], c[1] * kDeg, 1e-3f, "pitch %f", double(rpy[1]));
        zassert_within(rpy[2], 0.0f, 1e-3f, "yaw startar på 0");
    }
}

// Initieringen väntar på en accelerometer som ser ut som gravitation: en
// stöt (drönaren tappad på marken) ska inte bli startattityden.
ZTEST(estimator, test_init_ignores_impact)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float impact[3] = {6.0f, -4.0f, 18.0f};  // ca 2 g, snett
    const float g[3] = {};
    f.update(impact, g, kDt);
    zassert_false(f.initialized());
    float a[3];
    accel_at(5.0f * kDeg, 0.0f, a);
    f.update(a, g, kDt);
    zassert_true(f.initialized());
    float rpy[3];
    f.euler(rpy);
    zassert_within(rpy[0], 5.0f * kDeg, 1e-3f);
}

// Snabb inriktning: ett fel strax efter initieringen ska vara borta inom
// en halv sekund (kp_align), utan att det lärs in som gyrobias.
ZTEST(estimator, test_fast_alignment)
{
    estimator::Config cfg;
    estimator::AttitudeFilter f{cfg};
    float a[3];
    accel_at(0.0f, 0.0f, a);
    const float g[3] = {};
    f.update(a, g, kDt);
    accel_at(20.0f * kDeg, 0.0f, a);
    const Rpy e = run(f, a, g, 0.5f);
    zassert_within(e.r, 20.0f * kDeg, 0.5f * kDeg, "roll %f", double(e.r));
    zassert_within(f.gyro_bias()[0], 0.0f, 1e-6f, "ingen biasinlärning under inriktningen");
}

// Efter inriktningen gäller den långsamma förstärkningen igen.
ZTEST(estimator, test_alignment_ends)
{
    estimator::Config cfg;
    cfg.ki = 0.0f;
    estimator::AttitudeFilter f{cfg};
    float a[3];
    accel_at(0.0f, 0.0f, a);
    const float g[3] = {};
    f.update(a, g, kDt);
    run(f, a, g, cfg.align_time_s + 0.1f);
    accel_at(20.0f * kDeg, 0.0f, a);
    const Rpy e = run(f, a, g, 0.3f);
    // kp = 1: ca 26 % av vägen efter 0,3 s (kp_align hade gett ~95 %).
    zassert_true(e.r < 0.4f * 20.0f * kDeg, "roll %f", double(e.r));
}

// Ingen giltig gravitation (fritt fall, NaN): ingen initiering.
ZTEST(estimator, test_no_init_without_gravity)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float zero[3] = {};
    const float nan3[3] = {NAN, 0.0f, kG};
    f.update(zero, zero, kDt);
    f.update(nan3, zero, kDt);
    zassert_false(f.initialized());
}

ZTEST(estimator, test_static_level_stays_level)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float a[3] = {0.0f, 0.0f, kG};
    const float g[3] = {};
    const Rpy e = run(f, a, g, 10.0f);
    zassert_within(e.r, 0.0f, 1e-4f);
    zassert_within(e.p, 0.0f, 1e-4f);
    zassert_within(e.y, 0.0f, 1e-4f);
}

// Snabb rotation: gyrot ska bära den, inte accelerometern. Rotera 0,5 rad
// på 0,5 s med accelerometern konsekvent hela vägen.
ZTEST(estimator, test_tracks_rotation_with_gyro)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    float a[3];
    accel_at(0.0f, 0.0f, a);
    const float still[3] = {};
    f.update(a, still, kDt);
    const float g[3] = {1.0f, 0.0f, 0.0f};
    for (int i = 1; i <= 50; i++) {
        accel_at(float(i) * kDt, 0.0f, a);
        f.update(a, g, kDt);
    }
    float rpy[3];
    f.euler(rpy);
    zassert_within(rpy[0], 0.5f, 0.01f, "roll %f", double(rpy[0]));
}

// Yaw är bara integrerat gyro: accelerometern kan inte rätta den.
ZTEST(estimator, test_yaw_follows_gyro)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float a[3] = {0.0f, 0.0f, kG};
    const float g[3] = {0.0f, 0.0f, 0.5f};
    f.update(a, g, kDt);
    const Rpy e = run(f, a, g, 1.0f);
    zassert_within(e.y, 0.5f, 0.01f, "yaw %f", double(e.y));
}

// Fel attityd (gyrot har tappat bort sig): accelerometern drar tillbaka
// den med tidskonstanten 1/kp.
ZTEST(estimator, test_converges_to_accel)
{
    estimator::Config cfg;
    cfg.ki = 0.0f;
    cfg.align_time_s = 0.0f;
    estimator::AttitudeFilter f{cfg};
    float a[3];
    accel_at(0.0f, 0.0f, a);
    const float g[3] = {};
    f.update(a, g, kDt);  // initierad nivå
    accel_at(20.0f * kDeg, -10.0f * kDeg, a);
    Rpy e = run(f, a, g, 1.0f / cfg.kp);
    // Efter en tidskonstant: ca 63 % av vägen (småvinkel).
    zassert_true(e.r > 0.5f * 20.0f * kDeg && e.r < 0.8f * 20.0f * kDeg, "roll %f", double(e.r));
    e = run(f, a, g, 5.0f / cfg.kp);
    zassert_within(e.r, 20.0f * kDeg, 0.5f * kDeg);
    zassert_within(e.p, -10.0f * kDeg, 0.5f * kDeg);
}

// Gyrobias: skattningen ska inte driva iväg, och biasen ska skattas.
ZTEST(estimator, test_estimates_gyro_bias)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float a[3] = {0.0f, 0.0f, kG};
    const float bias[3] = {0.03f, -0.02f, 0.0f};
    f.update(a, bias, kDt);
    const Rpy e = run(f, a, bias, 120.0f);
    zassert_within(e.r, 0.0f, 0.2f * kDeg, "roll %f", double(e.r));
    zassert_within(e.p, 0.0f, 0.2f * kDeg, "pitch %f", double(e.p));
    zassert_within(f.gyro_bias()[0], bias[0], 0.002f, "bias x %f", double(f.gyro_bias()[0]));
    zassert_within(f.gyro_bias()[1], bias[1], 0.002f, "bias y %f", double(f.gyro_bias()[1]));
    zassert_within(f.rate()[0], 0.0f, 0.002f, "rate ska vara biaskorrigerad");
}

// Utan biasskattning ger samma bias ett kvarstående fel (bias/kp).
ZTEST(estimator, test_bias_without_ki_gives_offset)
{
    estimator::Config cfg;
    cfg.ki = 0.0f;
    estimator::AttitudeFilter f{cfg};
    const float a[3] = {0.0f, 0.0f, kG};
    const float bias[3] = {0.03f, 0.0f, 0.0f};
    f.update(a, bias, kDt);
    const Rpy e = run(f, a, bias, 20.0f);
    zassert_within(e.r, 0.03f / cfg.kp, 0.003f, "roll %f", double(e.r));
}

ZTEST(estimator, test_bias_estimate_is_limited)
{
    estimator::Config cfg;
    estimator::AttitudeFilter f{cfg};
    const float a[3] = {0.0f, 0.0f, kG};
    const float bias[3] = {1.0f, 0.0f, 0.0f};
    f.update(a, bias, kDt);
    run(f, a, bias, 120.0f);
    zassert_within(f.gyro_bias()[0], cfg.max_bias_rad_s, 1e-5f);
}

// Stark acceleration (takeoff, stöt): accelerometern visar inte
// gravitationen, så den ska inte få dra i skattningen.
ZTEST(estimator, test_ignores_accel_far_from_g)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float level[3] = {0.0f, 0.0f, kG};
    const float g[3] = {};
    f.update(level, g, kDt);
    const float kick[3] = {0.0f, 0.5f * kG, 1.3f * kG};  // |a| ≈ 1,4 g, "lutar" 21°
    const Rpy e = run(f, kick, g, 2.0f);
    zassert_within(e.r, 0.0f, 1e-4f, "roll %f", double(e.r));
}

ZTEST(estimator, test_invalid_input_holds_estimate)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    float a[3];
    accel_at(10.0f * kDeg, 0.0f, a);
    const float g[3] = {};
    f.update(a, g, kDt);
    float before[4];
    for (int i = 0; i < 4; i++) {
        before[i] = f.quat()[i];
    }
    const float spin[3] = {5.0f, 5.0f, 5.0f};
    const float nan3[3] = {NAN, 0.0f, 0.0f};
    const float inf3[3] = {0.0f, INFINITY, 0.0f};
    f.update(nan3, g, kDt);
    f.update(a, inf3, kDt);
    f.update(a, spin, 0.0f);
    f.update(a, spin, -kDt);
    f.update(a, spin, 1.0f);  // glapp
    f.update(a, spin, NAN);
    for (int i = 0; i < 4; i++) {
        zassert_within(f.quat()[i], before[i], 1e-7f, "q[%d]", i);
    }
}

ZTEST(estimator, test_quaternion_stays_normalized)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float a[3] = {1.0f, -2.0f, kG};
    const float g[3] = {2.0f, -3.0f, 1.5f};
    f.update(a, g, kDt);
    run(f, a, g, 30.0f);
    const float *q = f.quat();
    zassert_within(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1.0f, 1e-5f);
}

// --- Accelerationskompensation ---------------------------------------------------
//
// En multirotor i konstant acceleration i sidled lutar så att thrusten ger
// accelerationen. Accelerometern mäter då bara thrusten, längs kroppens z:
// f = (0, 0, g/cos θ), och utan kompensation ser det ut som "plant". Med
// den kända accelerationen a_w (världsram) jämför filtret i stället med
// Rᵀ·(a_w + g·ẑ), och lutningen står kvar.

namespace {

struct AccelCase {
    int axis;     // 0 = roll (acceleration i −y), 1 = pitch (acceleration i +x)
    float tilt;   // rad
};

// Vila 2 s (initiering och inriktning), luta upp på 0,5 s, håll 5 s.
// Returnerar största |fel| i lutningen under hållningen och slutfelet.
struct AccelResult {
    float max_err, final_err;
};

AccelResult accelerate(const AccelCase &c, bool comp, const float *override_aw = nullptr)
{
    estimator::AttitudeFilter f{estimator::Config{}};
    const float rest[3] = {0.0f, 0.0f, kG};
    const float zero[3] = {};
    const float zero_aw[2] = {};
    for (int i = 0; i < 200; i++) {
        f.update(rest, zero, kDt, comp ? zero_aw : nullptr);
    }
    constexpr float kRampS = 0.5f;
    AccelResult r{0.0f, 0.0f};
    const int ramp = int(kRampS / kDt), hold = int(5.0f / kDt);
    for (int i = 1; i <= ramp + hold; i++) {
        const float tilt = i <= ramp ? c.tilt * float(i) / float(ramp) : c.tilt;
        float gyro[3] = {};
        gyro[c.axis] = i <= ramp ? c.tilt / kRampS : 0.0f;
        const float a[3] = {0.0f, 0.0f, kG / cosf(tilt)};
        float aw[2] = {};
        if (c.axis == 1) {
            aw[0] = kG * tanf(tilt);
        } else {
            aw[1] = -kG * tanf(tilt);
        }
        f.update(a, gyro, kDt, override_aw ? override_aw : (comp ? aw : nullptr));
        float rpy[3];
        f.euler(rpy);
        const float err = fabsf(rpy[c.axis] - tilt);
        if (i > ramp) {
            r.max_err = fmaxf(r.max_err, err);
        }
        r.final_err = err;
    }
    return r;
}

const AccelCase kAccelCases[] = {{1, 0.15f}, {1, -0.2f}, {0, 0.15f}, {0, -0.1f}};

}  // namespace

ZTEST(estimator, test_accel_comp_holds_tilt_during_acceleration)
{
    for (const AccelCase &c : kAccelCases) {
        const AccelResult r = accelerate(c, true);
        zassert_true(r.max_err < 5e-3f, "axel %d lutning %f: max fel %f", c.axis, double(c.tilt),
                     double(r.max_err));
    }
}

// Begränsningen som kompensationen tar bort: utan den dras skattningen mot
// "plant" (estimator.hpp).
ZTEST(estimator, test_without_accel_comp_drifts_toward_level)
{
    for (const AccelCase &c : kAccelCases) {
        const AccelResult r = accelerate(c, false);
        zassert_true(r.final_err > 0.5f * fabsf(c.tilt), "axel %d lutning %f: slutfel %f", c.axis,
                     double(c.tilt), double(r.final_err));
    }
}

// a_w = 0 är samma sak som ingen kompensation (vila, svävning).
ZTEST(estimator, test_accel_comp_zero_is_uncompensated)
{
    float a[3];
    accel_at(10.0f * kDeg, -5.0f * kDeg, a);
    const float g[3] = {0.01f, -0.02f, 0.0f};
    const float zero_aw[2] = {};
    estimator::AttitudeFilter plain{estimator::Config{}}, comp{estimator::Config{}};
    const float level[3] = {0.0f, 0.0f, kG};
    plain.update(level, g, kDt);
    comp.update(level, g, kDt, zero_aw);
    for (int i = 0; i < 500; i++) {
        plain.update(a, g, kDt);
        comp.update(a, g, kDt, zero_aw);
    }
    for (int i = 0; i < 4; i++) {
        zassert_within(plain.quat()[i], comp.quat()[i], 1e-6f, "q[%d]", i);
    }
    for (int i = 0; i < 3; i++) {
        zassert_within(plain.gyro_bias()[i], comp.gyro_bias()[i], 1e-6f, "bias[%d]", i);
    }
}

// Ogiltig a_w (NaN/inf) används inte: filtret korrigerar som utan kompensation.
ZTEST(estimator, test_accel_comp_ignores_non_finite)
{
    const float bad[][2] = {{NAN, 0.0f}, {0.0f, INFINITY}};
    for (const auto &aw : bad) {
        const AccelResult with_bad = accelerate(kAccelCases[0], true, aw);
        const AccelResult plain = accelerate(kAccelCases[0], false);
        zassert_within(with_bad.final_err, plain.final_err, 1e-6f);
    }
}

// --- Accelerationen ur hastigheten ------------------------------------------------

ZTEST(estimator, test_horizontal_accel_needs_two_samples)
{
    estimator::HorizontalAccel d{estimator::HorizontalAccelConfig{}};
    zassert_false(d.valid());
    const float v[2] = {1.0f, 2.0f};
    d.update(v, kDt);
    zassert_false(d.valid(), "en hastighet ger ingen derivata");
    d.update(v, kDt);
    zassert_true(d.valid());
    zassert_within(d.accel()[0], 0.0f, 1e-6f);
    zassert_within(d.accel()[1], 0.0f, 1e-6f);
}

// Konstant acceleration: derivatan når den efter några tidskonstanter.
ZTEST(estimator, test_horizontal_accel_tracks_ramp)
{
    estimator::HorizontalAccel d{estimator::HorizontalAccelConfig{}};
    for (int i = 0; i <= 100; i++) {
        const float t = float(i) * kDt;
        const float v[2] = {1.5f * t, -0.5f * t};
        d.update(v, kDt);
    }
    zassert_within(d.accel()[0], 1.5f, 0.01f, "ax %f", double(d.accel()[0]));
    zassert_within(d.accel()[1], -0.5f, 0.01f, "ay %f", double(d.accel()[1]));
}

// Ett hopp i hastigheten (brus, tappat sampel) dämpas av lågpasset: ett
// steg på 0,1 m/s ger inte 10 m/s² ut.
ZTEST(estimator, test_horizontal_accel_is_low_pass)
{
    const estimator::HorizontalAccelConfig cfg{};
    estimator::HorizontalAccel d{cfg};
    const float v0[2] = {0.0f, 0.0f}, v1[2] = {0.1f, 0.0f};
    d.update(v0, kDt);
    d.update(v0, kDt);
    d.update(v1, kDt);
    const float expected = 0.1f / kDt * kDt / (cfg.tau_s + kDt);
    zassert_within(d.accel()[0], expected, 1e-4f, "ax %f", double(d.accel()[0]));
    zassert_true(d.accel()[0] < 0.5f * 0.1f / kDt);
}

// NaN/inf eller ogiltigt dt: derivatan börjar om och är ogiltig tills två
// nya hastigheter har kommit.
ZTEST(estimator, test_horizontal_accel_restarts_on_invalid_input)
{
    estimator::HorizontalAccel d{estimator::HorizontalAccelConfig{}};
    const float v[2] = {1.0f, 0.0f}, bad[2] = {NAN, 0.0f};
    d.update(v, kDt);
    d.update(v, kDt);
    zassert_true(d.valid());
    d.update(bad, kDt);
    zassert_false(d.valid());
    d.update(v, kDt);
    zassert_false(d.valid());
    d.update(v, kDt);
    zassert_true(d.valid());

    d.update(v, 0.0f);
    zassert_false(d.valid(), "dt = 0");
    d.update(v, kDt);
    d.update(v, 1.0f);
    zassert_false(d.valid(), "för stort dt (glapp)");
}
