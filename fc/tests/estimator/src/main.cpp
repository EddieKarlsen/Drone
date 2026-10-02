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
