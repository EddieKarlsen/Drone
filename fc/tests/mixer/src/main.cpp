#include <math.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "airframe.hpp"
#include "mixer.hpp"

namespace {

using airframe::kNumRotors;
using airframe::kThrustMaxN;
using airframe::kThrustMinN;

const mixer::Mixer<kNumRotors> mix(airframe::kRotors, kThrustMinN, kThrustMaxN);

constexpr float kTol = 1e-4f;

void assert_wrench_eq(const mixer::Wrench &a, const mixer::Wrench &b)
{
    zassert_within(a.thrust_n, b.thrust_n, kTol, "thrust %f != %f", double(a.thrust_n),
                   double(b.thrust_n));
    for (int i = 0; i < 3; i++) {
        zassert_within(a.torque_nm[i], b.torque_nm[i], kTol, "torque[%d] %f != %f", i,
                       double(a.torque_nm[i]), double(b.torque_nm[i]));
    }
}

}  // namespace

ZTEST_SUITE(mixer, NULL, NULL, NULL, NULL, NULL);

ZTEST(mixer, test_geometry_invertible)
{
    zassert_true(mix.valid());
}

ZTEST(mixer, test_hover_splits_evenly)
{
    float f[kNumRotors];
    const bool sat = mix.mix({8.0f, {0, 0, 0}}, f);
    zassert_false(sat);
    for (float fi : f) {
        zassert_within(fi, 2.0f, kTol);
    }
}

// Mixern ska vara inversen av allokeringen: B · mix(w) == w så länge
// inget mättas.
ZTEST(mixer, test_roundtrip_unsaturated)
{
    const mixer::Wrench cases[] = {
        {8.0f, {0.2f, 0.0f, 0.0f}},
        {8.0f, {0.0f, -0.3f, 0.0f}},
        {8.0f, {0.0f, 0.0f, 0.1f}},
        {12.0f, {-0.15f, 0.25f, -0.05f}},
    };
    for (const auto &w : cases) {
        float f[kNumRotors];
        zassert_false(mix.mix(w, f));
        assert_wrench_eq(mix.wrench(f), w);
    }
}

// Positivt roll-moment ska ge mer thrust på rotorerna med y > 0, positivt
// pitch-moment mer på rotorerna med x < 0, och positivt yaw-moment mer på
// rotorerna med positiv yaw-koefficient.
ZTEST(mixer, test_torque_signs_follow_layout)
{
    const float base = 2.0f;
    for (int axis = 0; axis < 3; axis++) {
        mixer::Wrench w{4 * base, {0, 0, 0}};
        w.torque_nm[axis] = 0.1f;
        float f[kNumRotors];
        mix.mix(w, f);
        for (int i = 0; i < kNumRotors; i++) {
            const auto &r = airframe::kRotors[i];
            const float lever = axis == 0 ? r.y_m : (axis == 1 ? -r.x_m : r.yaw_coeff);
            if (lever > 0) {
                zassert_true(f[i] > base, "axel %d rotor %d borde öka", axis, i);
            } else {
                zassert_true(f[i] < base, "axel %d rotor %d borde minska", axis, i);
            }
        }
    }
}

ZTEST(mixer, test_idle_is_min_thrust_not_saturated)
{
    float f[kNumRotors];
    zassert_false(mix.mix({0.0f, {0, 0, 0}}, f));
    for (float fi : f) {
        zassert_within(fi, kThrustMinN, kTol);
    }
}

// För mycket thrust: allt mättas uppåt, men momentet ska behållas genom att
// thrust offras.
ZTEST(mixer, test_thrust_saturation_keeps_torque)
{
    const mixer::Wrench w{4 * kThrustMaxN, {0.2f, 0.0f, 0.0f}};
    float f[kNumRotors];
    zassert_true(mix.mix(w, f));
    for (float fi : f) {
        zassert_true(fi <= kThrustMaxN + kTol);
        zassert_true(fi >= kThrustMinN - kTol);
    }
    const mixer::Wrench got = mix.wrench(f);
    zassert_within(got.torque_nm[0], 0.2f, kTol, "rollmomentet ska behållas");
    zassert_true(got.thrust_n < w.thrust_n);
}

// Omöjligt stort moment: skalas ner men behåller riktningen.
ZTEST(mixer, test_torque_saturation_keeps_direction)
{
    const mixer::Wrench w{4 * 5.0f, {3.0f, -3.0f, 0.0f}};
    float f[kNumRotors];
    zassert_true(mix.mix(w, f));
    for (float fi : f) {
        zassert_true(fi <= kThrustMaxN + kTol);
        zassert_true(fi >= kThrustMinN - kTol);
    }
    const mixer::Wrench got = mix.wrench(f);
    zassert_true(got.torque_nm[0] > 0.0f && got.torque_nm[1] < 0.0f);
    zassert_within(got.torque_nm[0], -got.torque_nm[1], kTol, "förhållandet ska behållas");
}

ZTEST(mixer, test_invert4x4_singular)
{
    const float singular[4][4] = {{1, 2, 3, 4}, {2, 4, 6, 8}, {0, 1, 0, 0}, {0, 0, 1, 0}};
    float out[4][4];
    zassert_false(mixer::invert4x4(singular, out));
}
