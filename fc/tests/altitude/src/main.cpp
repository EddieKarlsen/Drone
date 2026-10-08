#include <math.h>
#include <stdint.h>

// ztest:s tc_util.h gör en C-cast av en CONFIG_-konstant, och varningen
// hamnar i autoconf.h (-imacros), som inte räknas som system-header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <zephyr/ztest.h>
#pragma GCC diagnostic pop

#include "altitude.hpp"

namespace {

constexpr float kDt = 0.01f;          // IMU 100 Hz
constexpr int64_t kDtUs = 10000;
constexpr int kBaroEvery = 4;         // barometer 25 Hz
constexpr float kG = 9.81f;
constexpr float kDeg = float(M_PI) / 180.0f;
const float kLevel[4] = {0.0f, 0.0f, 0.0f, 1.0f};

// Deterministiskt brus (xorshift32 + Box–Muller), så att testerna är
// reproducerbara.
class Rng {
public:
    float gauss()
    {
        const float u1 = (float(next() >> 8) + 1.0f) / 16777217.0f;  // (0, 1]
        const float u2 = float(next() >> 8) / 16777216.0f;
        return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * float(M_PI) * u2);
    }

private:
    uint32_t next()
    {
        s_ ^= s_ << 13;
        s_ ^= s_ >> 17;
        s_ ^= s_ << 5;
        return s_;
    }
    uint32_t s_ = 2463534242u;
};

// Sann vertikal rörelse, integrerad som filtret gör det.
struct Truth {
    float h = 0.0f;
    float v = 0.0f;
    int64_t t_us = 0;
    int steps = 0;
};

struct Sensors {
    float accel_bias = 0.0f;  // m/s², längs kroppens z
    float baro_sigma = 0.0f;  // m
    Rng rng;
};

// Ett IMU-steg med sann vertikal acceleration a (drönaren i nivå), och ett
// barometersampel vart fjärde steg.
void step(estimator::AltitudeFilter &f, Truth &t, Sensors &s, float a)
{
    t.v += a * kDt;
    t.h += t.v * kDt;
    t.t_us += kDtUs;
    const float accel[3] = {0.0f, 0.0f, kG + a + s.accel_bias};
    f.predict(accel, kLevel, kDt);
    if (++t.steps % kBaroEvery == 0) {
        f.correct(t.h + s.baro_sigma * s.rng.gauss(), t.t_us);
    }
}

void run(estimator::AltitudeFilter &f, Truth &t, Sensors &s, float a, float seconds)
{
    for (int i = 0; i < int(seconds / kDt + 0.5f); i++) {
        step(f, t, s, a);
    }
}

// Initierad på höjden h vid t = 0 (init_samples sampel, de sista vid t = 0).
estimator::AltitudeFilter started(const estimator::AltitudeConfig &cfg = {}, float h = 0.0f)
{
    estimator::AltitudeFilter f{cfg};
    for (int i = cfg.init_samples - 1; i >= 0; i--) {
        f.correct(h, -int64_t(i) * 40000);
    }
    return f;
}

}  // namespace

ZTEST_SUITE(altitude, NULL, NULL, NULL, NULL, NULL);

ZTEST(altitude, test_predict_waits_for_baro)
{
    estimator::AltitudeFilter f{estimator::AltitudeConfig{}};
    const float accel[3] = {0.0f, 0.0f, kG + 1.0f};
    f.predict(accel, kLevel, kDt);
    zassert_false(f.initialized());
    zassert_within(f.altitude(), 0.0f, 1e-9f);
    zassert_within(f.climb_rate(), 0.0f, 1e-9f);
}

// Initieringen är medelvärdet av de första init_samples sampel.
ZTEST(altitude, test_initializes_from_mean_of_baro)
{
    estimator::AltitudeConfig cfg;
    estimator::AltitudeFilter f{cfg};
    for (int i = 0; i < cfg.init_samples - 1; i++) {
        f.correct(i % 2 == 0 ? 12.0f : 13.0f, int64_t(i) * 40000);
        zassert_false(f.initialized(), "sampel %d", i);
    }
    f.correct(15.0f, int64_t(cfg.init_samples) * 40000);
    zassert_true(f.initialized());
    // 12 st 12,0, 12 st 13,0 och en 15,0: (144 + 156 + 15) / 25 = 12,6.
    zassert_within(f.altitude(), 12.6f, 1e-4f, "h %f", double(f.altitude()));
    zassert_within(f.climb_rate(), 0.0f, 1e-9f);
    zassert_within(f.accel_bias(), 0.0f, 1e-9f);
}

// Glapp under initieringen: medelvärdet börjar om.
ZTEST(altitude, test_init_restarts_after_gap)
{
    estimator::AltitudeConfig cfg;
    estimator::AltitudeFilter f{cfg};
    for (int i = 0; i < cfg.init_samples - 1; i++) {
        f.correct(50.0f, int64_t(i) * 40000);
    }
    int64_t t_us = int64_t(cfg.init_samples) * 40000 + 1000000;
    for (int i = 0; i < cfg.init_samples - 1; i++) {
        f.correct(2.0f, t_us);
        t_us += 40000;
    }
    zassert_false(f.initialized());
    f.correct(2.0f, t_us);
    zassert_true(f.initialized());
    zassert_within(f.altitude(), 2.0f, 1e-5f, "h %f", double(f.altitude()));
}

// Ogiltiga och dubbla sampel räknas inte med i initieringen.
ZTEST(altitude, test_init_ignores_invalid_samples)
{
    estimator::AltitudeConfig cfg;
    estimator::AltitudeFilter f{cfg};
    f.correct(1.0f, 0);
    f.correct(NAN, 40000);
    f.correct(99.0f, 0);  // samma tidsstämpel
    for (int i = 1; i < cfg.init_samples; i++) {
        f.correct(1.0f, int64_t(i) * 40000);
    }
    zassert_true(f.initialized());
    zassert_within(f.altitude(), 1.0f, 1e-5f, "h %f", double(f.altitude()));
}

ZTEST(altitude, test_static_stays_put)
{
    estimator::AltitudeFilter f = started();
    Truth t;
    Sensors s;
    run(f, t, s, 0.0f, 10.0f);
    zassert_within(f.altitude(), 0.0f, 1e-5f);
    zassert_within(f.climb_rate(), 0.0f, 1e-5f);
}

// Med konsekventa data följer filtret en stigning utan eftersläpning:
// accelerometern bär rörelsen, barometern har inget att rätta.
ZTEST(altitude, test_tracks_climb_without_lag)
{
    estimator::AltitudeFilter f = started();
    Truth t;
    Sensors s;
    run(f, t, s, 1.0f, 1.0f);   // accelerera till 1 m/s
    run(f, t, s, 0.0f, 2.0f);   // stig
    zassert_within(f.climb_rate(), t.v, 1e-3f, "vz %f / %f", double(f.climb_rate()), double(t.v));
    run(f, t, s, -1.0f, 1.0f);  // bromsa
    zassert_within(t.h, 3.0f, 0.02f, "sann höjd %f", double(t.h));
    zassert_within(f.altitude(), t.h, 1e-3f, "h %f / %f", double(f.altitude()), double(t.h));
    zassert_within(f.climb_rate(), 0.0f, 1e-3f);
}

// Lutad hover: thrusten längs kroppens z är g/cos(φ), men den vertikala
// accelerationen är 0. Utan rotationen skulle höjden driva 1,3 m på 2 s.
ZTEST(altitude, test_rotates_accel_to_world)
{
    estimator::AltitudeFilter f = started();
    const float roll = 20.0f * kDeg;
    const float q[4] = {sinf(roll / 2.0f), 0.0f, 0.0f, cosf(roll / 2.0f)};
    const float accel[3] = {0.0f, 0.0f, kG / cosf(roll)};
    for (int i = 0; i < 200; i++) {
        f.predict(accel, q, kDt);
    }
    zassert_within(f.altitude(), 0.0f, 1e-3f, "h %f", double(f.altitude()));
}

// Fel höjd (t.ex. efter återställning): barometern drar tillbaka den.
ZTEST(altitude, test_converges_to_baro)
{
    estimator::AltitudeFilter f = started({}, 1.0f);
    Truth t;
    Sensors s;
    // Efter 3 s (ω·t ≈ 2) ska en bra bit av felet vara borta, men inte allt:
    // barometern får inte bara skrivas över.
    run(f, t, s, 0.0f, 3.0f);
    zassert_true(fabsf(f.altitude()) < 0.6f && fabsf(f.altitude()) > 0.02f, "h %f",
                 double(f.altitude()));
    run(f, t, s, 0.0f, 27.0f);
    zassert_within(f.altitude(), 0.0f, 0.01f, "h %f", double(f.altitude()));
    zassert_within(f.climb_rate(), 0.0f, 0.01f);
    zassert_within(f.accel_bias(), 0.0f, 0.01f);
}

// Konstant accelbias: skattas, och ger inget stationärt höjdfel.
ZTEST(altitude, test_estimates_accel_bias)
{
    estimator::AltitudeFilter f = started();
    Truth t;
    Sensors s;
    s.accel_bias = 0.2f;
    run(f, t, s, 0.0f, 60.0f);
    zassert_within(f.accel_bias(), 0.2f, 0.005f, "b %f", double(f.accel_bias()));
    zassert_within(f.altitude(), 0.0f, 0.005f, "h %f", double(f.altitude()));
    zassert_within(f.climb_rate(), 0.0f, 0.005f);
}

ZTEST(altitude, test_bias_estimate_is_limited)
{
    estimator::AltitudeConfig cfg;
    estimator::AltitudeFilter f = started(cfg);
    Truth t;
    Sensors s;
    s.accel_bias = 1.0f;
    run(f, t, s, 0.0f, 60.0f);
    zassert_within(f.accel_bias(), cfg.max_accel_bias_m_s2, 1e-6f, "b %f", double(f.accel_bias()));
}

// Brusig barometer (σ = 0,5 m vid 25 Hz): spridningen ska stämma med
// analysen i altitude.hpp (σ_h ≈ 12 cm, σ_v ≈ 8 cm/s vid ω = 0,7).
ZTEST(altitude, test_baro_noise_is_filtered)
{
    estimator::AltitudeFilter f = started();
    Truth t;
    Sensors s;
    s.baro_sigma = 0.5f;
    run(f, t, s, 0.0f, 20.0f);  // insvängning
    double sum_h2 = 0.0, sum_v2 = 0.0;
    int n = 0;
    for (int i = 0; i < 30000; i++) {  // 300 s
        step(f, t, s, 0.0f);
        const double eh = double(f.altitude() - t.h);
        const double ev = double(f.climb_rate() - t.v);
        sum_h2 += eh * eh;
        sum_v2 += ev * ev;
        n++;
    }
    const double sigma_h = sqrt(sum_h2 / n);
    const double sigma_v = sqrt(sum_v2 / n);
    TC_PRINT("σ_h = %d mm, σ_v = %d mm/s\n", int(sigma_h * 1000.0), int(sigma_v * 1000.0));
    zassert_true(sigma_h > 0.08 && sigma_h < 0.16, "σ_h %f", sigma_h);
    zassert_true(sigma_v > 0.05 && sigma_v < 0.11, "σ_v %f", sigma_v);
}

ZTEST(altitude, test_rejects_outlier)
{
    estimator::AltitudeFilter f = started();
    f.correct(0.0f, 40000);
    const float h = f.altitude();
    const float v = f.climb_rate();
    f.correct(20.0f, 80000);
    zassert_equal(f.rejected(), 1u);
    zassert_within(f.altitude(), h, 1e-9f);
    zassert_within(f.climb_rate(), v, 1e-9f);
}

// Ett bestående hopp större än grinden: efter max_rejected sampel i rad
// litar filtret på barometern.
ZTEST(altitude, test_resets_after_persistent_rejections)
{
    estimator::AltitudeConfig cfg;
    estimator::AltitudeFilter f = started(cfg);
    int64_t t_us = 0;
    for (int i = 0; i < cfg.max_rejected - 1; i++) {
        t_us += 40000;
        f.correct(5.0f, t_us);
    }
    zassert_within(f.altitude(), 0.0f, 1e-9f, "inte återställd än");
    t_us += 40000;
    f.correct(5.0f, t_us);
    zassert_within(f.altitude(), 5.0f, 1e-6f, "h %f", double(f.altitude()));
}

// Räkningen i rad börjar om vid ett godkänt sampel.
ZTEST(altitude, test_rejection_count_resets_on_good_sample)
{
    estimator::AltitudeConfig cfg;
    estimator::AltitudeFilter f = started(cfg);
    int64_t t_us = 0;
    for (int round = 0; round < 2; round++) {
        for (int i = 0; i < cfg.max_rejected - 1; i++) {
            t_us += 40000;
            f.correct(5.0f, t_us);
        }
        t_us += 40000;
        f.correct(0.0f, t_us);
    }
    zassert_equal(f.rejected(), uint32_t(2 * (cfg.max_rejected - 1)));
    zassert_within(f.altitude(), 0.0f, 1e-6f, "h %f", double(f.altitude()));
}

// Glapp i barometern: h har bara varit integrerad accelerometer och sätts
// till barometern.
ZTEST(altitude, test_resets_after_baro_gap)
{
    estimator::AltitudeFilter f = started();
    const float accel[3] = {0.0f, 0.0f, kG + 0.5f};
    for (int i = 0; i < 100; i++) {
        f.predict(accel, kLevel, kDt);
    }
    zassert_true(f.altitude() > 0.2f, "h %f", double(f.altitude()));
    f.correct(0.0f, 1000000);
    zassert_within(f.altitude(), 0.0f, 1e-9f, "h %f", double(f.altitude()));
}

ZTEST(altitude, test_invalid_input_holds_estimate)
{
    estimator::AltitudeFilter f = started();
    Truth t;
    Sensors s;
    run(f, t, s, 1.0f, 0.48f);  // slutar på ett barometersampel
    const float h = f.altitude(), v = f.climb_rate(), b = f.accel_bias();

    const float accel[3] = {0.0f, 0.0f, kG + 3.0f};
    const float nan3[3] = {NAN, 0.0f, kG};
    const float inf3[3] = {0.0f, 0.0f, INFINITY};
    const float nan_q[4] = {0.0f, NAN, 0.0f, 1.0f};
    f.predict(nan3, kLevel, kDt);
    f.predict(inf3, kLevel, kDt);
    f.predict(accel, nan_q, kDt);
    f.predict(accel, kLevel, 0.0f);
    f.predict(accel, kLevel, -kDt);
    f.predict(accel, kLevel, 1.0f);  // glapp
    f.predict(accel, kLevel, NAN);
    f.correct(NAN, t.t_us + 40000);
    f.correct(INFINITY, t.t_us + 40000);
    f.correct(h + 1.0f, t.t_us);          // samma tidsstämpel som förra
    f.correct(h + 1.0f, t.t_us - 40000);  // bakåt i tiden

    zassert_within(f.altitude(), h, 1e-9f);
    zassert_within(f.climb_rate(), v, 1e-9f);
    zassert_within(f.accel_bias(), b, 1e-9f);
}

// Samma ISA-formel som sim:ens barometer (bridge.py): 89874,56 Pa = 1000 m.
ZTEST(altitude, test_pressure_to_altitude)
{
    zassert_within(estimator::pressure_to_altitude(101325.0f), 0.0f, 1e-3f);
    zassert_within(estimator::pressure_to_altitude(89874.56f), 1000.0f, 0.05f);
    // Nära marken: ca 12 Pa per meter.
    const float h = estimator::pressure_to_altitude(101325.0f - 12.01f);
    zassert_within(h, 1.0f, 0.01f, "h %f", double(h));
}
