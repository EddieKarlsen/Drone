#ifndef DRONE_FC_ALTITUDE_HPP_
#define DRONE_FC_ALTITUDE_HPP_

// Höjdskattning från accelerometer och barometer: ett komplementärfilter
// av tredje ordningen (höjd, vertikal hastighet, accelerometerbias). Ren
// C++ utan Zephyr-beroenden.
//
// Prediktion, varje IMU-steg:
//   a_z = up(q) · f − g               specifik kraft roterad till världen
//   v  += (a_z − b)·dt
//   h  += v·dt
// Korrektion, varje barometersampel (dt_b sedan förra):
//   e  = h_baro − h
//   h += k1·e·dt_b,  v += k2·e·dt_b,  b −= k3·e·dt_b
//
// Felets dynamik får polynomet s³ + k1·s² + k2·s + k3. Med alla tre polerna
// i −ω blir k1 = 3ω, k2 = 3ω², k3 = ω³: ingen översläng och en enda ratt.
// Lågt ω litar mer på accelerometern. Barometerbruset (σ = 0,5 m vid 25 Hz)
// ger då teoretiskt σ_h ≈ 12 cm och σ_v ≈ 8 cm/s vid ω = 0,7 (14 cm och
// 13 cm/s vid ω = 1). Biastillståndet tar bort det stationära höjdfel som
// en konstant accelbias, ett fel i g eller ett litet attitydfel annars ger.
//
// Accelerometern är rätt data här, till skillnad från i attitydfiltret: i
// luften mäter den thrust/m längs kroppens z, och roterad till världen är
// det den verkliga vertikala accelerationen (luftmotstånd försummat).
//
// Robusthet:
// - Initieringen tar medelvärdet av de första init_samples
//   barometersamplen (25 st = 1 s ger σ ≈ 10 cm i stället för 50 cm från
//   ett enda sampel). Drönaren antas stå still under tiden.
// - Barometersampel längre än innovation_gate_m från skattningen kastas.
//   Efter max_rejected i rad litar filtret på barometern i stället: h sätts
//   till barometern (som PX4:s innovationsåterställning).
// - Glapp i barometern längre än max_baro_gap_s: h sätts till barometern,
//   eftersom h då bara är integrerad accelerometer.
// - Ogiltiga indata (NaN/inf, dt <= 0 eller för stort) lämnar skattningen
//   orörd.

#include <stdint.h>

namespace estimator {

// Tryck (Pa) -> höjd (m) enligt standardatmosfären (ISA) under 11 km. Samma
// formel som sim:ens barometer (../../sim/bridge.py). Absolut höjd behövs
// inte: commandern räknar mot markhöjden vid arm.
float pressure_to_altitude(float pressure_pa);

struct AltitudeConfig {
    float omega_rad_s = 0.7f;
    int init_samples = 25;           // barometersampel att medelvärdesbilda
    float max_accel_bias_m_s2 = 0.5f;
    float innovation_gate_m = 3.0f;  // ca 6σ vid σ = 0,5 m
    int max_rejected = 10;           // i rad, sedan återställs h
    float max_dt_s = 0.1f;           // IMU-steg, längre hoppas över
    float max_baro_gap_s = 0.5f;
};

class AltitudeFilter {
public:
    explicit AltitudeFilter(const AltitudeConfig &cfg);

    // Ett IMU-steg. accel i m/s² (specifik kraft, kroppsram), q = attityd
    // x, y, z, w (kropp -> värld). Gör inget förrän första barometersamplet.
    void predict(const float accel[3], const float q[4], float dt_s);

    // Ett barometersampel (höjd i m, tidsstämpel i sim-tid). De första
    // init_samples initierar höjden (v och b börjar på 0).
    void correct(float baro_altitude_m, int64_t timestamp_us);

    bool initialized() const { return initialized_; }
    float altitude() const { return h_; }
    float climb_rate() const { return v_; }
    float accel_bias() const { return b_; }
    // Kastade barometersampel totalt (för loggning).
    uint32_t rejected() const { return rejected_total_; }

private:
    void reset_to(float baro_altitude_m, int64_t timestamp_us);

    AltitudeConfig cfg_;
    float k1_, k2_, k3_;
    bool initialized_ = false;
    int init_count_ = 0;
    float init_sum_m_ = 0.0f;
    float h_ = 0.0f;
    float v_ = 0.0f;
    float b_ = 0.0f;
    int64_t last_baro_us_ = 0;
    int rejected_in_row_ = 0;
    uint32_t rejected_total_ = 0;
};

}  // namespace estimator

#endif /* DRONE_FC_ALTITUDE_HPP_ */
