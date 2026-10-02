#ifndef DRONE_FC_ESTIMATOR_HPP_
#define DRONE_FC_ESTIMATOR_HPP_

// Attitydskattning från gyro och accelerometer: ett komplementärfilter på
// kvaternionform (Mahony). Ren C++ utan Zephyr-beroenden.
//
//   e = â × v̂                        fel mellan uppmätt och skattad gravitation
//   b ← b - ki·e·dt                  skattad gyrobias
//   ω = gyro - b + kp·e
//   q ← q + ½ q ⊗ (ω, 0) dt          (normaliseras)
//
// â är accelerometerns riktning och v̂ gravitationens riktning enligt den
// nuvarande skattningen, båda i kroppsramen. Gyrot ger de snabba
// ändringarna, och felet e drar sakta skattningen mot accelerometern med
// tidskonstanten 1/kp (kp = 1 rad/s motsvarar α ≈ 0,99 vid 100 Hz i den
// klassiska formen α·gyro + (1-α)·accel). I-delen skattar gyrots bias.
//
// Begränsningar:
// - Yaw går inte att korrigera med accelerometern (gravitationen är
//   parallell med yaw-axeln), så yaw är integrerat gyro och driver.
//   Startar på 0. Behöver magnetometer eller GPS-kurs på hårdvara.
// - En multirotor utan luftmotstånd mäter i luften bara thrusten, längs
//   kroppens z, oavsett lutning. Accelerometern säger då "nivå", så kp
//   måste vara lågt och gyrot bära manövrerna.
// - Korrektionen hoppas över när |a| avviker mer än accel_gate från g
//   (takeoff, stötar mot marken). Initieringen likaså.
//
// Snabb inriktning: den första align_time_s efter initieringen används
// kp_align och ingen biasinlärning. Då rättas ett fel från initieringen
// (drönaren rörd eller stött vid uppstart) innan den kan armas, utan att
// felet hamnar i biasskattningen.

#include <stdint.h>

namespace estimator {

struct Config {
    float kp = 1.0f;                // rad/s per enhet fel
    float kp_align = 10.0f;         // under inriktningen
    float align_time_s = 1.0f;
    float ki = 0.05f;               // biasskattning
    float max_bias_rad_s = 0.2f;    // gräns för biasskattningen
    float accel_gate = 0.15f;       // tillåten avvikelse från g (andel)
    float max_dt_s = 0.1f;          // längre dt: steget hoppas över
};

class AttitudeFilter {
public:
    explicit AttitudeFilter(const Config &cfg) : cfg_(cfg) {}

    // Ett steg. accel i m/s² (specifik kraft), gyro i rad/s, båda i
    // kroppsramen. Första giltiga samplet initierar roll/pitch från
    // accelerometern (drönaren antas stå still). Ogiltiga indata
    // (NaN/inf, dt <= 0 eller för stort) lämnar skattningen orörd.
    void update(const float accel[3], const float gyro[3], float dt_s);

    bool initialized() const { return initialized_; }
    // Kvaternion x, y, z, w (kropp -> värld), som sim:ens.
    const float *quat() const { return q_; }
    void euler(float rpy[3]) const;
    // Gyro minus skattad bias (senaste steget).
    const float *rate() const { return rate_; }
    const float *gyro_bias() const { return bias_; }

private:
    void init_from_accel(const float accel[3]);

    Config cfg_;
    bool initialized_ = false;
    float align_left_s_ = 0.0f;
    float q_[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float bias_[3] = {};
    float rate_[3] = {};
};

}  // namespace estimator

#endif /* DRONE_FC_ESTIMATOR_HPP_ */
