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
//   kroppens z, oavsett lutning. Utan mer information säger accelerometern
//   då "nivå" under acceleration i sidled, och skattningen dras dit (70–90
//   mrad fel i closed-loop-testet). Därför accelerationskompensation, se
//   nedan. Utan den måste kp vara lågt och gyrot bära manövrerna.
// - Korrektionen hoppas över när |a| avviker mer än accel_gate från g
//   (takeoff, stötar mot marken). Initieringen likaså.
//
// Accelerationskompensation: med den horisontella accelerationen a_w i
// världsramen (t.ex. deriverad ur hastigheten, HorizontalAccel) jämförs
// accelerometern med den förväntade specifika kraften i stället för med
// gravitationen:
//
//   f_w = (a_x, a_y, up·f)          up·f = mätningens vertikala del
//   e   = â × normera(Rᵀ·f_w)
//
// Den vertikala delen tas från mätningen själv (roterad med skattningen),
// så filtret behöver ingen vertikal acceleration utifrån. Med rätt attityd
// är Rᵀ·f_w = f och felet noll även mitt i en acceleration. Med a_w = 0 är
// det samma som utan kompensation. Samma idé som hastighetsfusionen i
// PX4:s EKF, men utan att skatta hastigheten i filtret.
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
    // accel_xy_w (valfri): horisontell acceleration i världsramen, m/s²,
    // för accelerationskompensationen. nullptr eller NaN/inf: ingen.
    void update(const float accel[3], const float gyro[3], float dt_s,
                const float accel_xy_w[2] = nullptr);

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

// Horisontell acceleration ur hastigheten (världsram), för
// accelerationskompensationen. Differensen lågpassas (första ordningen,
// tau_s), eftersom hastigheten är brusig på hårdvara (GPS, optiskt flöde)
// och ett hopp annars ger en spik. Priset är en fördröjning på ca tau_s
// mot accelerometern, som mäter direkt.
struct HorizontalAccelConfig {
    float tau_s = 0.05f;
    float max_dt_s = 0.1f;  // längre glapp: börja om
};

class HorizontalAccel {
public:
    explicit HorizontalAccel(const HorizontalAccelConfig &cfg) : cfg_(cfg) {}

    // En hastighet (m/s, världsram) dt_s efter den förra. NaN/inf eller
    // ogiltigt dt börjar om: ogiltig tills två nya hastigheter har kommit.
    void update(const float vel_xy[2], float dt_s);

    bool valid() const { return valid_; }
    const float *accel() const { return a_; }

private:
    HorizontalAccelConfig cfg_;
    bool have_prev_ = false;
    bool valid_ = false;
    float prev_[2] = {};
    float a_[2] = {};
};

}  // namespace estimator

#endif /* DRONE_FC_ESTIMATOR_HPP_ */
