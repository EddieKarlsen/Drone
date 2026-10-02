#ifndef DRONE_FC_PID_HPP_
#define DRONE_FC_PID_HPP_

// PID-regulator för kaskaden (rate -> attityd -> höjd). Ren C++ utan
// Zephyr-beroenden och utan heap, som mixern.
//
//   u = kp·e + I + D + feedforward,  e = setpoint - measurement
//
// - I lagras i utsignalens enhet (∑ ki·e·dt), så att ändrad ki inte ger ett
//   hopp i utsignalen.
// - Anti-windup: I uppdateras inte när utsignalen redan är mättad och felet
//   skulle driva den längre ut. I begränsas dessutom till [out_min, out_max].
// - D räknas på mätvärdet (-kd·dy/dt), inte på felet, så att ett steg i
//   börvärdet inte ger en derivata-spik. Första samplet efter reset har
//   ingen D. D kan lågpassfiltreras (första ordningen).
// - Säkerhet: icke-ändliga indata eller dt <= 0 ändrar inget tillstånd och
//   ger förra utsignalen. dt > max_dt_s (t.ex. efter ett avbrott i sim:en)
//   nollställer regulatorn innan samplet används.

namespace pid {

struct Config {
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float out_min = -1.0f;
    float out_max = 1.0f;
    float d_cutoff_hz = 0.0f;  // lågpass på D, 0 = ofiltrerad
    float max_dt_s = 0.1f;     // längre dt räknas som avbrott -> reset
};

class Pid {
public:
    explicit Pid(const Config &cfg) : cfg_(cfg) {}

    // Ett reglersteg. dt_s är tiden sedan förra anropet (sim-tid).
    float update(float setpoint, float measurement, float dt_s, float feedforward = 0.0f);

    // Nollställer I, D-filtret och förra mätvärdet (t.ex. vid arm/disarm).
    void reset();

    float integral() const { return integral_; }
    // Senaste utsignalen klipptes mot [out_min, out_max].
    bool saturated() const { return saturated_; }
    float output() const { return output_; }

private:
    Config cfg_;
    float integral_ = 0.0f;
    float d_filtered_ = 0.0f;
    float prev_measurement_ = 0.0f;
    bool have_prev_ = false;
    float output_ = 0.0f;
    bool saturated_ = false;
};

}  // namespace pid

#endif /* DRONE_FC_PID_HPP_ */
