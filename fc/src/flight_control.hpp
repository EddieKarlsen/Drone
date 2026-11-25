#ifndef DRONE_FC_FLIGHT_CONTROL_HPP_
#define DRONE_FC_FLIGHT_CONTROL_HPP_

// Kaskadregulator: höjd + attityd -> kraft/moment till mixern. Ren C++ utan
// Zephyr-beroenden.
//
//   höjd:     alt_sp -P-> vz_sp -PI-> acc -> thrust = m·(g + acc) / cos(tilt)
//   hastighet: v_xy_sp -PI-> acc_xy (värld) -> roll/pitch_sp (begränsad)
//   attityd:   (roll, pitch, yaw)_sp -P-> rate_sp (begränsad)
//   rate:      rate_sp -PID-> moment (Nm)
//
// Den yttre loopen ger börvärde till den inre, så den inre (rate) måste
// vara snabbast. Hastighetsbörvärdet är 0 (stå still), utom i OFFBOARD där
// planeraren sätter det, och yaw-börvärdet. Hastighetsloopen håller
// drönaren stilla i x/y men inte
// på en position: den kan glida lite under transienter (positionshållning
// hör till fas 3). I-delen tar upp ett konstant lutningsfel (fel i
// attitydskattningen, vind), som annars ger en konstant glidhastighet.
//
// Rate-felet räknas mot gyrot (kroppsram) och attitydfelet i Euler-vinklar.
// Det är en småvinkelapproximation, som räcker nära hover.

#include "mixer.hpp"
#include "pid.hpp"
#include "state.hpp"

namespace control {

struct Config {
    pid::Config rate[3];           // rad/s -> Nm, per axel (roll, pitch, yaw)
    float attitude_kp[3];          // rad -> rad/s
    float max_rate_rad_s[3];       // gräns för rate-börvärdet
    pid::Config velocity;          // m/s -> m/s², horisontellt (x och y)
    float max_tilt_rad;            // gräns för roll/pitch-börvärdet
    float altitude_kp;             // m -> m/s
    float max_climb_m_s;           // gräns för vz-börvärdet uppåt
    float max_descent_m_s;         // och nedåt (positivt tal)
    pid::Config climb;             // vz-fel (m/s) -> acceleration (m/s²)
    float mass_kg;
    float min_tilt_cos;            // tak för lutningskompensationen
    float max_thrust_n;            // total
};

// Gains för ARL-Robot-1 (airframe.hpp), valda mot en modell med Isaacs
// motorfördröjning och verifierade i closed-loop-testet (tests/control).
Config default_config();

// Börvärden för ett reglersteg.
struct Setpoint {
    float altitude_m;
    float velocity_xy_m_s[2];  // världsram
    bool has_yaw;              // false: håll den låsta kursen
    float yaw_rad;             // ny kurs, som sedan gäller tills nästa
};

// Vinkel till [-π, π].
float wrap_pi(float a);

class FlightController {
public:
    explicit FlightController(const Config &cfg);

    // Nollställer alla regulatorer och låser yaw-börvärdet. Anropas när
    // regleringen slås på (takeoff), så att inget I-värde följer med.
    void reset(float yaw_setpoint_rad);

    // Ett reglersteg. dt_s från sim-tid; dt <= 0 ger förra utsignalen.
    mixer::Wrench update(const StateEstimate &s, const Setpoint &sp, float dt_s);
    // Stå still på höjden med låst kurs (hastighet 0).
    mixer::Wrench update(const StateEstimate &s, float altitude_setpoint_m, float dt_s);

    // Senaste börvärden (för loggning).
    float climb_setpoint_m_s() const { return climb_sp_; }
    float thrust_n() const { return thrust_n_; }
    // The heading the controller holds, in [-π, π]: locked at reset(), then
    // the latest planner setpoint, held after the planner stops.
    float yaw_setpoint_rad() const { return wrap_pi(yaw_sp_); }

private:
    Config cfg_;
    pid::Pid rate_[3];
    pid::Pid climb_;
    pid::Pid velocity_[2];
    float yaw_sp_ = 0.0f;
    float climb_sp_ = 0.0f;
    float thrust_n_ = 0.0f;
};

}  // namespace control

#endif /* DRONE_FC_FLIGHT_CONTROL_HPP_ */
