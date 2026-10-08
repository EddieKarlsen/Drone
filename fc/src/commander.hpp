#ifndef DRONE_FC_COMMANDER_HPP_
#define DRONE_FC_COMMANDER_HPP_

// Commander: flyglägen (state machine) och failsafe. Ren C++ utan
// Zephyr-beroenden, som mixern och PID:en.
//
//            Arm              Takeoff          nått höjd
// DISARMED ------> IDLE ---------------> TAKEOFF ---------> HOVER
//    ^              |                       |                 |
//    |   Disarm     |          Land         v       Land      |
//    +--------------+ <------ landad ----- LAND <-------------+
//    |
//    +-- sensorer friska i 1 s --- FAILSAFE <-- fel i valfritt armerat läge
//
// Failsafe (motorerna av, låst tills sensorerna varit friska i
// healthy_time_us, sedan DISARMED; ny Arm krävs):
// - sensor_timeout(): inget sample på för länge (väggklocka). Sim:en eller
//   IMU:n har dött.
// - glapp i sim-tid mellan giltiga sampel > sensor_gap_us (paket kastas
//   eller tappas).
// - icke-ändliga värden i samplet (estimatorn har spårat ur).
// - lutning > max_tilt_rad längre än max_tilt_time_us (krasch, upp och ner).
// Utan IMU går det inte att hålla attityden, så motorerna stängs av i
// stället för att försöka landa.
//
// Disarm accepteras i alla lägen (nödstopp).
//
// Landningsdetektering: i LAND rampas höjdbörvärdet nedåt förbi marken, så
// regulatorn begär hela tiden att sjunka. Landad = "begär nedåt men rör sig
// inte": thrust under landed_max_thrust_n och |vz| under landed_speed_m_s,
// sammanlagt landed_time_us (timern räknar upp när villkoret håller och ner
// när det inte gör, så att enstaka brustoppar inte nollställer den).
// Höjden används inte: med barometern är den skattade höjden över marken
// osäker på ±0,3 m. I luften kan villkoret inte hålla i 1 s, eftersom låg
// thrust ger en nedåtacceleration som snabbt tar vz över gränsen.

#include <stdint.h>

#include "airframe.hpp"

namespace commander {

enum class Mode : uint8_t { kDisarmed, kIdle, kTakeoff, kHover, kLand, kFailsafe };
enum class Command : uint8_t { kArm, kTakeoff, kLand, kDisarm };
enum class Fault : uint8_t { kNone, kSensorTimeout, kSensorGap, kSensorInvalid, kTilt };

const char *mode_name(Mode m);
const char *fault_name(Fault f);

struct Config {
    float takeoff_altitude_m = 1.0f;  // över markhöjden vid arm
    float climb_rate_m_s = 0.5f;      // hur fort börvärdet rampas upp
    float descent_rate_m_s = 0.3f;    // och ner vid landning
    float takeoff_tolerance_m = 0.1f;
    float arm_max_tilt_rad = 0.1745f;  // 10°
    float max_tilt_rad = 1.0472f;      // 60°
    int64_t max_tilt_time_us = 200000;
    int64_t sensor_gap_us = 50000;      // 5 steg à 100 Hz
    int64_t healthy_time_us = 1000000;  // friska sensorer innan arm/återställning
    // Börvärdets golv i LAND, under markhöjden vid arm. Större än felet i
    // höjdskattningen, så att regulatorn alltid trycker ner drönaren.
    float land_below_ground_m = 1.0f;
    float landed_max_thrust_n = 0.6f * airframe::kMassKg * 9.81f;  // 60 % av hover
    float landed_speed_m_s = 0.25f;  // ca 3σ av vz-bruset med barometer; även arm
    int64_t landed_time_us = 1000000;
};

struct Sample {
    int64_t timestamp_us;  // sim-tid
    float roll_rad;
    float pitch_rad;
    float altitude_m;
    float climb_rate_m_s;
    float thrust_n;  // regulatorns senaste totala thrust (0 om inaktiv)
};

struct Output {
    Mode mode;
    bool motors_armed;    // false: motorerna av, mixern förbigås
    bool control_active;  // regulatorerna ska köras
    float altitude_setpoint_m;
};

class Commander {
public:
    explicit Commander(const Config &cfg) : cfg_(cfg) {}

    // Ett nytt sample: failsafe-kontroller och lägesövergångar.
    Output update(const Sample &s);

    // Inget sample på för länge (väggklocka). Sensorerna räknas som borta.
    Output sensor_timeout();

    // Begäran från uppdrag eller fjärrkontroll. False om den nekas.
    bool request(Command c);

    Output output() const;
    Mode mode() const { return mode_; }
    // Orsaken till senaste failsafe (kNone om ingen har inträffat).
    Fault fault() const { return fault_; }
    bool sensors_healthy() const;

private:
    void enter(Mode m);
    void trigger_fault(Fault f);
    bool armed() const;

    Config cfg_;
    Mode mode_ = Mode::kDisarmed;
    Fault fault_ = Fault::kNone;

    bool have_sample_ = false;
    Sample last_{};
    bool healthy_since_valid_ = false;
    int64_t healthy_since_us_ = 0;

    float ground_altitude_m_ = 0.0f;
    float setpoint_m_ = 0.0f;
    bool tilted_ = false;
    int64_t tilted_since_us_ = 0;
    int64_t landed_us_ = 0;  // landningstimern, se ovan
};

// Fas 1-uppdraget: arm -> takeoff -> hover -> land, en gång, styrt av
// sim-tid. Avbryts permanent av failsafe eller disarm utanför LAND.
class Mission {
public:
    struct Config {
        int64_t arm_at_us = 1000000;  // efter första samplet
        int64_t idle_time_us = 1000000;
        int64_t hover_time_us = 5000000;
    };

    explicit Mission(const Config &cfg) : cfg_(cfg) {}

    // Ett steg. Returnerar true och sätter cmd om något ska begäras.
    bool step(int64_t timestamp_us, Mode mode, Command &cmd);
    bool done() const { return stage_ == Stage::kDone; }

private:
    enum class Stage : uint8_t { kWaitArm, kIdle, kClimb, kHover, kLand, kDone };

    Config cfg_;
    Stage stage_ = Stage::kWaitArm;
    bool have_t0_ = false;
    int64_t t0_us_ = 0;
    int64_t stage_since_us_ = 0;
};

}  // namespace commander

#endif /* DRONE_FC_COMMANDER_HPP_ */
