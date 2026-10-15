#ifndef DRONE_FC_OFFBOARD_HPP_
#define DRONE_FC_OFFBOARD_HPP_

// Offboard-börvärden: kontroll, begränsning och timeout för det som
// planeraren (companion computer) skickar. Ren C++ utan Zephyr-beroenden.
//
// Transporten (i sim UDP, drivers/offboard_udp.c; på hårdvara t.ex. UART)
// lämnar bara över råa paket. Allt som avgör om FC:n ska lyda dem görs här:
//
// - Paket med NaN/inf kastas och räknas (rejected()). Det förra
//   börvärdet gäller då tills det blir för gammalt.
// - Farten begränsas till max_speed_m_s, med riktningen kvar.
// - Höjden (över markhöjden vid arm) begränsas till
//   [min_altitude_m, max_altitude_m].
// - Yaw wrappas till [-π, π].
// - Ett börvärde är giltigt i timeout_us efter att det togs emot, räknat i
//   FC:ns egen tid (state-tidsstämpeln). Planerarens klocka används aldrig,
//   så det fungerar även när klockorna inte är synkade (på hårdvara).

#include <stdint.h>

#include "commander.hpp"

namespace offboard {

struct Config {
    float max_speed_m_s = 2.0f;
    float min_altitude_m = 0.3f;
    float max_altitude_m = 5.0f;
    int64_t timeout_us = 500000;  // 50 steg à 100 Hz
};

// Ett paket som det kom från planeraren.
struct Packet {
    float velocity_xy_m_s[2];  // världsram
    float altitude_m;          // över markhöjden vid arm
    float yaw_rad;             // världsram, från x-axeln
};

class Receiver {
public:
    explicit Receiver(const Config &cfg) : cfg_(cfg) {}

    // Ett nytt paket, mottaget vid now_us (FC-tid). False om det kastas.
    bool receive(const Packet &p, int64_t now_us);

    // Börvärdet vid now_us. valid = false om inget har kommit eller om det
    // senaste är äldre än timeout_us.
    commander::OffboardSetpoint setpoint(int64_t now_us) const;

    uint32_t received() const { return received_; }
    uint32_t rejected() const { return rejected_; }

private:
    Config cfg_;
    commander::OffboardSetpoint latest_{};  // valid = false före första paketet
    int64_t received_us_ = 0;
    uint32_t received_ = 0;
    uint32_t rejected_ = 0;
};

}  // namespace offboard

#endif /* DRONE_FC_OFFBOARD_HPP_ */
