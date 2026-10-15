/*
 * Länken från planeraren (companion computer) till FC:n: råa
 * offboard-paket i en k_msgq. Transporten fyller kön (i sim UDP,
 * drivers/offboard_udp.c; på hårdvara t.ex. UART), och control-tråden
 * tömmer den och låter src/offboard.hpp avgöra om paketen ska lydas.
 * Applikationen vet alltså inget om transporten.
 *
 * Wire-format (little-endian, 24 byte), se även ../../sim/bridge.py:
 *   uint64 timestamp_us      avsändarens tid (bara för loggning)
 *   float  velocity_xy[2]    m/s, världsram
 *   float  altitude_m        m över markhöjden vid arm
 *   float  yaw_rad           världsram, från x-axeln
 */
#ifndef DRONE_OFFBOARD_LINK_H_
#define DRONE_OFFBOARD_LINK_H_

#include <stdint.h>

#include <zephyr/kernel.h>

#ifdef __cplusplus
extern "C" {
#endif

struct offboard_packet {
	uint64_t timestamp_us;
	float velocity_xy[2];
	float altitude_m;
	float yaw_rad;
};

#define OFFBOARD_PACKET_SIZE 24

/* Senaste paketet. Transporten ersätter ett paket som inte hunnit hämtas. */
extern struct k_msgq offboard_msgq;

#ifdef __cplusplus
}
#endif

#endif /* DRONE_OFFBOARD_LINK_H_ */
