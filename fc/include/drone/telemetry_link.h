/*
 * Telemetri från FC:n: ett paket per reglersteg med läge, börvärden och
 * filtrens skattningar. Sim:en spelar in dem tillsammans med sitt facit
 * (../../sim/flight_record.py), så att körningar kan jämföras mätbart
 * (A/B, se ../../sim/ab_run.py). I sim skickas de över UDP
 * (drivers/telemetry_udp.c); på hårdvara motsvarar det en loggström eller
 * MAVLink-telemetri.
 *
 * Filtrens värden skickas alltid, även när regleringen flyger på facit
 * (CONFIG_DRONE_*_GROUND_TRUTH), så att skattningsfelet syns i alla
 * varianter. flags talar om vad regleringen använde. NaN = inte initierat.
 *
 * Wire-format (little-endian, 56 byte), se även ../../sim/bridge.py:
 *   uint64 timestamp_us            samma sim-tid som state-paketet
 *   uint8  mode                    commander::Mode
 *   uint8  flags                   TELEMETRY_FLAG_*
 *   uint8  fault                   commander::Fault (orsaken till FAILSAFE)
 *   uint8  reserved
 *   float  filter_rpy[3]           attitydfiltret, rad
 *   float  filter_altitude_m       höjdfiltret
 *   float  filter_climb_rate_m_s
 *   float  altitude_setpoint_m
 *   float  velocity_setpoint_xy[2] m/s, världsram (OFFBOARD, annars 0)
 *   float  yaw_setpoint_rad        heading the controller holds, 0 when it is off
 *   float  thrust_n                regulatorns totala thrust, 0 när den är av
 *   float  climb_setpoint_m_s      höjdloopens vz-börvärde, 0 när den är av
 */
#ifndef DRONE_TELEMETRY_LINK_H_
#define DRONE_TELEMETRY_LINK_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct telemetry_packet {
	uint64_t timestamp_us;
	uint8_t mode;
	uint8_t flags;
	uint8_t fault;
	uint8_t reserved;
	float filter_rpy[3];
	float filter_altitude_m;
	float filter_climb_rate_m_s;
	float altitude_setpoint_m;
	float velocity_setpoint_xy[2];
	float yaw_setpoint_rad;
	float thrust_n;
	float climb_setpoint_m_s;
};

#define TELEMETRY_PACKET_SIZE 56

#define TELEMETRY_FLAG_ARMED       0x01 /* motorerna armerade */
#define TELEMETRY_FLAG_ATTITUDE_GT 0x02 /* regleringen flyger på facit för attityden */
#define TELEMETRY_FLAG_ALTITUDE_GT 0x04 /* och för höjd och vz */

/* Best-effort: tappade paket är ok. Anropas bara från control-tråden. */
void telemetry_send(const struct telemetry_packet *pkt);

#ifdef __cplusplus
}
#endif

#endif /* DRONE_TELEMETRY_LINK_H_ */
