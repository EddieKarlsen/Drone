/*
 * Telemetrin över UDP till sim:en (../../sim/flight_record.py), se
 * include/drone/telemetry_link.h. Bara transport. Ingen lyssnare är ok
 * (UDP, best-effort), så sim:en behöver inte spela in för att FC:n ska
 * flyga.
 *
 * Paketet skickas från control-tråden före motorpaketet i samma steg, så
 * sim:en har det när lockstep-väntan är över.
 */

#include <errno.h>
#include <stddef.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include <drone/telemetry_link.h>

LOG_MODULE_REGISTER(telemetry_udp, LOG_LEVEL_INF);

BUILD_ASSERT(sizeof(struct telemetry_packet) == TELEMETRY_PACKET_SIZE, "wire-formatet är 56 byte");
BUILD_ASSERT(offsetof(struct telemetry_packet, filter_rpy) == 12, "floatarna börjar efter läget");

static int sock = -1;

void telemetry_send(const struct telemetry_packet *pkt)
{
	/* Öppnas lat: nätverksstacken är inte nödvändigtvis uppe vid init. */
	if (sock < 0) {
		sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		if (sock < 0) {
			LOG_WRN_ONCE("kunde inte öppna telemetri-socketen (%d)", -errno);
			return;
		}
	}

	struct sockaddr_in addr = {
		.sin_family = AF_INET,
		.sin_port = htons(CONFIG_DRONE_TELEMETRY_UDP_PORT),
	};
	zsock_inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

	if (zsock_sendto(sock, pkt, sizeof(*pkt), 0, (struct sockaddr *)&addr, sizeof(addr)) !=
	    (ssize_t)sizeof(*pkt)) {
		LOG_WRN_ONCE("kunde inte skicka telemetri (%d)", -errno);
	}
}
