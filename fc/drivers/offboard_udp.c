/*
 * Offboard-länken över UDP: tar emot börvärden från planeraren
 * (../../sim/, companion-processen) och lägger dem i offboard_msgq, se
 * include/drone/offboard_link.h. Bara transport: storleken kontrolleras
 * här, innehållet i src/offboard.cpp. På hårdvara byts filen mot en
 * transport över UART (t.ex. MAVLink) som fyller samma kö.
 *
 * Länken ingår inte i lockstep. Planeraren skickar när den vill, och FC:n
 * använder det senaste paketet.
 */

#include <errno.h>
#include <stddef.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include <drone/offboard_link.h>

LOG_MODULE_REGISTER(offboard_udp, LOG_LEVEL_INF);

BUILD_ASSERT(sizeof(struct offboard_packet) == OFFBOARD_PACKET_SIZE, "wire-formatet är 24 byte");
BUILD_ASSERT(offsetof(struct offboard_packet, velocity_xy) == 8, "hastigheten ligger efter tiden");

K_MSGQ_DEFINE(offboard_msgq, sizeof(struct offboard_packet), 1, 8);

static int open_socket(uint16_t port)
{
	int sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

	if (sock < 0) {
		return -errno;
	}

	struct sockaddr_in addr = {
		.sin_family = AF_INET,
		.sin_port = htons(port),
	};
	zsock_inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

	if (zsock_bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		int err = -errno;

		zsock_close(sock);
		return err;
	}

	return sock;
}

static void offboard_udp_thread(void *p1, void *p2, void *p3)
{
	const uint16_t port = CONFIG_DRONE_OFFBOARD_UDP_PORT;
	int sock;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while ((sock = open_socket(port)) < 0) {
		LOG_ERR("kunde inte binda UDP-port %u (%d), försöker igen", port, sock);
		k_sleep(K_SECONDS(1));
	}
	LOG_INF("väntar på offboard-börvärden på 127.0.0.1:%u", port);

	while (true) {
		uint8_t buf[OFFBOARD_PACKET_SIZE + 1];
		ssize_t len = zsock_recv(sock, buf, sizeof(buf), 0);

		if (len != OFFBOARD_PACKET_SIZE) {
			if (len < 0) {
				LOG_WRN("recv misslyckades (%d)", -errno);
				k_sleep(K_MSEC(10));
			} else {
				LOG_WRN("fel paketstorlek %d, förväntade %d", (int)len,
					OFFBOARD_PACKET_SIZE);
			}
			continue;
		}

		struct offboard_packet pkt;

		memcpy(&pkt, buf, sizeof(pkt));
		/* Bara det senaste paketet räknas: ersätt ett som inte hämtats. */
		while (k_msgq_put(&offboard_msgq, &pkt, K_NO_WAIT) != 0) {
			k_msgq_purge(&offboard_msgq);
		}
	}
}

K_THREAD_DEFINE(offboard_udp_tid, CONFIG_DRONE_OFFBOARD_UDP_THREAD_STACK_SIZE, offboard_udp_thread,
		NULL, NULL, NULL, CONFIG_DRONE_OFFBOARD_UDP_THREAD_PRIORITY, 0, 0);
