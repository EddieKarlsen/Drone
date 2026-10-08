/*
 * drone,sim-baro — "fake driver" som tar emot barometerdata från Isaac Lab
 * över UDP och exponerar den via Zephyrs sensor-API, som en riktig
 * barometer (BMP388, DPS310 ...) med SENSOR_CHAN_PRESS.
 *
 * Wire-format (sim -> FC, little-endian, 12 byte), se även
 * ../../sim/bridge.py:
 *   uint64 timestamp_us      sim-tid
 *   float  pressure_pa       statiskt tryck, Pa
 *
 * Barometern går långsammare än IMU:n (25 Hz mot 100 Hz) och ingår inte i
 * lockstep. sample_fetch() ger -ENODATA när inget nytt sampel har kommit
 * sedan förra hämtningen, så att anroparen kan fråga varje IMU-steg.
 * Paket med NaN/inf eller orimligt tryck kastas, som i sim_imu.c.
 */

#define DT_DRV_COMPAT drone_sim_baro

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include <drone/sim_imu.h>

LOG_MODULE_REGISTER(sim_baro, CONFIG_SENSOR_LOG_LEVEL);

struct sim_baro_packet {
	uint64_t timestamp_us;
	float pressure_pa;
};

/* 8 + 4 byte, men structen paddas till 16. Wire-formatet är 12. */
#define SIM_BARO_PACKET_SIZE 12
BUILD_ASSERT(offsetof(struct sim_baro_packet, pressure_pa) == 8, "trycket ligger efter tiden");

/* Rimligt tryck: från ca 12 km höjd till långt under havsytan. */
#define SIM_BARO_MIN_PA 10000.0f
#define SIM_BARO_MAX_PA 200000.0f

struct sim_baro_config {
	uint16_t port;
};

struct sim_baro_data {
	struct k_mutex lock;
	struct sim_baro_packet latest; /* skrivs av mottagartråden */
	struct sim_baro_packet sample; /* snapshot från senaste sample_fetch */
	bool have_new;
	uint32_t invalid_packets; /* bara mottagartråden */

	struct k_thread thread;
	K_KERNEL_STACK_MEMBER(stack, CONFIG_DRONE_SIM_BARO_THREAD_STACK_SIZE);
};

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

static void sim_baro_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	const struct sim_baro_config *cfg = dev->config;
	struct sim_baro_data *data = dev->data;
	int sock;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while ((sock = open_socket(cfg->port)) < 0) {
		LOG_ERR("kunde inte binda UDP-port %u (%d), försöker igen", cfg->port, sock);
		k_sleep(K_SECONDS(1));
	}
	LOG_INF("väntar på barometer på 127.0.0.1:%u", cfg->port);

	while (true) {
		uint8_t buf[SIM_BARO_PACKET_SIZE + 1];
		ssize_t len = zsock_recv(sock, buf, sizeof(buf), 0);

		if (len != SIM_BARO_PACKET_SIZE) {
			if (len < 0) {
				LOG_WRN("recv misslyckades (%d)", -errno);
				k_sleep(K_MSEC(10));
			} else {
				LOG_WRN("fel paketstorlek %d, förväntade %d", (int)len,
					SIM_BARO_PACKET_SIZE);
			}
			continue;
		}

		struct sim_baro_packet pkt;

		memcpy(&pkt.timestamp_us, &buf[0], sizeof(pkt.timestamp_us));
		memcpy(&pkt.pressure_pa, &buf[8], sizeof(pkt.pressure_pa));

		if (!isfinite(pkt.pressure_pa) || pkt.pressure_pa < SIM_BARO_MIN_PA ||
		    pkt.pressure_pa > SIM_BARO_MAX_PA) {
			if (data->invalid_packets++ % 100 == 0) {
				LOG_WRN("ogiltigt barometerpaket kastat, %u totalt",
					data->invalid_packets);
			}
			continue;
		}

		k_mutex_lock(&data->lock, K_FOREVER);
		data->latest = pkt;
		data->have_new = true;
		k_mutex_unlock(&data->lock);
	}
}

static int sim_baro_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct sim_baro_data *data = dev->data;
	int ret = 0;

	ARG_UNUSED(chan);

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->have_new) {
		data->sample = data->latest;
		data->have_new = false;
	} else {
		ret = -ENODATA;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

static int sim_baro_channel_get(const struct device *dev, enum sensor_channel chan,
				struct sensor_value *val)
{
	const struct sim_baro_packet *s = &((struct sim_baro_data *)dev->data)->sample;

	switch ((int)chan) {
	case SENSOR_CHAN_PRESS:
		/* Zephyrs enhet är kPa. Trycket är kontrollerat, så det får plats. */
		return sensor_value_from_float(val, s->pressure_pa / 1000.0f);
	case SENSOR_CHAN_SIM_TIME:
		val->val1 = (int32_t)(s->timestamp_us / 1000000U);
		val->val2 = (int32_t)(s->timestamp_us % 1000000U);
		return 0;
	default:
		return -ENOTSUP;
	}
}

static DEVICE_API(sensor, sim_baro_api) = {
	.sample_fetch = sim_baro_sample_fetch,
	.channel_get = sim_baro_channel_get,
};

static int sim_baro_init(const struct device *dev)
{
	struct sim_baro_data *data = dev->data;

	k_mutex_init(&data->lock);

	/* Socketen öppnas i tråden, som i sim_imu.c. */
	k_thread_create(&data->thread, data->stack, K_KERNEL_STACK_SIZEOF(data->stack),
			sim_baro_thread, (void *)(uintptr_t)dev, NULL, NULL,
			K_PRIO_PREEMPT(CONFIG_DRONE_SIM_BARO_THREAD_PRIORITY), 0, K_NO_WAIT);
	k_thread_name_set(&data->thread, dev->name);

	return 0;
}

#define SIM_BARO_DEFINE(inst)                                                                      \
	static struct sim_baro_data sim_baro_data_##inst;                                          \
	static const struct sim_baro_config sim_baro_config_##inst = {                             \
		.port = DT_INST_PROP(inst, port),                                                  \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, sim_baro_init, NULL, &sim_baro_data_##inst,             \
				     &sim_baro_config_##inst, POST_KERNEL,                         \
				     CONFIG_SENSOR_INIT_PRIORITY, &sim_baro_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_BARO_DEFINE)
