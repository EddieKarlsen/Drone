/*
 * drone,sim-imu — "fake driver" som tar emot sim-state från Isaac Lab
 * över UDP och exponerar den via Zephyrs sensor-API.
 *
 * Wire-format (sim -> FC, little-endian, 72 byte), se även
 * ../../sim/bridge.py:
 *   uint64 timestamp_us      sim-tid
 *   float  quat[4]           attityd x, y, z, w (kropp -> värld)
 *   float  gyro[3]           vinkelhastighet i kroppsramen, rad/s
 *   float  accel[3]          specifik kraft i kroppsramen, m/s^2
 *   float  pos[3]            position i världsramen, m
 *   float  vel[3]            hastighet i världsramen, m/s
 *
 * Varje giltigt paket triggar SENSOR_TRIG_DATA_READY från drivrutinens
 * egen tråd, som ett DRDY-avbrott på en riktig IMU. Paket med NaN/inf
 * eller orimligt stora värden kastas (som ett CRC-fel på en riktig buss),
 * så att trasig data aldrig når regleringen.
 */

#define DT_DRV_COMPAT drone_sim_imu

#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

#include <drone/sim_imu.h>

LOG_MODULE_REGISTER(sim_imu, CONFIG_SENSOR_LOG_LEVEL);

struct sim_imu_packet {
	uint64_t timestamp_us;
	float quat[4];
	float gyro[3];
	float accel[3];
	float pos[3];
	float vel[3];
};

/* Naturligt utan padding (8 + 16 * 4 byte), så ingen __packed behövs. */
BUILD_ASSERT(sizeof(struct sim_imu_packet) == 72, "sim-protokollet är 72 byte");

/* Gräns för alla flyttal i paketet. Långt över vad en drönare ser, och
 * långt inom vad sensor_value (int32 heltalsdel) kan representera.
 */
#define SIM_IMU_MAX_ABS 1.0e6f

struct sim_imu_config {
	uint16_t port;
};

struct sim_imu_data {
	struct k_mutex lock;
	struct sim_imu_packet latest; /* skrivs av mottagartråden */
	struct sim_imu_packet sample; /* snapshot från senaste sample_fetch */
	bool have_packet;
	uint32_t invalid_packets; /* bara mottagartråden */

	sensor_trigger_handler_t drdy_handler;
	const struct sensor_trigger *drdy_trigger;

	struct k_thread thread;
	K_KERNEL_STACK_MEMBER(stack, CONFIG_DRONE_SIM_IMU_THREAD_STACK_SIZE);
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

static bool packet_is_valid(const struct sim_imu_packet *pkt)
{
	const float *f = pkt->quat;
	const size_t n = (sizeof(*pkt) - offsetof(struct sim_imu_packet, quat)) / sizeof(float);

	for (size_t i = 0; i < n; i++) {
		if (!isfinite(f[i]) || fabsf(f[i]) > SIM_IMU_MAX_ABS) {
			return false;
		}
	}
	return true;
}

static void sim_imu_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	const struct sim_imu_config *cfg = dev->config;
	struct sim_imu_data *data = dev->data;
	int sock;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while ((sock = open_socket(cfg->port)) < 0) {
		LOG_ERR("kunde inte binda UDP-port %u (%d), försöker igen", cfg->port, sock);
		k_sleep(K_SECONDS(1));
	}
	LOG_INF("väntar på sim-state på 127.0.0.1:%u", cfg->port);

	while (true) {
		struct sim_imu_packet pkt;
		ssize_t len = zsock_recv(sock, &pkt, sizeof(pkt), 0);

		if (len != sizeof(pkt)) {
			if (len < 0) {
				LOG_WRN("recv misslyckades (%d)", -errno);
				k_sleep(K_MSEC(10));
			} else {
				LOG_WRN("fel paketstorlek %d, förväntade %u", (int)len,
					sizeof(pkt));
			}
			continue;
		}
		if (!packet_is_valid(&pkt)) {
			/* Logga första och sedan var hundrade, inte 100 gånger per sekund. */
			if (data->invalid_packets++ % 100 == 0) {
				LOG_WRN("ogiltigt sim-paket kastat (NaN/inf/för stort), %u totalt",
					data->invalid_packets);
			}
			continue;
		}

		k_mutex_lock(&data->lock, K_FOREVER);
		data->latest = pkt;
		data->have_packet = true;
		sensor_trigger_handler_t handler = data->drdy_handler;
		const struct sensor_trigger *trig = data->drdy_trigger;
		k_mutex_unlock(&data->lock);

		if (handler != NULL) {
			handler(dev, trig);
		}
	}
}

static int sim_imu_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct sim_imu_data *data = dev->data;
	int ret = 0;

	ARG_UNUSED(chan);

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->have_packet) {
		data->sample = data->latest;
	} else {
		ret = -ENODATA;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

/* Värdena är redan kontrollerade i packet_is_valid(), så omvandlingen kan
 * inte misslyckas. Kontrollera ändå: ett -ERANGE lämnar val oinitierat.
 */
static int put_floats(struct sensor_value *val, const float *src, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		int ret = sensor_value_from_float(&val[i], src[i]);

		if (ret < 0) {
			return ret;
		}
	}
	return 0;
}

static int sim_imu_channel_get(const struct device *dev, enum sensor_channel chan,
			       struct sensor_value *val)
{
	const struct sim_imu_packet *s = &((struct sim_imu_data *)dev->data)->sample;

	switch ((int)chan) {
	case SENSOR_CHAN_ACCEL_XYZ:
		return put_floats(val, s->accel, 3);
	case SENSOR_CHAN_ACCEL_X:
	case SENSOR_CHAN_ACCEL_Y:
	case SENSOR_CHAN_ACCEL_Z:
		return put_floats(val, &s->accel[chan - SENSOR_CHAN_ACCEL_X], 1);
	case SENSOR_CHAN_GYRO_XYZ:
		return put_floats(val, s->gyro, 3);
	case SENSOR_CHAN_GYRO_X:
	case SENSOR_CHAN_GYRO_Y:
	case SENSOR_CHAN_GYRO_Z:
		return put_floats(val, &s->gyro[chan - SENSOR_CHAN_GYRO_X], 1);
	case SENSOR_CHAN_GAME_ROTATION_VECTOR:
		return put_floats(val, s->quat, 4);
	case SENSOR_CHAN_ALTITUDE:
		return put_floats(val, &s->pos[2], 1);
	case SENSOR_CHAN_SIM_POS_XYZ:
		return put_floats(val, s->pos, 3);
	case SENSOR_CHAN_SIM_VEL_XYZ:
		return put_floats(val, s->vel, 3);
	case SENSOR_CHAN_SIM_TIME:
		val->val1 = (int32_t)(s->timestamp_us / 1000000U);
		val->val2 = (int32_t)(s->timestamp_us % 1000000U);
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

static int sim_imu_trigger_set(const struct device *dev, const struct sensor_trigger *trig,
			       sensor_trigger_handler_t handler)
{
	struct sim_imu_data *data = dev->data;

	if (trig->type != SENSOR_TRIG_DATA_READY) {
		return -ENOTSUP;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->drdy_handler = handler;
	data->drdy_trigger = trig;
	k_mutex_unlock(&data->lock);

	return 0;
}

static DEVICE_API(sensor, sim_imu_api) = {
	.sample_fetch = sim_imu_sample_fetch,
	.channel_get = sim_imu_channel_get,
	.trigger_set = sim_imu_trigger_set,
};

static int sim_imu_init(const struct device *dev)
{
	struct sim_imu_data *data = dev->data;

	k_mutex_init(&data->lock);

	/* Socketen öppnas i tråden: nätverksstacken är inte nödvändigtvis
	 * uppe än när drivrutinen initieras.
	 */
	/* Trådargumentet är void *. Via uintptr_t blir const-borttagningen
	 * explicit (tråden läser bara dev).
	 */
	k_thread_create(&data->thread, data->stack, K_KERNEL_STACK_SIZEOF(data->stack),
			sim_imu_thread, (void *)(uintptr_t)dev, NULL, NULL,
			K_PRIO_PREEMPT(CONFIG_DRONE_SIM_IMU_THREAD_PRIORITY), 0, K_NO_WAIT);
	k_thread_name_set(&data->thread, dev->name);

	return 0;
}

#define SIM_IMU_DEFINE(inst)                                                                       \
	static struct sim_imu_data sim_imu_data_##inst;                                            \
	static const struct sim_imu_config sim_imu_config_##inst = {                               \
		.port = DT_INST_PROP(inst, port),                                                  \
	};                                                                                         \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, sim_imu_init, NULL, &sim_imu_data_##inst,               \
				     &sim_imu_config_##inst, POST_KERNEL,                          \
				     CONFIG_SENSOR_INIT_PRIORITY, &sim_imu_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_IMU_DEFINE)
