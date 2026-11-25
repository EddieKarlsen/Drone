/*
 * drone,sim-pwm — "fake driver" som skickar motor-duty till Isaac Lab
 * över UDP, bakom Zephyrs vanliga PWM-API.
 *
 * Wire-format (FC -> sim, little-endian): `channels` x float32 duty 0..1,
 * räknat som pulse/period. Paketet skickas när den sista kanalen skrivs,
 * så mixern ska skriva kanal 0..N-1 i ordning varje kontrollcykel.
 */

#define DT_DRV_COMPAT drone_sim_pwm

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/socket.h>

LOG_MODULE_REGISTER(sim_pwm, CONFIG_PWM_LOG_LEVEL);

#define SIM_PWM_MAX_CHANNELS 8

struct sim_pwm_config {
	uint64_t frequency_hz;
	uint16_t remote_port;
	uint8_t channels;
};

struct sim_pwm_data {
	struct k_mutex lock;
	int sock;
	float duty[SIM_PWM_MAX_CHANNELS];
};

static int sim_pwm_send(const struct device *dev)
{
	const struct sim_pwm_config *cfg = dev->config;
	struct sim_pwm_data *data = dev->data;

	/* Öppnas lat: nätverksstacken är inte nödvändigtvis uppe vid init. */
	if (data->sock < 0) {
		data->sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		if (data->sock < 0) {
			return -errno;
		}
	}

	struct sockaddr_in addr = {
		.sin_family = AF_INET,
		.sin_port = htons(cfg->remote_port),
	};
	zsock_inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

	size_t len = cfg->channels * sizeof(float);

	if (zsock_sendto(data->sock, data->duty, len, 0, (struct sockaddr *)&addr, sizeof(addr)) !=
	    (ssize_t)len) {
		return -errno;
	}

	return 0;
}

static int sim_pwm_set_cycles(const struct device *dev, uint32_t channel, uint32_t period_cycles,
			      uint32_t pulse_cycles, pwm_flags_t flags)
{
	const struct sim_pwm_config *cfg = dev->config;
	struct sim_pwm_data *data = dev->data;
	int ret = 0;

	ARG_UNUSED(flags);

	if (channel >= cfg->channels) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->duty[channel] = period_cycles ? (float)pulse_cycles / (float)period_cycles : 0.0f;
	if (channel == cfg->channels - 1U) {
		ret = sim_pwm_send(dev);
	}
	k_mutex_unlock(&data->lock);

	/* Ingen sim som lyssnar är ok (UDP, best-effort) — logga bara. */
	if (ret < 0) {
		LOG_WRN_ONCE("kunde inte skicka motor-duty (%d)", ret);
	}

	return 0;
}

static int sim_pwm_get_cycles_per_sec(const struct device *dev, uint32_t channel, uint64_t *cycles)
{
	const struct sim_pwm_config *cfg = dev->config;

	ARG_UNUSED(channel);
	*cycles = cfg->frequency_hz;

	return 0;
}

static DEVICE_API(pwm, sim_pwm_api) = {
	.set_cycles = sim_pwm_set_cycles,
	.get_cycles_per_sec = sim_pwm_get_cycles_per_sec,
};

static int sim_pwm_init(const struct device *dev)
{
	struct sim_pwm_data *data = dev->data;

	k_mutex_init(&data->lock);
	data->sock = -1;

	return 0;
}

#define SIM_PWM_DEFINE(inst)                                                                       \
	BUILD_ASSERT(DT_INST_PROP(inst, channels) <= SIM_PWM_MAX_CHANNELS, "för många kanaler");   \
	static struct sim_pwm_data sim_pwm_data_##inst;                                            \
	static const struct sim_pwm_config sim_pwm_config_##inst = {                               \
		.frequency_hz = DT_INST_PROP(inst, frequency),                                     \
		.remote_port = DT_INST_PROP(inst, remote_port),                                    \
		.channels = DT_INST_PROP(inst, channels),                                          \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, sim_pwm_init, NULL, &sim_pwm_data_##inst,                      \
			      &sim_pwm_config_##inst, POST_KERNEL, CONFIG_PWM_INIT_PRIORITY,       \
			      &sim_pwm_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_PWM_DEFINE)
