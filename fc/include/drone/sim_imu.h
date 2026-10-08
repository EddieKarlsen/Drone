/*
 * Extra sensorkanaler för drone,sim-imu. Ground truth finns bara i
 * simulering — kod som läser dessa ska kunna ersättas av en riktig
 * estimator utan att resten av pipelinen ändras.
 */
#ifndef DRONE_SIM_IMU_H_
#define DRONE_SIM_IMU_H_

#include <zephyr/drivers/sensor.h>

enum sim_imu_channel {
	/** Ground-truth position i världsramen (x/y/z, m). */
	SENSOR_CHAN_SIM_POS_XYZ = SENSOR_CHAN_PRIV_START,
	/** Ground-truth hastighet i världsramen (x/y/z, m/s). */
	SENSOR_CHAN_SIM_VEL_XYZ,
	/** Sim-tid för samplet (val1 = s, val2 = µs). Även drone,sim-baro. */
	SENSOR_CHAN_SIM_TIME,
};

#endif /* DRONE_SIM_IMU_H_ */
