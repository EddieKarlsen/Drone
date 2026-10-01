#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drone/sim_imu.h>

LOG_MODULE_REGISTER(drone_fc, LOG_LEVEL_INF);

namespace {

constexpr int kNumMotors = 4;
constexpr uint32_t kSensorTimeoutMs = 1000;  // logga om sim:en tystnar
constexpr int64_t kLogPeriodUs = 1000000;    // statuslogg 1 Hz (sim-tid)

const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));

// Motor 0..3 i samma ordning som sim:ens thruster_names, se overlay.
#define MOTOR_PWM_SPEC(node_id, prop, idx) PWM_DT_SPEC_GET_BY_IDX(node_id, idx),
const struct pwm_dt_spec motors[] = {
    DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, MOTOR_PWM_SPEC)};
static_assert(ARRAY_SIZE(motors) == kNumMotors, "devicetree ska ha 4 motorer");

struct ImuSample {
    float accel[3];  // specifik kraft, kroppsram, m/s^2
    float gyro[3];   // kroppsram, rad/s
    int64_t timestamp_us;
};

// Ground truth från sim — finns bara i simulering. Estimatorn använder
// den tills komplementärfiltret finns (PROJECT_GOALS.md fas 1).
struct GroundTruth {
    float quat[4];  // x, y, z, w
    float pos_m[3];
    float vel_m_s[3];
};

struct SensorFrame {
    ImuSample imu;
    GroundTruth truth;
};

struct StateEstimate {
    float attitude_rad[3];  // roll, pitch, yaw
    float rate_rad_s[3];    // roll-, pitch-, yaw-rate (kroppsram)
    float altitude_m;
    float climb_rate_m_s;
    int64_t timestamp_us;
};

struct Setpoint {
    float attitude_rad[3];
    float thrust;  // 0..1
    int64_t timestamp_us;
};

struct MotorOutput {
    float duty[kNumMotors];  // 0..1 per motor
};

K_MSGQ_DEFINE(sensor_msgq, sizeof(SensorFrame), 4, alignof(SensorFrame));
K_MSGQ_DEFINE(state_msgq, sizeof(StateEstimate), 4, alignof(StateEstimate));
K_MSGQ_DEFINE(setpoint_msgq, sizeof(Setpoint), 4, alignof(Setpoint));

K_SEM_DEFINE(imu_drdy_sem, 0, 1);

void imu_drdy_handler(const struct device *, const struct sensor_trigger *)
{
    k_sem_give(&imu_drdy_sem);
}

void get_floats(enum sensor_channel chan, float *dst, size_t n)
{
    struct sensor_value val[4];
    sensor_channel_get(imu, chan, val);
    for (size_t i = 0; i < n; i++) {
        dst[i] = sensor_value_to_float(&val[i]);
    }
}

// Väntar på DRDY från IMU:n (i sim: ett nytt state-paket från Isaac Lab,
// vilket gör att hela pipelinen går i takt med fysiksteget).
void sensor_thread_fn(void *, void *, void *)
{
    if (!device_is_ready(imu)) {
        LOG_ERR("IMU %s inte redo", imu->name);
        return;
    }
    static const struct sensor_trigger drdy = {
        .type = SENSOR_TRIG_DATA_READY,
        .chan = SENSOR_CHAN_ALL,
    };
    sensor_trigger_set(imu, &drdy, imu_drdy_handler);

    while (true) {
        if (k_sem_take(&imu_drdy_sem, K_MSEC(kSensorTimeoutMs)) != 0) {
            LOG_INF("väntar på sim ...");
            continue;
        }
        if (sensor_sample_fetch(imu) != 0) {
            continue;
        }

        SensorFrame frame{};
        get_floats(SENSOR_CHAN_ACCEL_XYZ, frame.imu.accel, 3);
        get_floats(SENSOR_CHAN_GYRO_XYZ, frame.imu.gyro, 3);
        get_floats(SENSOR_CHAN_GAME_ROTATION_VECTOR, frame.truth.quat, 4);
        get_floats(static_cast<sensor_channel>(SENSOR_CHAN_SIM_POS_XYZ), frame.truth.pos_m, 3);
        get_floats(static_cast<sensor_channel>(SENSOR_CHAN_SIM_VEL_XYZ), frame.truth.vel_m_s, 3);

        struct sensor_value t;
        sensor_channel_get(imu, static_cast<sensor_channel>(SENSOR_CHAN_SIM_TIME), &t);
        frame.imu.timestamp_us = int64_t(t.val1) * 1000000 + t.val2;

        k_msgq_put(&sensor_msgq, &frame, K_NO_WAIT);
    }
}

// Kvaternion (x, y, z, w) -> roll/pitch/yaw (ZYX-Euler).
void quat_to_euler(const float q[4], float rpy[3])
{
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    rpy[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    const float sinp = 2.0f * (w * y - z * x);
    rpy[1] = fabsf(sinp) >= 1.0f ? copysignf(float(M_PI) / 2.0f, sinp) : asinf(sinp);
    rpy[2] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

// TODO(fas 1): komplementärfilter på imu.accel/imu.gyro. Använder just nu
// ground truth för attityd/höjd för att isolera kontrollproblemet.
void estimator_thread_fn(void *, void *, void *)
{
    SensorFrame frame;
    while (true) {
        if (k_msgq_get(&sensor_msgq, &frame, K_FOREVER) == 0) {
            StateEstimate state{};
            quat_to_euler(frame.truth.quat, state.attitude_rad);
            for (int i = 0; i < 3; i++) {
                state.rate_rad_s[i] = frame.imu.gyro[i];
            }
            state.altitude_m = frame.truth.pos_m[2];
            state.climb_rate_m_s = frame.truth.vel_m_s[2];
            state.timestamp_us = frame.imu.timestamp_us;
            k_msgq_put(&state_msgq, &state, K_NO_WAIT);
        }
    }
}

// TODO(fas 1): kaskad-PID (rate -> attityd -> höjd) mot mål-hover-höjd.
// Använd state.timestamp_us (sim-tid) för dt, inte k_uptime — sim och FC
// går i lockstep men inte nödvändigtvis i realtid.
void control_thread_fn(void *, void *, void *)
{
    StateEstimate state;
    int64_t last_log_us = -kLogPeriodUs;
    while (true) {
        if (k_msgq_get(&state_msgq, &state, K_FOREVER) == 0) {
            if (state.timestamp_us - last_log_us >= kLogPeriodUs) {
                last_log_us = state.timestamp_us;
                LOG_INF("t=%lld ms rpy=[%d %d %d] mrad alt=%d mm vz=%d mm/s",
                        state.timestamp_us / 1000, (int)(state.attitude_rad[0] * 1000),
                        (int)(state.attitude_rad[1] * 1000), (int)(state.attitude_rad[2] * 1000),
                        (int)(state.altitude_m * 1000), (int)(state.climb_rate_m_s * 1000));
            }
            Setpoint sp{};
            sp.timestamp_us = state.timestamp_us;
            k_msgq_put(&setpoint_msgq, &sp, K_NO_WAIT);
        }
    }
}

// TODO(fas 1): riktig mixer-matris (roll/pitch/yaw-moment). Motorlayouten
// ska härledas från ARL-robotens allocation_matrix, se ../sim/README.md.
// Just nu fördelas bara total thrust lika på alla motorer.
void mixer_thread_fn(void *, void *, void *)
{
    for (const auto &m : motors) {
        if (!pwm_is_ready_dt(&m)) {
            LOG_ERR("motor-PWM %s inte redo", m.dev->name);
            return;
        }
    }

    Setpoint sp;
    while (true) {
        if (k_msgq_get(&setpoint_msgq, &sp, K_FOREVER) == 0) {
            MotorOutput out{};
            for (float &d : out.duty) {
                d = sp.thrust;
            }
            // Skrivs i ordning 0..3: sim-PWM:en skickar paketet på sista kanalen.
            for (int i = 0; i < kNumMotors; i++) {
                const float duty = fminf(fmaxf(out.duty[i], 0.0f), 1.0f);
                pwm_set_pulse_dt(&motors[i], uint32_t(duty * float(motors[i].period)));
            }
        }
    }
}

}  // namespace

K_THREAD_DEFINE(sensor_tid, 2048, sensor_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(estimator_tid, 1024, estimator_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(control_tid, 1024, control_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(mixer_tid, 1024, mixer_thread_fn, NULL, NULL, NULL, 5, 0, 0);

int main(void)
{
    LOG_INF("drone_fc booting: sensor -> estimator -> control -> mixer");
    return 0;
}
