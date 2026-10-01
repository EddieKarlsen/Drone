#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(drone_fc, LOG_LEVEL_INF);

namespace {

constexpr uint32_t kSensorPeriodMs = 5;    // stub 200 Hz sensor rate
constexpr uint32_t kControlPeriodMs = 10;  // stub 100 Hz control rate

struct ImuSample {
    float accel[3];
    float gyro[3];
    int64_t timestamp_ms;
};

struct StateEstimate {
    float attitude_rad[3];  // roll, pitch, yaw
    float altitude_m;
    int64_t timestamp_ms;
};

struct Setpoint {
    float attitude_rad[3];
    float thrust;  // 0..1
};

struct MotorOutput {
    float duty[4];  // 0..1 per motor, X-configuration
};

K_MSGQ_DEFINE(imu_msgq, sizeof(ImuSample), 4, alignof(ImuSample));
K_MSGQ_DEFINE(state_msgq, sizeof(StateEstimate), 4, alignof(StateEstimate));
K_MSGQ_DEFINE(setpoint_msgq, sizeof(Setpoint), 4, alignof(Setpoint));

// TODO(fas 1): läs riktig IMU-data från sim-bryggan (socket mot Isaac
// Lab) istället för att bara skicka nollor vidare.
void sensor_thread_fn(void *, void *, void *)
{
    while (true) {
        ImuSample sample{};
        sample.timestamp_ms = k_uptime_get();
        k_msgq_put(&imu_msgq, &sample, K_NO_WAIT);
        k_msleep(kSensorPeriodMs);
    }
}

// TODO(fas 1): komplementärfilter/EKF. Passerar just nu bara igenom en
// tom state för att hålla pipelinen körbar end-to-end.
void estimator_thread_fn(void *, void *, void *)
{
    ImuSample sample;
    while (true) {
        if (k_msgq_get(&imu_msgq, &sample, K_FOREVER) == 0) {
            StateEstimate state{};
            state.timestamp_ms = sample.timestamp_ms;
            k_msgq_put(&state_msgq, &state, K_NO_WAIT);
        }
    }
}

// TODO(fas 1): kaskad-PID (rate -> attityd -> höjd) mot mål-hover-höjd.
void control_thread_fn(void *, void *, void *)
{
    StateEstimate state;
    while (true) {
        if (k_msgq_get(&state_msgq, &state, K_MSEC(kControlPeriodMs)) == 0) {
            Setpoint sp{};
            k_msgq_put(&setpoint_msgq, &sp, K_NO_WAIT);
        }
    }
}

// TODO(fas 1): mixer-matris för X-konfiguration, skriv motor-duty till
// sim-bryggan istället för att bara logga.
void mixer_thread_fn(void *, void *, void *)
{
    Setpoint sp;
    while (true) {
        if (k_msgq_get(&setpoint_msgq, &sp, K_FOREVER) == 0) {
            MotorOutput out{};
            LOG_INF("motor duty: [%d %d %d %d] (stub)",
                    (int)(out.duty[0] * 100), (int)(out.duty[1] * 100),
                    (int)(out.duty[2] * 100), (int)(out.duty[3] * 100));
        }
    }
}

}  // namespace

K_THREAD_DEFINE(sensor_tid, 1024, sensor_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(estimator_tid, 1024, estimator_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(control_tid, 1024, control_thread_fn, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(mixer_tid, 1024, mixer_thread_fn, NULL, NULL, NULL, 5, 0, 0);

int main(void)
{
    LOG_INF("drone_fc skeleton booting: sensor -> estimator -> control -> mixer");
    return 0;
}
