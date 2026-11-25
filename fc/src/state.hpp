#ifndef DRONE_FC_STATE_HPP_
#define DRONE_FC_STATE_HPP_

// Estimatorns utsignal, som delas av control-tråden, regulatorn och testerna.

#include <math.h>
#include <stdint.h>

struct StateEstimate {
    float attitude_rad[3];  // roll, pitch, yaw
    float rate_rad_s[3];    // roll-, pitch-, yaw-rate (kroppsram)
    float altitude_m;
    float climb_rate_m_s;
    // Horisontell hastighet i världsramen (x, y). Finns bara som ground
    // truth i sim:en; på hårdvara kräver den GPS eller optiskt flöde.
    float velocity_xy_m_s[2];
    int64_t timestamp_us;
};

// Kvaternion (x, y, z, w) -> roll/pitch/yaw (ZYX-Euler).
inline void quat_to_euler(const float q[4], float rpy[3])
{
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    rpy[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    const float sinp = 2.0f * (w * y - z * x);
    rpy[1] = fabsf(sinp) >= 1.0f ? copysignf(float(M_PI) / 2.0f, sinp) : asinf(sinp);
    rpy[2] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

// Världens upp-axel uttryckt i kroppsramen: tredje raden i R(q), dvs
// R(q)ᵀ·(0, 0, 1). Världens z-komponent av en kroppsvektor u är up · u.
inline void world_up_in_body(const float q[4], float up[3])
{
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    up[0] = 2.0f * (x * z - w * y);
    up[1] = 2.0f * (y * z + w * x);
    up[2] = w * w - x * x - y * y + z * z;
}

// En världsvektor uttryckt i kroppsramen: R(q)ᵀ·v.
inline void world_to_body(const float q[4], const float v[3], float out[3])
{
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    out[0] = (1.0f - 2.0f * (y * y + z * z)) * v[0] + 2.0f * (x * y + w * z) * v[1] + 2.0f * (x * z - w * y) * v[2];
    out[1] = 2.0f * (x * y - w * z) * v[0] + (1.0f - 2.0f * (x * x + z * z)) * v[1] + 2.0f * (y * z + w * x) * v[2];
    out[2] = 2.0f * (x * z + w * y) * v[0] + 2.0f * (y * z - w * x) * v[1] + (1.0f - 2.0f * (x * x + y * y)) * v[2];
}

#endif /* DRONE_FC_STATE_HPP_ */
