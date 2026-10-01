#ifndef DRONE_FC_MIXER_HPP_
#define DRONE_FC_MIXER_HPP_

#include <stddef.h>

#include "airframe.hpp"

// Mixer: önskad kraft/moment i kroppsramen -> thrust per rotor.
//
// Effektivitetsmatrisen B (4xN) beskriver vad rotorerna gör:
//   [ Fz ]   [   1    ...   1   ]
//   [ τx ] = [  y_i   ...  y_N  ] · f
//   [ τy ]   [ -x_i   ... -x_N  ]
//   [ τz ]   [  k_i   ...  k_N  ]
// Mixern är pseudoinversen M = Bᵀ(BBᵀ)⁻¹, så f = M · [Fz τx τy τz]ᵀ.
// För en vanlig quad (N = 4) är det en exakt invers.

namespace mixer {

struct Wrench {
    float thrust_n;      // total kraft längs kroppens z
    float torque_nm[3];  // moment kring kroppens x, y, z
};

// Inverterar en 4x4-matris (Gauss-Jordan med pivotering). False om singulär.
bool invert4x4(const float in[4][4], float out[4][4]);

template <size_t N>
class Mixer {
public:
    Mixer(const airframe::Rotor (&rotors)[N], float thrust_min_n, float thrust_max_n)
        : thrust_min_n_(thrust_min_n), thrust_max_n_(thrust_max_n)
    {
        for (size_t i = 0; i < N; i++) {
            b_[0][i] = 1.0f;
            b_[1][i] = rotors[i].y_m;
            b_[2][i] = -rotors[i].x_m;
            b_[3][i] = rotors[i].yaw_coeff;
        }
        // M = Bᵀ (B Bᵀ)⁻¹
        float bbt[4][4] = {};
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 4; c++) {
                for (size_t i = 0; i < N; i++) {
                    bbt[r][c] += b_[r][i] * b_[c][i];
                }
            }
        }
        float bbt_inv[4][4];
        valid_ = invert4x4(bbt, bbt_inv);
        for (size_t i = 0; i < N; i++) {
            for (int c = 0; c < 4; c++) {
                m_[i][c] = 0.0f;
                for (int r = 0; r < 4; r++) {
                    m_[i][c] += b_[r][i] * bbt_inv[r][c];
                }
            }
        }
    }

    // Geometrin gick att invertera (annars kan airframen inte styras i alla fyra axlar).
    bool valid() const { return valid_; }

    // Räknar thrust per rotor. Returnerar true om utsignalen fick
    // desatureras. Prioritering: moment (attityd) före total thrust:
    //  1. Får inte momentdelen plats i [min, max] skalas den ner.
    //  2. Thrustdelen flyttas sedan upp/ner så att allt ryms.
    bool mix(const Wrench &w, float (&thrust_n)[N]) const
    {
        float f_torque[N];
        float f_thrust[N];
        float tq_lo = 0.0f, tq_hi = 0.0f;
        for (size_t i = 0; i < N; i++) {
            f_torque[i] = m_[i][1] * w.torque_nm[0] + m_[i][2] * w.torque_nm[1] +
                          m_[i][3] * w.torque_nm[2];
            f_thrust[i] = m_[i][0] * w.thrust_n;
            tq_lo = i == 0 ? f_torque[i] : (f_torque[i] < tq_lo ? f_torque[i] : tq_lo);
            tq_hi = i == 0 ? f_torque[i] : (f_torque[i] > tq_hi ? f_torque[i] : tq_hi);
        }

        bool saturated = false;
        const float range = thrust_max_n_ - thrust_min_n_;
        if (tq_hi - tq_lo > range) {
            const float scale = range / (tq_hi - tq_lo);
            for (float &f : f_torque) {
                f *= scale;
            }
            saturated = true;
        }

        float lo = 0.0f, hi = 0.0f;
        for (size_t i = 0; i < N; i++) {
            thrust_n[i] = f_thrust[i] + f_torque[i];
            lo = i == 0 ? thrust_n[i] : (thrust_n[i] < lo ? thrust_n[i] : lo);
            hi = i == 0 ? thrust_n[i] : (thrust_n[i] > hi ? thrust_n[i] : hi);
        }
        float shift = 0.0f;
        if (hi > thrust_max_n_) {
            shift = thrust_max_n_ - hi;
        } else if (lo < thrust_min_n_) {
            shift = thrust_min_n_ - lo;
        }
        // Att lyfta upp till min-thrust är normalt (tomgång), inte mättnad.
        if (shift < 0.0f || (shift > 0.0f && w.thrust_n > N * thrust_min_n_)) {
            saturated = true;
        }
        for (size_t i = 0; i < N; i++) {
            float f = thrust_n[i] + shift;
            // Avrundningsskydd: efter steg 1–2 ska allt redan ligga inom gränserna.
            thrust_n[i] = f < thrust_min_n_ ? thrust_min_n_ : (f > thrust_max_n_ ? thrust_max_n_ : f);
        }
        return saturated;
    }

    // Vad rotorerna faktiskt ger för kraft/moment: B · f (för tester och loggning).
    Wrench wrench(const float (&thrust_n)[N]) const
    {
        Wrench w{};
        for (size_t i = 0; i < N; i++) {
            w.thrust_n += b_[0][i] * thrust_n[i];
            for (int a = 0; a < 3; a++) {
                w.torque_nm[a] += b_[a + 1][i] * thrust_n[i];
            }
        }
        return w;
    }

private:
    float b_[4][N];
    float m_[N][4];
    float thrust_min_n_;
    float thrust_max_n_;
    bool valid_;
};

}  // namespace mixer

#endif /* DRONE_FC_MIXER_HPP_ */
