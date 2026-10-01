#ifndef DRONE_FC_AIRFRAME_HPP_
#define DRONE_FC_AIRFRAME_HPP_

// Airframe: NTNU ARL-Robot-1 (sim). Geometrin är utläst ur robotens
// allocation_matrix i isaaclab_assets/robots/arl_robot_1.py, som är exakt
// vad Isaac Lab använder för att räkna fram kraft och moment från de fyra
// rotorerna (se ../../sim/README.md, "Rotorlayout").
//
// Ramar: kroppsramen är robotens egen (z upp). Ett positivt moment kring x
// ger positiv roll-rate i gyrot.

namespace airframe {

struct Rotor {
    float x_m;        // position i kroppsramen
    float y_m;
    float yaw_coeff;  // yaw-moment per N thrust (Nm/N), tecknet = snurrriktning
};

// Ordningen = motorindex = sim:ens thruster_names.
inline constexpr Rotor kRotors[] = {
    {+0.13f, -0.13f, -0.07f},  // 0 back_left_prop
    {-0.13f, -0.13f, +0.07f},  // 1 back_right_prop
    {-0.13f, +0.13f, -0.07f},  // 2 front_left_prop
    {+0.13f, +0.13f, +0.07f},  // 3 front_right_prop
};
inline constexpr int kNumRotors = sizeof(kRotors) / sizeof(kRotors[0]);

// Uppmätt i Isaac (launch_hover_env.py skriver ut dem vid start). Hover
// kräver m·g ≈ 12.2 N, alltså ca 3 N per rotor (duty ≈ 0.30).
inline constexpr float kMassKg = 1.240f;
inline constexpr float kInertiaKgM2[3] = {0.013f, 0.014f, 0.013f};  // rot-länkens diagonal

// ThrusterCfg.thrust_range för ARL_ROBOT_1_THRUSTER. Motorerna har även
// dynamik: tidskonstant ca 50–80 ms upp, 5 ms ner (tau_inc/tau_dec_range).
inline constexpr float kThrustMinN = 0.1f;
inline constexpr float kThrustMaxN = 10.0f;

// "ESC-modell": sim:en mappar duty linjärt över thrust_range
// (launch_hover_env.py). På riktig hårdvara är thrust ungefär ∝ duty², så
// den här funktionen är det som byts vid portning — inte mixern.
inline float thrust_to_duty(float thrust_n)
{
    return (thrust_n - kThrustMinN) / (kThrustMaxN - kThrustMinN);
}

}  // namespace airframe

#endif /* DRONE_FC_AIRFRAME_HPP_ */
