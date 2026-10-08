"""Fas 1: Isaac Lab hover-scen, kopplad mot Zephyr-FC:n i ../fc via en UDP-brygga.

Status: verifierad headless mot FC:n (2026-10-01). Lockstep 1:1, accel
≈ (0, 0, 9.81) i vila och rotorordningen som förväntat. Uppstart ca 6 s med
varm cache.

    ~/ISAC/.venv/bin/python3 sim/launch_hover_env.py --headless --max-steps 500
    ~/ISAC/.venv/bin/python3 sim/launch_hover_env.py      # med fönster

FC:ns sim-drivrutiner (fc/drivers/sim_imu.c, sim_pwm.c) är andra änden av
bryggan (bridge.py).

Modell: NTNU ARL-Robot-1 (isaaclab_assets.robots.arl_robot_1.ARL_ROBOT_1_CFG),
en färdig quadcopter-konfiguration med fyra individuellt styrbara rotorer
via isaaclab_contrib:s Multirotor/ThrusterCfg. Valdes över Bitcraze
Crazyflien (isaaclab_assets.CRAZYFLIE_CFG) eftersom Isaac Labs eget
Crazyflie-exempel bara applicerar en redan hopräknad total thrust+moment
på kroppen -- ARL-roboten tar fyra separata rotor-thrust-kommandon, vilket
är vad vi vill exercisera med FC:ns egen mixer (fc/src/main.cpp,
mixer_thread_fn). Rotorordningen är back_left, back_right, front_left,
front_right -- se sim/README.md för layouten enligt allocation_matrix.

USD-modellen streamas från NVIDIAs publika cloud-Nucleus första gången
(kräver internet), cachas sedan lokalt av Kit.
"""

import argparse

from bridge import DEFAULT_CMD_PORT, DEFAULT_STATE_PORT, Barometer, Lockstep, SimBridge
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Drone hover-loop (fas 1)")
parser.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT, help="UDP-port sim lyssnar på för motor-duty från FC:n")
parser.add_argument("--state-port", type=int, default=DEFAULT_STATE_PORT, help="UDP-port FC:n lyssnar på för state")
parser.add_argument(
    "--max-steps", type=int, default=0, help="Avsluta efter N fysik-steg (0 = kör tills fönstret stängs)"
)
parser.add_argument(
    "--lockstep-timeout", type=float, default=0.5, help="Sekunder att vänta på FC:ns svar per fysiksteg"
)
parser.add_argument("--spawn-height", type=float, default=0.3, help="Starthöjd i meter")
parser.add_argument(
    "--zero-g", action="store_true", help="Stäng av gravitationen (för FC:ns motortest, CONFIG_DRONE_MIXER_TEST)"
)
parser.add_argument("--baro-sigma", type=float, default=0.5, help="Barometerns brus i meter (vitt, 25 Hz)")
parser.add_argument("--baro-drift", type=float, default=0.3, help="Barometerns drift i meter (standardavvikelse)")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

# Isaac Lab/Sim-moduler måste importeras EFTER att AppLauncher startat
# Kit-processen ovan -- annars kraschar importen.
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.utils.math import axis_angle_from_quat, quat_apply_inverse, quat_conjugate, quat_mul  # noqa: E402
from isaaclab_assets.robots.arl_robot_1 import ARL_ROBOT_1_CFG  # noqa: E402
from isaaclab_contrib.assets import Multirotor  # noqa: E402

# Wire-protokollet (state/motor-duty) och lockstep ligger i bridge.py.

device = "cuda:0" if torch.cuda.is_available() else "cpu"

sim_cfg = sim_utils.SimulationCfg(dt=1 / 100, device=device, gravity=(0.0, 0.0, 0.0) if args.zero_g else (0.0, 0.0, -9.81))
sim = sim_utils.SimulationContext(sim_cfg)
sim.set_camera_view(eye=(2.5, 2.5, 2.0), target=(0.0, 0.0, 0.3))

ground_cfg = sim_utils.GroundPlaneCfg()
ground_cfg.func("/World/ground", ground_cfg)

light_cfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
light_cfg.func("/World/Light", light_cfg)

# Spawna över marken (default 0.3 m) istället för cfg-defaulten (0,0,0) för
# att inte starta interpenetrerad med marken.
init_state = ARL_ROBOT_1_CFG.init_state.replace(pos=(0.0, 0.0, args.spawn_height))
# ThrusterCfg.dt är MISSING som default -- måste matcha fysik-dt:t explicit,
# annars klagar configclass-valideringen vid spawn.
thruster_cfg = ARL_ROBOT_1_CFG.actuators["thrusters"].replace(dt=sim_cfg.dt)
robot_cfg = ARL_ROBOT_1_CFG.replace(
    prim_path="/World/Robot", init_state=init_state, actuators={"thrusters": thruster_cfg}
)
robot = Multirotor(robot_cfg)

sim.reset()

thrust_min, thrust_max = thruster_cfg.thrust_range
bridge = SimBridge(cmd_port=args.cmd_port, state_port=args.state_port)
lockstep = Lockstep(bridge, args.lockstep_timeout)
barometer = Barometer(noise_sigma_m=args.baro_sigma, drift_sigma_m=args.baro_drift)
# Motor-index i FC:ns duty-paket = index i den här listan.
print(f"[bridge] thruster-ordning: {robot.thruster_names}", flush=True)
# Massa och tröghet behövs för att dimensionera PID:en (hover-thrust = m·g).
# (Multirotor byter ut data-containern och tappar default_mass, så läs från PhysX.)
mass_kg = robot.root_physx_view.get_masses()[0].sum().item()
inertia_diag = robot.root_physx_view.get_inertias()[0, 0].view(3, 3).diagonal().tolist()
print(
    f"[sim] massa={mass_kg:.3f} kg (alla länkar), tröghet rot-länk diag={[round(i, 5) for i in inertia_diag]} kg·m²,"
    f" gravitation={'AV' if args.zero_g else 'på'}",
    flush=True,
)

gravity_w = torch.tensor(sim_cfg.gravity, device=device).unsqueeze(0)
sim_time_us = 0
prev_quat_w = None
prev_pos_w = None
sim_dt = sim_cfg.dt
step_count = 0


def to_list(t: torch.Tensor) -> list[float]:
    return t[0].tolist()


try:
    while simulation_app.is_running():
        duty = torch.tensor(bridge.latest_motor_duty(), device=device).clamp(0.0, 1.0)
        thrust_n = thrust_min + duty * (thrust_max - thrust_min)
        robot.set_thrust_target(thrust_n.unsqueeze(0))
        robot.write_data_to_sim()

        sim.step()
        robot.update(sim_dt)
        sim_time_us += int(round(sim_dt * 1e6))
        step_count += 1

        data = robot.data
        quat_w = data.root_quat_w  # (w, x, y, z)
        # Accelerometer: specifik kraft (a - g) i kroppsramen. Body 0 = rot-länken.
        # Verifierat: ≈ (0, 0, 9.81) i vila.
        accel_b = quat_apply_inverse(quat_w, data.body_lin_acc_w[:, 0] - gravity_w)
        # Gyro och hastighet från poseändringen sedan förra steget, inte från
        # PhysX hastighetstillstånd. När drönaren står på marken rapporterar
        # PhysX restvärden från kontaktlösaren (ca 34/14/-18 mrad/s och vz 23
        # mm/s) fast posen är helt konstant, vilket en riktig IMU aldrig
        # skulle mäta. Poseskillnaden ger 0 i vila och samma värden i luften,
        # med ett halvt stegs fördröjning (5 ms).
        if prev_quat_w is None:
            gyro_b, vel_w = data.root_ang_vel_b, data.root_lin_vel_w
        else:
            dq_b = quat_mul(quat_conjugate(prev_quat_w), quat_w)  # rotation i kroppsramen
            gyro_b = axis_angle_from_quat(dq_b) / sim_dt
            vel_w = (data.root_pos_w - prev_pos_w) / sim_dt
        prev_quat_w = quat_w.clone()
        prev_pos_w = data.root_pos_w.clone()
        # Barometern före state-paketet, så att FC:n har den när steget körs.
        pressure_pa = barometer.sample(sim_time_us, data.root_pos_w[0, 2].item())
        if pressure_pa is not None:
            bridge.send_baro(sim_time_us, pressure_pa)
        bridge.send_state(
            sim_time_us,
            quat_xyzw=(*to_list(quat_w[:, 1:]), quat_w[0, 0].item()),
            gyro_b=to_list(gyro_b),
            accel_b=to_list(accel_b),
            pos_w=to_list(data.root_pos_w),
            vel_w=to_list(vel_w),
        )
        # Vänta på FC:ns svar innan nästa fysiksteg (bara om FC:n är ansluten).
        lockstep.wait()

        if step_count % 20 == 0:
            altitude = data.root_pos_w[0, 2].item()
            print(
                f"[smoke] step={step_count} t={sim_time_us // 1000}ms altitude={altitude:.3f}m"
                f" accel_b={[round(a, 2) for a in to_list(accel_b)]} fc_paket={bridge.cmd_packets}",
                flush=True,
            )

        if args.max_steps and step_count >= args.max_steps:
            break
except KeyboardInterrupt:
    print("\n[sim] avbruten med Ctrl+C", flush=True)
finally:
    # Vanlig close() hänger (100 % CPU i close_stage, Isaac Sim 5.1 med
    # ARL-roboten, se PROJECT_GOALS.md fas 2). Ingen data behöver sparas vid
    # avslut, så hoppa över städningen. Körs även vid Ctrl+C och exceptions.
    simulation_app.close(skip_cleanup=True)
