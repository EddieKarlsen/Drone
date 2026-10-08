"""Lättviktig ersättare för Isaac Lab, för att testa bryggan mot FC:n.

Ren Python (ingen GPU, inget Isaac) -- startar på en sekund:

    python3 sim/fake_sim.py --duration 5

Fysiken är medvetet minimal: en punktmassa som bara rör sig vertikalt,
attityden är alltid identitet och marken ligger på z = 0. Thrust per
motor mappas som i launch_hover_env.py (linjärt över ARL-robotens
thrust_range), och motorerna har samma fördröjning som i Isaac (första
ordningen på varvtalet, √thrust). Massan är ARL-robotens. Det räcker för
att flyga höjdloopen och uppdraget, men inte för att tuna attityd.
"""

import argparse
import math
import time

from bridge import DEFAULT_CMD_PORT, DEFAULT_STATE_PORT, Barometer, Lockstep, SimBridge

GRAVITY = 9.81
THRUST_MIN_N, THRUST_MAX_N = 0.1, 10.0  # ARL_ROBOT_1_THRUSTER.thrust_range
TAU_UP_S, TAU_DOWN_S = 0.065, 0.005      # tau_inc_range (mitten), tau_dec_range
MOTOR_SUBSTEPS = 10

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT)
parser.add_argument("--state-port", type=int, default=DEFAULT_STATE_PORT)
parser.add_argument("--dt", type=float, default=0.01, help="fysiksteg i sekunder (100 Hz som Isaac-scenen)")
parser.add_argument("--mass", type=float, default=1.24, help="kg (ARL-Robot-1)")
parser.add_argument("--duration", type=float, default=0.0, help="sim-sekunder att köra (0 = för evigt)")
parser.add_argument("--lockstep-timeout", type=float, default=0.5, help="sekunder att vänta på FC per steg")
parser.add_argument("--no-wait-for-fc", action="store_true", help="börja stega direkt, utan att vänta in FC:n")
parser.add_argument("--baro-sigma", type=float, default=0.5, help="barometerns brus i meter (vitt, 25 Hz)")
parser.add_argument("--baro-drift", type=float, default=0.3, help="barometerns drift i meter (standardavvikelse)")
parser.add_argument("--realtime", action="store_true", help="sov så att sim-tid följer väggklockan")
args = parser.parse_args()

bridge = SimBridge(cmd_port=args.cmd_port, state_port=args.state_port)
lockstep = Lockstep(bridge, args.lockstep_timeout)
barometer = Barometer(noise_sigma_m=args.baro_sigma, drift_sigma_m=args.baro_drift)

z = vz = 0.0
motor_thrust = [THRUST_MIN_N] * 4
sim_time_us = 0
dt_us = int(round(args.dt * 1e6))
step = 0
wall_start = time.monotonic()

print(f"[fake_sim] skickar state till :{args.state_port}, lyssnar på motor-duty på :{args.cmd_port}", flush=True)


def send_state(az: float):
    pressure_pa = barometer.sample(sim_time_us, z)
    if pressure_pa is not None:
        bridge.send_baro(sim_time_us, pressure_pa)
    # Accelerometern mäter specifik kraft: a - g, med g = (0, 0, -GRAVITY).
    bridge.send_state(sim_time_us, (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, az + GRAVITY),
                      (0.0, 0.0, z), (0.0, 0.0, vz))


if not args.no_wait_for_fc:
    print("[fake_sim] väntar på FC ...", flush=True)
    while not bridge.connected:
        send_state(0.0)
        bridge.wait_for_motor_duty(0.2)
    wall_start = time.monotonic()

while not args.duration or sim_time_us < args.duration * 1e6:
    duty = [min(max(d, 0.0), 1.0) for d in bridge.latest_motor_duty()]
    target = [THRUST_MIN_N + d * (THRUST_MAX_N - THRUST_MIN_N) for d in duty]

    h = args.dt / MOTOR_SUBSTEPS
    vz_before = vz
    for _ in range(MOTOR_SUBSTEPS):
        for i in range(4):
            tau = TAU_UP_S if target[i] > motor_thrust[i] else TAU_DOWN_S
            rpm = math.sqrt(motor_thrust[i])
            rpm += (math.sqrt(target[i]) - rpm) * h / tau
            motor_thrust[i] = rpm * rpm
        az = sum(motor_thrust) / args.mass - GRAVITY
        vz += az * h
        z += vz * h
        if z <= 0.0:  # marken
            z, vz = 0.0, max(vz, 0.0)
    sim_time_us += dt_us
    step += 1

    # Accelerometern: stegets medelacceleration, så att den stämmer med
    # hastighetsändringen. Då kommer även stöten vid touchdown med (vz nollas
    # av marken inom ett delsteg), som på en riktig accelerometer.
    send_state((vz - vz_before) / args.dt)
    lockstep.wait()

    if step % 100 == 0:
        duty_str = " ".join(f"{d:.2f}" for d in duty)
        print(f"[fake_sim] t={sim_time_us / 1e6:.2f}s z={z:.3f}m vz={vz:.3f}m/s duty=[{duty_str}] "
              f"fc_paket={bridge.cmd_packets}", flush=True)

    if args.realtime:
        time.sleep(max(0.0, wall_start + sim_time_us / 1e6 - time.monotonic()))

wall = time.monotonic() - wall_start
print(f"[fake_sim] klart: {step} steg, {bridge.cmd_packets} motorpaket från FC, "
      f"{sim_time_us / 1e6:.2f}s sim-tid på {wall:.2f}s väggtid", flush=True)
