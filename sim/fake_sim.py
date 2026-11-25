"""Lättviktig ersättare för Isaac Lab, för att testa bryggan mot FC:n.

Ren Python (ingen GPU, inget Isaac) -- startar på en sekund:

    python3 sim/fake_sim.py --duration 5

Fysiken är medvetet minimal: en punktmassa som bara rör sig vertikalt,
attityden är alltid identitet och marken ligger på z = 0. Thrust per
motor mappas som i launch_hover_env.py (linjärt över ARL-robotens
thrust_range), och motorerna har samma fördröjning som i Isaac (första
ordningen på varvtalet, √thrust). Massan är ARL-robotens. Det räcker för
att flyga höjdloopen och uppdraget, men inte för att tuna attityd.

Med --offboard-altitude spelar den även en enkel planerare: mellan
--offboard-start och --offboard-end (sim-tid) skickas ett offboard-börvärde
(höjd över marken, hastighet 0, yaw 0) varje steg. Då går FC:n från HOVER
till OFFBOARD och tillbaka. Bara höjden märks, eftersom modellen är vertikal.

--record <katalog> spelar in körningen med FC:ns telemetri (flight_record.py),
och --stop-when-done avslutar när uppdraget är slut.
"""

import argparse
import math
import time

import flight_record
from bridge import DEFAULT_CMD_PORT, DEFAULT_STATE_PORT, Barometer, Lockstep, OffboardLink, SimBridge

GRAVITY = 9.81
THRUST_MIN_N, THRUST_MAX_N = 0.1, 10.0  # ARL_ROBOT_1_THRUSTER.thrust_range
TAU_UP_S, TAU_DOWN_S = 0.065, 0.005  # tau_inc_range (mitten), tau_dec_range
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
parser.add_argument("--offboard-altitude", type=float, help="skicka offboard-börvärde: höjd över marken i meter")
parser.add_argument("--offboard-start", type=float, default=0.0, help="sim-sekund då börvärdena börjar")
parser.add_argument("--offboard-end", type=float, default=math.inf, help="sim-sekund då börvärdena slutar")
parser.add_argument("--offboard-yaw-deg", type=float, default=0.0, help="offboard heading in degrees (world frame)")
flight_record.add_args(parser)
args = parser.parse_args()

bridge = SimBridge(cmd_port=args.cmd_port, state_port=args.state_port)
lockstep = Lockstep(bridge, args.lockstep_timeout)
barometer = Barometer(noise_sigma_m=args.baro_sigma, drift_sigma_m=args.baro_drift, seed=args.seed)
offboard = OffboardLink() if args.offboard_altitude is not None else None
session = flight_record.Session(args, "fake_sim")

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
    bridge.send_state(
        sim_time_us, (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, az + GRAVITY), (0.0, 0.0, z), (0.0, 0.0, vz)
    )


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
    # Börvärdet före state-paketet, så att FC:n har det när steget körs.
    if offboard and args.offboard_start <= sim_time_us / 1e6 < args.offboard_end:
        offboard.send(sim_time_us, (0.0, 0.0), args.offboard_altitude, math.radians(args.offboard_yaw_deg))
    send_state((vz - vz_before) / args.dt)
    lockstep.wait()
    if session.step(sim_time_us, (0.0, 0.0, z), (0.0, 0.0, vz), (0.0, 0.0, 0.0, 1.0)):
        print("[fake_sim] uppdraget är slut", flush=True)
        break

    if step % 100 == 0:
        duty_str = " ".join(f"{d:.2f}" for d in duty)
        print(
            f"[fake_sim] t={sim_time_us / 1e6:.2f}s z={z:.3f}m vz={vz:.3f}m/s duty=[{duty_str}] "
            f"fc_paket={bridge.cmd_packets}",
            flush=True,
        )

    if args.realtime:
        time.sleep(max(0.0, wall_start + sim_time_us / 1e6 - time.monotonic()))

session.finish()
wall = time.monotonic() - wall_start
print(
    f"[fake_sim] klart: {step} steg, {bridge.cmd_packets} motorpaket från FC, "
    f"{sim_time_us / 1e6:.2f}s sim-tid på {wall:.2f}s väggtid",
    flush=True,
)
