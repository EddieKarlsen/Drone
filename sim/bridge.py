"""UDP-bryggan mellan sim (Isaac Lab eller fake_sim.py) och Zephyr-FC:n i ../fc.

Inga Isaac-beroenden -- importeras av både launch_hover_env.py och
fake_sim.py.

Wire-protokoll (little-endian):

  sim -> FC, port 5601, 72 byte. Tas emot av drone,sim-imu
  (fc/drivers/sim_imu.c):
    uint64 timestamp_us      sim-tid
    float  quat[4]           attityd x, y, z, w (kropp -> värld)
    float  gyro[3]           vinkelhastighet i kroppsramen, rad/s
    float  accel[3]          specifik kraft i kroppsramen, m/s^2 (vad en
                             accelerometer mäter: a - g, dvs +9.81 i z i vila)
    float  pos[3]            position i världsramen, m
    float  vel[3]            hastighet i världsramen, m/s

  sim -> FC, port 5603, 12 byte, 25 Hz. Tas emot av drone,sim-baro
  (fc/drivers/sim_baro.c):
    uint64 timestamp_us      sim-tid
    float  pressure_pa       statiskt tryck, Pa (se Barometer)

  FC -> sim, port 5602. Skickas av drone,sim-pwm (fc/drivers/sim_pwm.c):
    float  duty[4]           0..1 per motor, i robotens thruster-ordning

  planerare -> FC, port 5604, 24 byte. Tas emot av fc/drivers/offboard_udp.c
  och används i läget OFFBOARD (fc/src/commander.hpp):
    uint64 timestamp_us      avsändarens tid (bara för loggning)
    float  velocity_xy[2]    m/s, världsram
    float  altitude_m        m över markhöjden vid arm
    float  yaw_rad           världsram, från x-axeln
  FC:n lyder bara i OFFBOARD, som uppdraget går till från HOVER när det
  finns börvärden. Slutar de komma (0,5 s) går FC:n tillbaka till HOVER.

  FC -> sim, port 5605, 56 byte, ett per reglersteg. Skickas av
  fc/drivers/telemetry_udp.c, format i fc/include/drone/telemetry_link.h:
    uint64 timestamp_us      samma sim-tid som state-paketet
    uint8  mode, flags, fault, reserved
    float  filter_rpy[3], filter_altitude_m, filter_climb_rate_m_s
    float  altitude_setpoint_m, velocity_setpoint_xy[2], yaw_setpoint_rad
    float  thrust_n, climb_setpoint_m_s
  Filtrens värden skickas även när regleringen flyger på facit, och flags
  säger vad den använde. Används för inspelning (flight_record.py).

Ramar: världen är Isaac Sims Z-upp, kroppsramen är robotens egen.

Offboard-länken ingår inte i lockstep: planeraren skickar när den vill.

Lockstep: FC:n svarar med exakt ett motorpaket per state-paket (hela
pipelinen drivs av IMU:ns DRDY). Sim:en kan därför vänta på svaret innan
nästa fysiksteg, så att FC och fysik inte glider isär oavsett hur fort
sim:en råkar gå. Se `SimBridge.wait_for_motor_duty`. Barometern ingår inte
i lockstep: den skickas före state-paketet i samma steg, och FC:n läser
den när den finns.
"""

import math
import random
import select
import socket
import struct
from typing import NamedTuple

STATE_FMT = "<Q4f3f3f3f3f"
STATE_SIZE = struct.calcsize(STATE_FMT)
assert STATE_SIZE == 72

NUM_MOTORS = 4
MOTOR_CMD_FMT = f"<{NUM_MOTORS}f"
MOTOR_CMD_SIZE = struct.calcsize(MOTOR_CMD_FMT)

BARO_FMT = "<Qf"
BARO_SIZE = struct.calcsize(BARO_FMT)
assert BARO_SIZE == 12

OFFBOARD_FMT = "<Q4f"
OFFBOARD_SIZE = struct.calcsize(OFFBOARD_FMT)
assert OFFBOARD_SIZE == 24

TELEMETRY_FMT = "<QBBBx3f3f2f3f"
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FMT)
assert TELEMETRY_SIZE == 56

# commander::Mode i fc/src/commander.hpp, i samma ordning.
MODE_NAMES = ("DISARMED", "IDLE", "TAKEOFF", "HOVER", "OFFBOARD", "LAND", "FAILSAFE")
# TELEMETRY_FLAG_* i telemetry_link.h.
FLAG_ARMED = 0x01
FLAG_ATTITUDE_GT = 0x02
FLAG_ALTITUDE_GT = 0x04

DEFAULT_STATE_PORT = 5601
DEFAULT_CMD_PORT = 5602
DEFAULT_BARO_PORT = 5603
DEFAULT_OFFBOARD_PORT = 5604
DEFAULT_TELEMETRY_PORT = 5605

# Standardatmosfären (ISA) under 11 km. FC:n räknar tillbaka med samma
# formel (pressure_to_altitude i fc/src/altitude.hpp).
SEA_LEVEL_PA = 101325.0
_ISA_SCALE_M = 44330.77
_ISA_EXP = 0.190263


def altitude_to_pressure(altitude_m: float) -> float:
    return SEA_LEVEL_PA * (1.0 - altitude_m / _ISA_SCALE_M) ** (1.0 / _ISA_EXP)


def pressure_to_altitude(pressure_pa: float) -> float:
    return _ISA_SCALE_M * (1.0 - (pressure_pa / SEA_LEVEL_PA) ** _ISA_EXP)


class Barometer:
    """Simulerad barometer: sann höjd + vitt brus + långsam drift, som tryck.

    Driften är en första ordningens Gauss–Markov-process (stationär
    standardavvikelse drift_sigma_m, tidskonstant drift_tau_s), som
    temperatur- och väderdrift i en riktig sensor. Fast seed, så att
    körningar och tester är reproducerbara.
    """

    def __init__(
        self,
        rate_hz: float = 25.0,
        noise_sigma_m: float = 0.5,
        drift_sigma_m: float = 0.3,
        drift_tau_s: float = 300.0,
        seed: int = 1,
    ):
        self.period_us = int(round(1e6 / rate_hz))
        self.noise_sigma_m = noise_sigma_m
        self.drift_sigma_m = drift_sigma_m
        self.drift_tau_s = drift_tau_s
        self.drift_m = 0.0
        self._rng = random.Random(seed)
        self._next_us = None
        self._last_us = None

    def sample(self, timestamp_us: int, altitude_m: float) -> float | None:
        """Tryck i Pa om ett sampel är dags vid timestamp_us, annars None."""
        if self._next_us is not None and timestamp_us < self._next_us:
            return None
        if self._last_us is not None and self.drift_tau_s > 0.0:
            dt = (timestamp_us - self._last_us) * 1e-6
            a = math.exp(-dt / self.drift_tau_s)
            self.drift_m = a * self.drift_m + self.drift_sigma_m * math.sqrt(1.0 - a * a) * self._rng.gauss(0.0, 1.0)
        self._last_us = timestamp_us
        self._next_us = timestamp_us + self.period_us
        measured = altitude_m + self.drift_m + self.noise_sigma_m * self._rng.gauss(0.0, 1.0)
        return altitude_to_pressure(measured)


class SimBridge:
    """Icke-blockerande UDP-brygga mot FC-processen.

    Ingen handskakning. Innan FC:n har svarat en gång skickas state ut i
    tomma intet (ok, UDP) och motor-duty är allt-noll. Efter första
    svaret räknas FC:n som ansluten och lockstep kan användas.
    """

    def __init__(
        self,
        cmd_port: int = DEFAULT_CMD_PORT,
        state_port: int = DEFAULT_STATE_PORT,
        host: str = "127.0.0.1",
        baro_port: int = DEFAULT_BARO_PORT,
    ):
        self._cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._cmd_sock.setblocking(False)
        self._cmd_sock.bind((host, cmd_port))
        self._state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._state_addr = (host, state_port)
        self._baro_addr = (host, baro_port)
        self._last_duty = [0.0] * NUM_MOTORS
        self.connected = False
        self.cmd_packets = 0

    def _drain(self) -> bool:
        got = False
        while True:
            try:
                data, _ = self._cmd_sock.recvfrom(MOTOR_CMD_SIZE)
            except BlockingIOError:
                return got
            if len(data) == MOTOR_CMD_SIZE:
                self._last_duty = list(struct.unpack(MOTOR_CMD_FMT, data))
                self.connected = True
                self.cmd_packets += 1
                got = True

    def latest_motor_duty(self) -> list[float]:
        """Töm mottagningskön, returnera senaste duty (eller förra om inget nytt kommit)."""
        self._drain()
        return self._last_duty

    def wait_for_motor_duty(self, timeout_s: float) -> bool:
        """Vänta (högst timeout_s) på ett nytt motorpaket. True om ett kom."""
        if self._drain():
            return True
        readable, _, _ = select.select([self._cmd_sock], [], [], timeout_s)
        return bool(readable) and self._drain()

    def send_state(self, timestamp_us: int, quat_xyzw, gyro_b, accel_b, pos_w, vel_w):
        packet = struct.pack(STATE_FMT, timestamp_us, *quat_xyzw, *gyro_b, *accel_b, *pos_w, *vel_w)
        try:
            self._state_sock.sendto(packet, self._state_addr)
        except OSError:
            pass  # ingen lyssnare uppkopplad än -- ok, best-effort

    def send_baro(self, timestamp_us: int, pressure_pa: float):
        packet = struct.pack(BARO_FMT, timestamp_us, pressure_pa)
        try:
            self._state_sock.sendto(packet, self._baro_addr)
        except OSError:
            pass


class OffboardLink:
    """Planerarens sida: skickar offboard-börvärden till FC:n (best-effort UDP)."""

    def __init__(self, port: int = DEFAULT_OFFBOARD_PORT, host: str = "127.0.0.1"):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._addr = (host, port)

    def send(self, timestamp_us: int, velocity_xy, altitude_m: float, yaw_rad: float):
        packet = struct.pack(OFFBOARD_FMT, timestamp_us, *velocity_xy, altitude_m, yaw_rad)
        try:
            self._sock.sendto(packet, self._addr)
        except OSError:
            pass

    def close(self):
        self._sock.close()


class Telemetry(NamedTuple):
    """Ett telemetripaket från FC:n, avkodat (se TELEMETRY_FMT)."""

    timestamp_us: int
    mode: str
    flags: int
    fault: int
    filter_rpy: tuple[float, float, float]
    filter_altitude_m: float
    filter_climb_rate_m_s: float
    altitude_setpoint_m: float
    velocity_setpoint_xy: tuple[float, float]
    yaw_setpoint_rad: float
    thrust_n: float
    climb_setpoint_m_s: float

    @classmethod
    def unpack(cls, data: bytes) -> "Telemetry":
        v = struct.unpack(TELEMETRY_FMT, data)
        mode = MODE_NAMES[v[1]] if v[1] < len(MODE_NAMES) else f"MODE{v[1]}"
        return cls(v[0], mode, v[2], v[3], tuple(v[4:7]), v[7], v[8], v[9], tuple(v[10:12]), v[12], v[13], v[14])


class TelemetryReceiver:
    """Tar emot FC:ns telemetri (icke-blockerande). Tappade paket är ok."""

    def __init__(self, port: int = DEFAULT_TELEMETRY_PORT, host: str = "127.0.0.1"):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        self._sock.bind((host, port))
        self.latest: Telemetry | None = None

    def drain(self) -> list[Telemetry]:
        """Alla paket som kommit sedan förra anropet, äldst först."""
        out = []
        while True:
            try:
                data, _ = self._sock.recvfrom(TELEMETRY_SIZE + 1)
            except BlockingIOError:
                return out
            if len(data) == TELEMETRY_SIZE:
                out.append(Telemetry.unpack(data))
                self.latest = out[-1]

    def close(self):
        self._sock.close()


class OffboardScript:
    """Skriptad planerare i sim-tid, för reproducerbara jämförelser.

    Skickar samma börvärde (hastighet i världsram, höjd över marken vid
    arm, kurs) varje steg från start, så att uppdraget går till OFFBOARD
    när HOVER nås. Tiden räknas från första steget i OFFBOARD (enligt
    telemetrin), och efter duration_s slutar börvärdena. Då flyger varje
    variant lika länge i OFFBOARD, oavsett när den armade. Kräver
    telemetrin: utan den slutar börvärdena aldrig.
    """

    def __init__(self, velocity_xy, altitude_m: float, yaw_rad: float, duration_s: float):
        self.velocity_xy = tuple(velocity_xy)
        self.altitude_m = altitude_m
        self.yaw_rad = yaw_rad
        self.duration_us = int(duration_s * 1e6)
        self.start_us: int | None = None

    def setpoint(self, timestamp_us: int, mode: str | None):
        """(velocity_xy, altitude_m, yaw_rad) att skicka nu, eller None."""
        if self.start_us is None and mode == "OFFBOARD":
            self.start_us = timestamp_us
        if self.start_us is not None and timestamp_us - self.start_us >= self.duration_us:
            return None
        return self.velocity_xy, self.altitude_m, self.yaw_rad


class Lockstep:
    """Håller sim:en i takt med FC:n: ett fysiksteg per motorpaket.

    Väntar bara när FC:n har svarat minst en gång, så sim:en går fritt
    tills FC:n startas. Tappar den FC:n (timeout) går sim:en fritt igen
    tills nästa paket kommer.
    """

    def __init__(self, bridge: SimBridge, timeout_s: float):
        self._bridge = bridge
        self._timeout_s = timeout_s
        self._in_sync = False

    def wait(self):
        if not self._bridge.connected:
            return
        if self._bridge.wait_for_motor_duty(self._timeout_s):
            if not self._in_sync:
                print("[bridge] FC ansluten, kör i lockstep", flush=True)
            self._in_sync = True
        elif self._in_sync:
            print(f"[bridge] inget svar från FC på {self._timeout_s:.2f}s, kör fritt", flush=True)
            self._in_sync = False
