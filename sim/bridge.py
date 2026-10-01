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

  FC -> sim, port 5602. Skickas av drone,sim-pwm (fc/drivers/sim_pwm.c):
    float  duty[4]           0..1 per motor, i robotens thruster-ordning

Ramar: världen är Isaac Sims Z-upp, kroppsramen är robotens egen.

Lockstep: FC:n svarar med exakt ett motorpaket per state-paket (hela
pipelinen drivs av IMU:ns DRDY). Sim:en kan därför vänta på svaret innan
nästa fysiksteg, så att FC och fysik inte glider isär oavsett hur fort
sim:en råkar gå. Se `SimBridge.wait_for_motor_duty`.
"""

import select
import socket
import struct

STATE_FMT = "<Q4f3f3f3f3f"
STATE_SIZE = struct.calcsize(STATE_FMT)
assert STATE_SIZE == 72

NUM_MOTORS = 4
MOTOR_CMD_FMT = f"<{NUM_MOTORS}f"
MOTOR_CMD_SIZE = struct.calcsize(MOTOR_CMD_FMT)

DEFAULT_STATE_PORT = 5601
DEFAULT_CMD_PORT = 5602


class SimBridge:
    """Icke-blockerande UDP-brygga mot FC-processen.

    Ingen handskakning. Innan FC:n har svarat en gång skickas state ut i
    tomma intet (ok, UDP) och motor-duty är allt-noll. Efter första
    svaret räknas FC:n som ansluten och lockstep kan användas.
    """

    def __init__(self, cmd_port: int = DEFAULT_CMD_PORT, state_port: int = DEFAULT_STATE_PORT,
                 host: str = "127.0.0.1"):
        self._cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._cmd_sock.setblocking(False)
        self._cmd_sock.bind((host, cmd_port))
        self._state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._state_addr = (host, state_port)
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
