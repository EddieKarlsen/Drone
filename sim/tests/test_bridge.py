"""Enhetstester för bridge.py: paketformat, kontrakt mot FC-sidan och lockstep.

Kör med `python3 -m pytest sim/tests` (pytest finns i NCS-toolchainen, se
fc/scripts/ncs_env.sh). Inga Isaac-beroenden, ingen FC behövs.
"""

import inspect
import re
import socket
import struct
import time

import pytest

import bridge
from conftest import REPO_DIR

FC_DIR = REPO_DIR / "fc"


# --- Kontrakt mot FC-sidan ---------------------------------------------------

C_TYPES = {"uint64_t": "Q", "float": "f"}


def c_struct_fields(source: str, name: str) -> list[tuple[str, str, int]]:
    """(typ, namn, antal) per fält i en enkel C-struct (skalärer och fasta arrayer)."""
    body = re.search(rf"struct {name} \{{(.*?)\}};", source, re.S).group(1)
    return [(ctype, field, int(count or 1))
            for ctype, field, count in re.findall(r"(\w+)\s+(\w+)(?:\[(\d+)\])?;", body)]


@pytest.fixture(scope="module")
def sim_imu_fields():
    return c_struct_fields((FC_DIR / "drivers" / "sim_imu.c").read_text(), "sim_imu_packet")


def test_state_format_matches_sim_imu_struct(sim_imu_fields):
    fmt = "<" + "".join(f"{n if n > 1 else ''}{C_TYPES[t]}" for t, _, n in sim_imu_fields)
    assert fmt == bridge.STATE_FMT


# Typerna räcker inte: gyro och accel är båda float[3] och kan byta plats
# utan att formatet ändras. send_state packar i parameterordning, så
# namnen i C-structen ska komma i samma ordning (quat <-> quat_xyzw osv.).
def test_state_field_order_matches_send_state(sim_imu_fields):
    params = list(inspect.signature(bridge.SimBridge.send_state).parameters)[1:]
    c_names = [name for _, name, _ in sim_imu_fields]
    assert len(params) == len(c_names)
    for c_name, param in zip(c_names, params):
        assert param == c_name or param.startswith(c_name + "_"), (c_name, param)


def test_state_size():
    assert struct.calcsize(bridge.STATE_FMT) == bridge.STATE_SIZE == 72


def test_ports_and_channels_match_devicetree():
    overlay = (FC_DIR / "boards" / "native_sim_native_64.overlay").read_text()
    imu = re.search(r"sim-imu \{.*?port = <(\d+)>", overlay, re.S)
    pwm = re.search(r"sim-pwm \{.*?remote-port = <(\d+)>.*?channels = <(\d+)>", overlay, re.S)
    assert int(imu.group(1)) == bridge.DEFAULT_STATE_PORT
    assert int(pwm.group(1)) == bridge.DEFAULT_CMD_PORT
    assert int(pwm.group(2)) == bridge.NUM_MOTORS


def test_num_motors_matches_airframe():
    airframe = (FC_DIR / "src" / "airframe.hpp").read_text()
    rotors = re.search(r"kRotors\[\] = \{(.*?)\};", airframe, re.S).group(1)
    assert rotors.count("{") == bridge.NUM_MOTORS


# --- SimBridge över loopback -------------------------------------------------


@pytest.fixture
def fc_socket():
    """Låtsas-FC: tar emot state och skickar duty tillbaka."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    s.settimeout(1.0)
    yield s
    s.close()


@pytest.fixture
def sim_bridge(fc_socket):
    b = bridge.SimBridge(cmd_port=0, state_port=fc_socket.getsockname()[1])
    yield b
    b._cmd_sock.close()
    b._state_sock.close()


def send_duty(fc_socket, sim_bridge, duty):
    fc_socket.sendto(struct.pack(bridge.MOTOR_CMD_FMT, *duty), sim_bridge._cmd_sock.getsockname())


def test_send_state_roundtrip(fc_socket, sim_bridge):
    fields = dict(timestamp_us=123456789, quat_xyzw=(0.1, 0.2, 0.3, 0.9), gyro_b=(1.0, -2.0, 3.0),
                  accel_b=(0.0, 0.5, 9.81), pos_w=(1.5, -2.5, 0.75), vel_w=(0.0, 0.1, -0.2))
    sim_bridge.send_state(**fields)
    data, _ = fc_socket.recvfrom(1024)
    assert len(data) == 72
    got = struct.unpack(bridge.STATE_FMT, data)
    assert got[0] == fields["timestamp_us"]
    expected = [v for k in ("quat_xyzw", "gyro_b", "accel_b", "pos_w", "vel_w") for v in fields[k]]
    assert got[1:] == pytest.approx(expected)


def test_send_state_without_listener_does_not_raise():
    # Port 9 (discard) på loopback: ingen lyssnar, UDP ska bara tappa paketet.
    b = bridge.SimBridge(cmd_port=0, state_port=9)
    for _ in range(3):
        b.send_state(0, (0, 0, 0, 1), (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0))


def test_duty_is_zero_and_disconnected_before_fc(sim_bridge):
    assert sim_bridge.latest_motor_duty() == [0.0] * bridge.NUM_MOTORS
    assert not sim_bridge.connected


def test_latest_motor_duty_keeps_newest(fc_socket, sim_bridge):
    send_duty(fc_socket, sim_bridge, [0.1, 0.2, 0.3, 0.4])
    send_duty(fc_socket, sim_bridge, [0.5, 0.6, 0.7, 0.8])
    assert sim_bridge.wait_for_motor_duty(1.0)
    assert sim_bridge.latest_motor_duty() == pytest.approx([0.5, 0.6, 0.7, 0.8])
    assert sim_bridge.connected
    assert sim_bridge.cmd_packets == 2
    # Inget nytt: förra värdet ligger kvar.
    assert sim_bridge.latest_motor_duty() == pytest.approx([0.5, 0.6, 0.7, 0.8])


def test_wrong_size_packet_is_ignored(fc_socket, sim_bridge):
    fc_socket.sendto(b"\x00" * 7, sim_bridge._cmd_sock.getsockname())
    time.sleep(0.05)
    assert not sim_bridge.wait_for_motor_duty(0.05)
    assert not sim_bridge.connected
    assert sim_bridge.latest_motor_duty() == [0.0] * bridge.NUM_MOTORS


def test_wait_for_motor_duty_times_out(sim_bridge):
    t0 = time.monotonic()
    assert not sim_bridge.wait_for_motor_duty(0.1)
    assert 0.08 <= time.monotonic() - t0 < 0.5


# --- Lockstep ----------------------------------------------------------------


def test_lockstep_does_not_wait_before_fc(sim_bridge):
    lockstep = bridge.Lockstep(sim_bridge, timeout_s=1.0)
    t0 = time.monotonic()
    lockstep.wait()
    assert time.monotonic() - t0 < 0.05


def test_lockstep_syncs_and_falls_back(fc_socket, sim_bridge):
    lockstep = bridge.Lockstep(sim_bridge, timeout_s=0.1)
    send_duty(fc_socket, sim_bridge, [0.3] * 4)
    sim_bridge.wait_for_motor_duty(1.0)

    send_duty(fc_socket, sim_bridge, [0.4] * 4)
    lockstep.wait()
    assert lockstep._in_sync

    # FC:n tystnar: lockstep ger upp efter timeouten och sim:en går fritt.
    t0 = time.monotonic()
    lockstep.wait()
    assert not lockstep._in_sync
    assert time.monotonic() - t0 < 0.5
