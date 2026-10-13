"""Integrationstest: den riktiga FC-binären (native_sim) mot bryggan.

Testet spelar sim och pratar wire-protokollet direkt via bridge.SimBridge,
så att det kan kontrollera varje paket. Kräver en byggd FC-binär i
miljövariabeln DRONE_FC_EXE, annars hoppas testerna över. Enklast:

    fc/scripts/run_integration.sh

som bygger FC:n med ASan/UBSan och kör alla tester i sim/tests.

Portarna är de fasta från devicetree (5601/5602), så Isaac eller
fake_sim.py får inte köra samtidigt.
"""

import math
import os
import re
import subprocess
import sys
import time

import pytest

import bridge
from conftest import SIM_DIR

FC_EXE = os.environ.get("DRONE_FC_EXE")
pytestmark = pytest.mark.skipif(not FC_EXE, reason="DRONE_FC_EXE inte satt (se fc/scripts/run_integration.sh)")

DT_US = 10_000  # 100 Hz som Isaac-scenen
REPLY_TIMEOUT_S = 0.5
SANITIZER_RE = re.compile(r"Sanitizer|runtime error:", re.I)


class Fc:
    def __init__(self, log_path):
        self.log_path = log_path
        self._log = open(log_path, "w")
        self.proc = subprocess.Popen([FC_EXE], stdout=self._log, stderr=subprocess.STDOUT)

    def log(self) -> str:
        if not self._log.closed:
            self._log.flush()
        return self.log_path.read_text(errors="replace")

    def stop(self) -> int:
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self._log.close()
        return self.proc.returncode


class Sim:
    """Minimal sim-sida: skickar state, väntar på exakt ett motorpaket.

    Med baro=True skickas en brusfri barometer (höjden = pos[2]) vart
    fjärde steg, som sim:arna gör. FC:n flyger på höjdfiltret och armar
    inte förrän det har initierats (1 s barometer).
    """

    def __init__(self, baro=True):
        self.bridge = bridge.SimBridge()
        self.t_us = 0
        self.baro = baro
        self.steps = 0

    def close(self):
        self.bridge._cmd_sock.close()
        self.bridge._state_sock.close()

    def send_baro(self, altitude_m=0.0, pressure_pa=None):
        """Ett barometersampel med samma tidsstämpel som nästa state-paket."""
        p = bridge.altitude_to_pressure(altitude_m) if pressure_pa is None else pressure_pa
        self.bridge.send_baro(self.t_us + DT_US, p)

    def send(self, quat=(0.0, 0.0, 0.0, 1.0), gyro=(0.0, 0.0, 0.0), accel=(0.0, 0.0, 9.81),
             pos=(0.0, 0.0, 0.0), vel=(0.0, 0.0, 0.0), dt_us=DT_US):
        self.t_us += dt_us
        self.bridge.send_state(self.t_us, quat, gyro, accel, pos, vel)

    def step(self, **state) -> list[float]:
        """Ett fysiksteg i lockstep. Returnerar FC:ns duty."""
        before = self.bridge.cmd_packets
        self.steps += 1
        alt = state.get("pos", (0.0, 0.0, 0.0))[2]
        # ISA-formeln gäller under 11 km: extrema testhöjder får ingen barometer.
        if self.baro and self.steps % 4 == 0 and math.isfinite(alt) and abs(alt) < 11_000:
            self.send_baro(altitude_m=alt)
        self.send(**state)
        assert self.bridge.wait_for_motor_duty(REPLY_TIMEOUT_S), f"inget svar från FC vid t={self.t_us} us"
        assert self.bridge.cmd_packets == before + 1, "FC:n svarade med fler än ett paket"
        return self.bridge.latest_motor_duty()

    def connect(self, timeout_s=10.0):
        deadline = time.monotonic() + timeout_s
        while not self.bridge.connected:
            assert time.monotonic() < deadline, "FC:n svarade aldrig"
            self.send()
            self.bridge.wait_for_motor_duty(0.2)
        # Töm eventuella sena svar från uppkopplingen innan lockstep mäts.
        time.sleep(0.1)
        self.bridge.latest_motor_duty()


@pytest.fixture
def fc(tmp_path):
    f = Fc(tmp_path / "fc.log")
    yield f
    rc = f.stop()
    log = f.log()
    assert not SANITIZER_RE.search(log), f"sanitizer-fynd i FC-loggen:\n{log}"
    assert rc in (0, -15), f"FC avslutades med {rc}:\n{log}"


@pytest.fixture
def sim(fc):
    s = Sim()
    s.connect()
    yield s
    s.close()


@pytest.fixture
def sim_without_baro(fc):
    s = Sim(baro=False)
    s.connect()
    yield s
    s.close()


def assert_valid_duty(duty):
    assert len(duty) == bridge.NUM_MOTORS
    for d in duty:
        assert math.isfinite(d) and 0.0 <= d <= 1.0, duty


def test_lockstep_one_reply_per_state(sim):
    for _ in range(200):  # 2 s sim-tid
        assert_valid_duty(sim.step())
    # Inga sena extrapaket efter sista steget.
    assert not sim.bridge.wait_for_motor_duty(0.2)


# Statusloggen visar höjdfiltrets skattning: brusfri barometer på 1,25 m
# och ingen acceleration ger 1250 mm och vz 0 när filtret är initierat.
def test_fc_logs_state(fc, sim):
    for _ in range(250):
        sim.step(pos=(0.0, 0.0, 1.25))
    log = fc.log()
    # ±3 mm: float-ISA har ca 2,6 mm upplösning nära havsytan.
    assert re.search(r"alt=12(4[7-9]|5[0-3])/-?\d+ mm vz=0 mm/s", log), log


def test_wrong_size_packet_is_ignored(fc, sim):
    before = sim.bridge.cmd_packets
    sim.bridge._state_sock.sendto(b"\x00" * 10, sim.bridge._state_addr)
    assert not sim.bridge.wait_for_motor_duty(0.3), "FC:n ska inte svara på trasiga paket"
    assert sim.bridge.cmd_packets == before
    assert "fel paketstorlek" in fc.log()
    for _ in range(10):
        assert_valid_duty(sim.step())


# NaN/inf/orimliga värden kastas av sim_imu-drivrutinen (som ett CRC-fel):
# inget svar, ingenting når regleringen, och FC:n fortsätter som vanligt
# när giltiga paket kommer igen.
@pytest.mark.parametrize("state", [
    dict(quat=(math.nan,) * 4),
    dict(gyro=(math.inf, -math.inf, math.nan)),
    dict(accel=(math.nan,) * 3),
    dict(pos=(0.0, 0.0, math.nan), vel=(0.0, 0.0, math.inf)),
    dict(pos=(0.0, 0.0, 1e7)),
], ids=["nan-quat", "inf-gyro", "nan-accel", "nan-pos", "too-large"])
def test_invalid_state_is_dropped(fc, sim, state):
    for _ in range(3):
        before = sim.bridge.cmd_packets
        sim.send(**state)
        assert not sim.bridge.wait_for_motor_duty(0.2), "FC:n ska inte svara på ogiltig data"
        assert sim.bridge.cmd_packets == before
    assert "ogiltigt sim-paket kastat" in fc.log()
    for _ in range(10):
        assert_valid_duty(sim.step())


# Giltig men extrem sim-data får aldrig ge ogiltig duty, krascha FC:n eller
# bryta lockstep. Viktigt när control-tråden får riktiga regulatorer.
@pytest.mark.parametrize("state", [
    dict(quat=(0.0, 0.0, 0.0, 0.0)),
    dict(quat=(0.0, 1.0, 0.0, 0.0)),  # upp och ner
    dict(gyro=(1e6, -1e6, 1e6), pos=(0.0, 0.0, 1e6)),
    dict(dt_us=0),
    dict(dt_us=5_000_000),  # glapp i sim-tiden
], ids=["zero-quat", "flipped", "huge", "dt0", "gap"])
def test_bad_state_gives_valid_duty(sim, state):
    for _ in range(3):
        assert_valid_duty(sim.step(**state))
    for _ in range(105):  # förbi nästa 1 Hz-logg, som också ska tåla datan
        assert_valid_duty(sim.step(**state))
    for _ in range(10):
        assert_valid_duty(sim.step())


def test_fake_sim_runs_against_fc(fc):
    out = subprocess.run([sys.executable, str(SIM_DIR / "fake_sim.py"), "--duration", "1"],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    m = re.search(r"klart: (\d+) steg, (\d+) motorpaket", out.stdout)
    assert m, out.stdout
    steps, packets = int(m.group(1)), int(m.group(2))
    assert steps == 100
    assert packets >= steps


# --- Commander: uppdrag och failsafe ------------------------------------------
#
# FC:n armar när höjdfiltret är initierat och sensorerna varit friska i 1 s
# (ca 2 s efter första samplet) och begär takeoff efter 1 s på tomgång
# (CONFIG_DRONE_AUTO_MISSION). Höjden står still i testet, så FC:n stannar
# i TAKEOFF, vilket räcker för att testa failsafe i luften.

ROLL_90 = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))


def fly_until_takeoff(fc, sim):
    for _ in range(350):  # 3,5 s sim-tid
        assert_valid_duty(sim.step())
    log = fc.log()
    assert "läge DISARMED -> IDLE" in log, log
    assert "läge IDLE -> TAKEOFF" in log, log


def assert_not_rearmed(fc, sim):
    for _ in range(300):  # 3 s: friska sensorer, uppdraget ska inte arma igen
        assert_valid_duty(sim.step())
    log = fc.log()
    assert "läge FAILSAFE -> DISARMED" in log, log
    assert log.count("-> IDLE") == 1, log


def test_mission_arms_and_takes_off(fc, sim):
    fly_until_takeoff(fc, sim)
    assert "FAILSAFE" not in fc.log()


def test_disarmed_until_sensors_healthy(fc, sim):
    for _ in range(190):  # 1 s init + under 1 s friska: får inte arma
        assert_valid_duty(sim.step())
    assert "-> IDLE" not in fc.log()


# Utan barometer finns ingen höjd: FC:n får aldrig arma.
def test_never_arms_without_baro(fc, sim_without_baro):
    for _ in range(400):
        assert_valid_duty(sim_without_baro.step())
    log = fc.log()
    assert "höjdfilter: väntar på barometer" in log, log
    assert "-> IDLE" not in log, log


# Sim:en tystnar (kraschar/hänger) när drönaren är i luften: FC:n ska
# själv, utan nytt state, skicka duty 0 inom CONFIG_DRONE_SENSOR_TIMEOUT_MS.
def test_failsafe_on_sim_silence(fc, sim):
    fly_until_takeoff(fc, sim)
    t0 = time.monotonic()
    assert sim.bridge.wait_for_motor_duty(2.0), "FC:n skickade inget när sim:en tystnade"
    assert time.monotonic() - t0 >= 0.3, "för tidigt: ska vänta ut timeouten"
    assert sim.bridge.latest_motor_duty() == [0.0] * bridge.NUM_MOTORS
    assert "läge TAKEOFF -> FAILSAFE (sensor-timeout)" in fc.log()
    # Bara ett paket: motorerna är redan av, inget att upprepa.
    assert not sim.bridge.wait_for_motor_duty(1.0)
    assert_not_rearmed(fc, sim)


def test_failsafe_on_sensor_gap(fc, sim):
    fly_until_takeoff(fc, sim)
    assert_valid_duty(sim.step(dt_us=100_000))
    assert "läge TAKEOFF -> FAILSAFE (glapp i sensordata)" in fc.log()
    assert_not_rearmed(fc, sim)


# Trasig data i luften: paketen kastas av drivrutinen, och nästa giltiga
# sample har ett glapp i sim-tid.
def test_failsafe_on_invalid_data_in_flight(fc, sim):
    fly_until_takeoff(fc, sim)
    for _ in range(10):
        sim.send(quat=(math.nan,) * 4)
    assert_valid_duty(sim.step())
    log = fc.log()
    assert "ogiltigt sim-paket kastat" in log
    assert "läge TAKEOFF -> FAILSAFE (glapp i sensordata)" in log, log


# Attityden skattas från IMU:n, så accelerometern måste visa lutningen
# (gravitationen längs kroppens y vid 90° roll). Filtret behöver lite tid
# att följa med eftersom inget gyro visar rotationen.
def test_failsafe_on_tilt(fc, sim):
    fly_until_takeoff(fc, sim)
    for _ in range(150):  # 1,5 s på sidan
        assert_valid_duty(sim.step(quat=ROLL_90, accel=(0.0, 9.81, 0.0)))
    assert "läge TAKEOFF -> FAILSAFE (lutning)" in fc.log()


# Hela fas 1-uppdraget, med FC:ns riktiga regulatorer och höjdfiltret mot
# fake_sim.py (vertikal punktmassa med ARL-robotens massa och
# motorfördröjning), med brusfri barometer. Med brus: se
# test_altitude_filter_during_mission.
def test_mission_flies_against_fake_sim(fc):
    out = subprocess.run([sys.executable, str(SIM_DIR / "fake_sim.py"), "--duration", "20",
                          "--baro-sigma", "0", "--baro-drift", "0"],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    log = fc.log()
    modes = re.findall(r"läge (\w+) -> (\w+)", log)
    assert modes == [("DISARMED", "IDLE"), ("IDLE", "TAKEOFF"), ("TAKEOFF", "HOVER"),
                     ("HOVER", "LAND"), ("LAND", "DISARMED")], modes

    # Höjden i hover (statusloggen 1 Hz: alt=<mätt>/<börvärde> mm), från 1 s
    # efter att HOVER nåtts.
    hover = [(int(a), int(sp)) for a, sp in re.findall(r"HOVER rpy=\S+ \S+ \S+ mrad alt=(-?\d+)/(-?\d+) mm", log)]
    assert len(hover) >= 3, log
    for alt, sp in hover[1:]:
        assert abs(alt - sp) < 50, hover
    assert sp == 1000


# --- Höjdfiltret ----------------------------------------------------------------
#
# Filtret körs på accelerometer + barometer, regleringen flyger på det, och
# det loggar felet mot facit en gång per sekund.

FILTER_RE = re.compile(r"höjdfilter: h=(-?\d+) mm \(facit (-?\d+)\), max fel h (-?\d+) mm, "
                       r"vz (-?\d+) mm/s, accelbias (-?\d+) mm/s², kastade (\d+)")


def test_altitude_filter_waits_without_baro(fc, sim_without_baro):
    for _ in range(150):
        assert_valid_duty(sim_without_baro.step())
    log = fc.log()
    assert "höjdfilter: väntar på barometer" in log, log
    assert not FILTER_RE.search(log)


def test_altitude_filter_tracks_baro(fc, sim):
    for _ in range(300):
        assert_valid_duty(sim.step(pos=(0.0, 0.0, 2.0)))
    lines = FILTER_RE.findall(fc.log())
    assert len(lines) >= 2, fc.log()
    h, truth, *_ = (int(v) for v in lines[-1])
    assert truth == 2000
    assert abs(h - truth) < 20, lines


# NaN och orimligt tryck kastas av drivrutinen och når aldrig filtret.
@pytest.mark.parametrize("pressure", [math.nan, math.inf, 0.0, 1e9], ids=["nan", "inf", "zero", "huge"])
def test_invalid_baro_is_dropped(fc, sim_without_baro, pressure):
    for i in range(150):
        if i % 4 == 0:
            sim_without_baro.send_baro(pressure_pa=pressure)
        assert_valid_duty(sim_without_baro.step())
    log = fc.log()
    assert "ogiltigt barometerpaket kastat" in log, log
    assert "höjdfilter: väntar på barometer" in log
    assert "-> IDLE" not in log


def test_wrong_size_baro_packet_is_ignored(fc, sim):
    sim.bridge._state_sock.sendto(b"\x00" * 7, sim.bridge._baro_addr)
    for _ in range(20):
        assert_valid_duty(sim.step())
    assert "fel paketstorlek 7, förväntade 12" in fc.log()


# Hela uppdraget mot fake_sim.py, med regleringen på höjdfiltret, med och
# utan barometerbrus. Utan brus ska skattningen följa facit på några mm
# genom takeoff, hover och touchdown. Med σ = 0,5 m och drift är gränserna
# ca 4σ av den teoretiska spridningen (σ_h ≈ 12 cm, σ_v ≈ 8 cm/s, se
# fc/src/altitude.hpp), eftersom loggen visar största felet per sekund. Den
# verkliga hover-höjden (facit) ska ligga inom samma gräns från 1 m.
@pytest.mark.parametrize("baro_args, max_h_mm, max_vz_mm_s", [
    (["--baro-sigma", "0", "--baro-drift", "0"], 20, 20),
    ([], 450, 300),
], ids=["noise-free", "noisy"])
def test_altitude_filter_during_mission(fc, baro_args, max_h_mm, max_vz_mm_s):
    out = subprocess.run([sys.executable, str(SIM_DIR / "fake_sim.py"), "--duration", "22", *baro_args],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    log = fc.log()
    modes = re.findall(r"läge (\w+) -> (\w+)", log)
    assert modes == [("DISARMED", "IDLE"), ("IDLE", "TAKEOFF"), ("TAKEOFF", "HOVER"),
                     ("HOVER", "LAND"), ("LAND", "DISARMED")], modes
    lines = [tuple(int(v) for v in m) for m in FILTER_RE.findall(log)]
    assert len(lines) >= 18, log
    # Facit i hover (statusraden och filterraden loggas samma sekund).
    hover_truth = [int(t) for t in re.findall(r"facit (-?\d+)\)[^\n]*\n[^\n]*HOVER", log)]
    assert len(hover_truth) >= 3, log
    for truth in hover_truth[1:]:
        assert abs(truth - 1000) < max_h_mm + 50, hover_truth
    # Första raden kan täcka initieringen (medelvärdet av 1 s barometer).
    for h, truth, max_err_h, max_err_vz, bias, rejected in lines[1:]:
        assert max_err_h < max_h_mm, lines
        assert max_err_vz < max_vz_mm_s, lines
        assert rejected == 0, lines
