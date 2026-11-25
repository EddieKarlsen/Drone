"""Enhetstester för inspelningen (flight_record.py), jämförelsen (ab_compare.py)
och körskriptets argument (ab_run.py). Ingen FC och inget Isaac behövs.
"""

import argparse
import json
import math

import ab_run
import pytest

import ab_compare
import bridge
import flight_record as fr

DT = 0.01


# --- Statistik -------------------------------------------------------------------


def test_stats():
    s = fr.stats([1.0, -1.0, 1.0, -1.0])
    assert s["n"] == 4
    assert s["mean"] == 0.0
    assert s["rms"] == pytest.approx(1.0)
    assert s["std"] == pytest.approx(1.0)
    assert s["max"] == 1.0

    s = fr.stats([2.0] * 10)
    assert (s["mean"], s["rms"], s["std"]) == pytest.approx((2.0, 2.0, 0.0))


def test_stats_p95_and_max_use_magnitude():
    s = fr.stats([-float(i) for i in range(1, 101)])
    assert s["p95"] == 95.0
    assert s["max"] == 100.0
    assert s["mean"] == pytest.approx(-50.5)


def test_stats_skips_non_finite():
    assert fr.stats([]) is None
    assert fr.stats([math.nan, math.inf]) is None
    assert fr.stats([1.0, math.nan])["n"] == 1


def test_quat_to_euler():
    half = math.radians(30) / 2
    assert fr.quat_to_euler((math.sin(half), 0.0, 0.0, math.cos(half))) == pytest.approx((math.radians(30), 0, 0))
    assert fr.quat_to_euler((0.0, 0.0, math.sin(half), math.cos(half))) == pytest.approx((0, 0, math.radians(30)))


# --- Mätvärden på en syntetisk flygning ---------------------------------------------
#
# DISARMED 1 s, IDLE 1 s, TAKEOFF 2 s, HOVER 3 s, OFFBOARD 4 s, HOVER 3 s,
# LAND 2 s, DISARMED 1 s. I hover gungar höjden ±0,2 m (sinus) runt 1 m och
# ligger 0,1 m för högt. I OFFBOARD är börvärdet 0,5 m/s i x och drönaren
# flyger 0,7 m/s mitt i (40 % översläng), och i inbromsningen −0,3 m/s.
# Filtret skattar roll 0,01 rad fel och höjden 0,05 m för lågt.

SCHEDULE = [
    ("DISARMED", 1.0),
    ("IDLE", 1.0),
    ("TAKEOFF", 2.0),
    ("HOVER", 3.0),
    ("OFFBOARD", 4.0),
    ("HOVER", 3.0),
    ("LAND", 2.0),
    ("DISARMED", 1.0),
]


def synthetic_rows(flags=0):
    rows, t = [], 0.0
    offboard_done = False
    for mode, duration in SCHEDULE:
        start = t
        while t < start + duration - 1e-9:
            tau = t - start
            armed = mode not in ("DISARMED",)
            z, vx, vsp = 0.0, 0.0, (0.0, 0.0)
            if mode in ("HOVER", "OFFBOARD"):
                z = 1.1 + 0.2 * math.sin(2 * math.pi * tau)
            if mode == "OFFBOARD":
                vsp = (0.5, 0.0)
                vx = 0.7 if 1.0 <= tau < 2.0 else 0.5
            if mode == "HOVER" and offboard_done and tau < 1.0:
                vx = -0.3
            rows.append(
                {
                    "t": round(t, 6),
                    "mode": mode,
                    "armed": armed,
                    "flags": flags | (bridge.FLAG_ARMED if armed else 0),
                    "fault": 0,
                    "pos": (0.0, 0.0, z),
                    "vel": (vx, 0.0, 0.0),
                    "rpy": (0.0, 0.0, 0.0),
                    "f_rpy": (0.01, 0.0, 0.0),
                    "f_alt": z - 0.05,
                    "f_vz": 0.0,
                    "alt_sp": 1.0,
                    "vsp": vsp,
                    "yaw_sp": 0.0,
                    "thrust": 12.0,
                    "climb_sp": 0.0,
                }
            )
            t += DT
        offboard_done |= mode == "OFFBOARD"
    return rows


@pytest.fixture(scope="module")
def summary():
    return fr.summarize(synthetic_rows())


def test_summary_events(summary):
    assert summary["modes"] == ["DISARMED", "IDLE", "TAKEOFF", "HOVER", "OFFBOARD", "HOVER", "LAND", "DISARMED"]
    ev = summary["events"]
    assert ev["arm_s"] == pytest.approx(1.0)
    assert ev["takeoff_s"] == pytest.approx(2.0)
    assert ev["hover_s"] == pytest.approx(4.0)
    assert ev["offboard_s"] == pytest.approx(7.0)
    assert ev["land_s"] == pytest.approx(14.0)
    assert ev["disarm_s"] == pytest.approx(16.0)
    assert summary["complete"]
    assert not summary["failsafe"]
    assert summary["flags"] == {"attitude_gt": False, "altitude_gt": False}


# Höjdfelet 0,1 + 0,2·sin: medel 0,1, std 0,2/√2, RMS √(0,1² + 0,02).
def test_summary_hover(summary):
    h = summary["hover"]
    assert h["duration_s"] == pytest.approx(4.0, abs=0.02)  # 2 x (3 s − 1 s insvängning)
    assert h["alt_err"]["mean"] == pytest.approx(0.1, abs=1e-3)
    assert h["alt_err"]["std"] == pytest.approx(0.2 / math.sqrt(2), rel=1e-2)
    assert h["alt_err"]["rms"] == pytest.approx(math.sqrt(0.01 + 0.02), rel=1e-2)
    assert h["alt_err"]["max"] == pytest.approx(0.3, abs=1e-3)


def test_summary_offboard_and_brake(summary):
    o = summary["offboard"]
    assert o["overshoot"] == pytest.approx(0.4)
    assert o["vel_err"]["max"] == pytest.approx(0.2)
    assert o["vel_err"]["rms"] == pytest.approx(0.2 / 2, rel=1e-2)  # 0,2 i en fjärdedel av tiden
    assert summary["brake"]["reverse_speed"] == pytest.approx(0.3)


def test_summary_estimation(summary):
    e = summary["estimation"]
    assert e["att_err"]["rms"] == pytest.approx(0.01)
    assert e["alt_err"]["mean"] == pytest.approx(-0.05)
    assert e["vz_err"]["rms"] == pytest.approx(0.0)


def test_summary_failsafe_is_not_complete():
    rows = synthetic_rows()
    for r in rows[1500:]:
        r["mode"], r["fault"] = "FAILSAFE", 4
    s = fr.summarize(rows)
    assert s["failsafe"]
    assert not s["complete"]
    assert s["fault"] == 4


def test_summary_empty():
    assert fr.summarize([]) == {"steps": 0, "complete": False}


# --- Inspelningen ----------------------------------------------------------------


def telemetry(t_us, mode, armed, flags=0, alt=1.0):
    return bridge.Telemetry(
        t_us,
        mode,
        flags | (bridge.FLAG_ARMED if armed else 0),
        0,
        (0.0, 0.0, 0.0),
        alt,
        0.0,
        1.0,
        (0.0, 0.0),
        0.0,
        12.0,
        0.0,
    )


def test_recorder_done_after_flight():
    rec = fr.FlightRecorder("", {})
    rec.add_telemetry([telemetry(t, "DISARMED", False) for t in range(0, 2_000_000, 10_000)])
    assert not rec.done(), "aldrig armad: inte klar"
    rec.add_telemetry([telemetry(t, "HOVER", True) for t in range(2_000_000, 5_000_000, 10_000)])
    assert not rec.done()
    rec.add_telemetry([telemetry(t, "DISARMED", False) for t in range(5_000_000, 5_900_000, 10_000)])
    assert not rec.done(), "för kort tid disarmad"
    rec.add_telemetry([telemetry(t, "DISARMED", False) for t in range(5_900_000, 6_100_000, 10_000)])
    assert rec.done()


def test_recorder_done_on_failsafe():
    rec = fr.FlightRecorder("", {})
    rec.add_telemetry([telemetry(t, "TAKEOFF", True) for t in range(0, 1_000_000, 10_000)])
    rec.add_telemetry([telemetry(t, "FAILSAFE", False) for t in range(1_000_000, 2_100_000, 10_000)])
    assert rec.done()


def test_recorder_writes_files_and_pairs_steps(tmp_path):
    rec = fr.FlightRecorder(tmp_path / "run", {"label": "", "seed": 4})
    for k in range(300):
        t_us = k * 10_000
        mode, armed = ("DISARMED", False) if k < 100 else ("HOVER", True)
        rec.add_truth(t_us, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        if k != 150:  # ett tappat telemetripaket: steget hoppas över
            rec.add_telemetry([telemetry(t_us, mode, armed, bridge.FLAG_ATTITUDE_GT, alt=1.02)])
    s = rec.finish()
    assert s["steps"] == 299
    assert s["meta"]["label"] == "facit_attityd"
    assert s["meta"]["seed"] == 4
    assert s["meta"]["truth_steps"] == 300 and s["meta"]["telemetry_steps"] == 299
    assert s["estimation"]["alt_err"]["mean"] == pytest.approx(0.02, abs=1e-6)
    assert json.loads((tmp_path / "run" / "summary.json").read_text()) == s
    lines = (tmp_path / "run" / "steps.csv").read_text().splitlines()
    assert lines[0].split(",") == fr.CSV_COLUMNS
    assert len(lines) == 300


@pytest.mark.parametrize(
    "flags, label",
    [
        ({"attitude_gt": True, "altitude_gt": True}, "facit"),
        ({"attitude_gt": True, "altitude_gt": False}, "facit_attityd"),
        ({"attitude_gt": False, "altitude_gt": True}, "facit_hojd"),
        ({"attitude_gt": False, "altitude_gt": False}, "filter"),
        (None, "okänd"),
    ],
)
def test_default_label(flags, label):
    assert fr.default_label(flags) == label


# --- Jämförelsen ---------------------------------------------------------------------


def fake_summary(label, seed, hover_rms, overshoot=None):
    s = {
        "meta": {"label": label, "seed": seed, "sim": "test"},
        "complete": True,
        "failsafe": False,
        "hover": {"alt_err": {"rms": hover_rms}},
    }
    if overshoot is not None:
        s["offboard"] = {"overshoot": overshoot}
    return s


def write_runs(root, runs):
    for s in runs:
        d = root / s["meta"]["label"] / f"seed_{s['meta']['seed']}"
        d.mkdir(parents=True)
        (d / "summary.json").write_text(json.dumps(s))


def test_compare_loads_by_label_and_seed(tmp_path):
    write_runs(tmp_path, [fake_summary("a", 1, 0.1), fake_summary("a", 2, 0.2), fake_summary("b", 1, 0.3)])
    runs = ab_compare.load([tmp_path])
    assert sorted(runs) == ["a", "b"]
    assert sorted(runs["a"]) == [1, 2]


# Skillnaden mellan varianterna är liten (+10 mm) men lika för varje seed,
# medan seedsen sinsemellan skiljer sig mycket (100–500 mm). Parat syns den.
def test_paired_difference_removes_seed_spread():
    base = {seed: fake_summary("a", seed, 0.1 * seed) for seed in range(1, 6)}
    other = {seed: fake_summary("b", seed, 0.1 * seed + 0.01 + 0.001 * (seed % 2)) for seed in range(1, 6)}
    mean, half, n = ab_compare.paired(base, other, "hover.alt_err.rms")
    assert n == 5
    assert mean == pytest.approx(0.0106)  # tre udda seeds av fem
    assert half < 0.002
    assert abs(mean) > half


def test_paired_uses_common_seeds_only():
    base = {1: fake_summary("a", 1, 0.1), 2: fake_summary("a", 2, 0.1)}
    other = {2: fake_summary("b", 2, 0.3), 3: fake_summary("b", 3, 9.0)}
    assert ab_compare.paired(base, other, "hover.alt_err.rms") == (pytest.approx(0.2), None, 1)
    assert ab_compare.paired(base, other, "offboard.overshoot") == (None, None, 0)


def test_report(tmp_path):
    write_runs(
        tmp_path,
        [fake_summary("filter", s, 0.2 + 0.01 * s, 0.45) for s in (1, 2, 3)]
        + [fake_summary("facit", s, 0.01 * s, 0.40) for s in (1, 2, 3)],
    )
    text = ab_compare.report(ab_compare.load([tmp_path]), ref="facit")
    assert "| facit | 1,2,3 | 3/3 | 0 | test |" in text
    assert "## Parade differenser mot facit" in text
    row = next(
        line for line in text.splitlines() if line.startswith("| hover: höjdfel RMS") and "±" in line and "(n=" in line
    )
    assert "+200 ± 0* (n=3)" in row
    assert "| offboard: översläng | % |" in text
    assert "fart bakåt" not in text, "mätvärden som saknas i alla varianter visas inte"


def test_lookup():
    s = {"a": {"b": {"c": 1.5}}, "x": None, "n": math.nan}
    assert ab_compare.lookup(s, "a.b.c") == 1.5
    assert ab_compare.lookup(s, "a.b.d") is None
    assert ab_compare.lookup(s, "x.y") is None
    assert ab_compare.lookup(s, "n") is None


# --- Körskriptet ----------------------------------------------------------------------


def test_parse_seeds():
    assert ab_run.parse_seeds("1-3") == [1, 2, 3]
    assert ab_run.parse_seeds("1,4,9") == [1, 4, 9]
    assert ab_run.parse_seeds("2-3,7") == [2, 3, 7]


def test_parse_variant():
    assert ab_run.parse_variant("a=/tmp/fc.exe") == ("a", "/tmp/fc.exe", [])
    assert ab_run.parse_variant("b=/tmp/fc.exe --baro-sigma 0.1") == ("b", "/tmp/fc.exe", ["--baro-sigma", "0.1"])
    with pytest.raises(argparse.ArgumentTypeError):
        ab_run.parse_variant("/tmp/fc.exe")
