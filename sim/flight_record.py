"""Inspelning av en flygning och mätvärden för jämförelser (A/B).

Sim:en (launch_hover_env.py eller fake_sim.py med --record) sparar sitt
facit och FC:ns telemetri (bridge.Telemetry) varje steg, och när körningen
är slut skrivs två filer:

  steps.csv      ett steg per rad: läge, facit, filtrens skattningar, börvärden
  summary.json   metadata (variant, seed, git, argument), händelser och
                 mätvärden per fas

Mätvärdena är statistik över hela fasen, inte max per sekund som
FC-loggen: n, medel, RMS, standardavvikelse, p95 och max (de två sista på
absolutbeloppet). RMS går att jämföra direkt med en teoretisk σ, och p95
är stabilare än max mellan seeds. ab_compare.py jämför sammanfattningarna,
ab_run.py kör hela matrisen (varianter x seeds).

Faser (från FC:ns läge i telemetrin):
  hover     HOVER, utom första settle_s efter varje inträde
  offboard  OFFBOARD
  brake     de första brake_s i HOVER efter OFFBOARD (inbromsningen)
  estimation  allt medan motorerna är armerade och filtret initierat

Höjdfelet i hover är verklig höjd minus börvärdet. Börvärdet ligger i
skattningens ram (markhöjden vid arm + 1 m), så felet tar med både
skattningsfelet och regleringen: det är hur högt drönaren faktiskt flyger
jämfört med vad den tror.

Inga Isaac-beroenden.
"""

import csv
import datetime
import json
import math
import pathlib
import subprocess
import sys

import bridge

REPO_DIR = pathlib.Path(__file__).resolve().parents[1]

SETTLE_S = 1.0  # bortse från insvängningen efter varje inträde i HOVER
BRAKE_S = 3.0  # inbromsningen efter OFFBOARD
DONE_AFTER_S = 1.0  # så länge disarmad (eller failsafe) innan körningen räknas som klar


def quat_to_euler(q_xyzw) -> tuple[float, float, float]:
    """Kvaternion (x, y, z, w) -> roll, pitch, yaw (ZYX), som state.hpp."""
    x, y, z, w = q_xyzw
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def stats(values) -> dict | None:
    """Medel, RMS och std på de signerade värdena, p95 och max på |värde|."""
    v = [x for x in values if math.isfinite(x)]
    if not v:
        return None
    n = len(v)
    mean = sum(v) / n
    rms = math.sqrt(sum(x * x for x in v) / n)
    std = math.sqrt(max(rms * rms - mean * mean, 0.0))
    a = sorted(abs(x) for x in v)
    p95 = a[max(math.ceil(0.95 * n) - 1, 0)]
    return {"n": n, "mean": mean, "rms": rms, "std": std, "p95": p95, "max": a[-1]}


# --- Mätvärden ----------------------------------------------------------------


def _segments(rows, mode):
    """Index för sammanhängande körningar i ett läge: [(start, slut), ...]."""
    out, start = [], None
    for i, r in enumerate(rows):
        if r["mode"] == mode and start is None:
            start = i
        elif r["mode"] != mode and start is not None:
            out.append((start, i))
            start = None
    if start is not None:
        out.append((start, len(rows)))
    return out


def _speed_xy(r) -> float:
    return math.hypot(r["vel"][0], r["vel"][1])


def _tilt(r) -> float:
    return max(abs(r["rpy"][0]), abs(r["rpy"][1]))


def summarize(rows: list[dict], settle_s: float = SETTLE_S, brake_s: float = BRAKE_S) -> dict:
    """Händelser och mätvärden för en flygning. rows: se FlightRecorder.rows()."""
    summary: dict = {"steps": len(rows)}
    if not rows:
        summary["complete"] = False
        return summary

    # Händelser: första gången varje läge nås, och lägessekvensen.
    events: dict = {}
    modes = []
    for r in rows:
        if not modes or modes[-1] != r["mode"]:
            modes.append(r["mode"])
            events.setdefault(r["mode"].lower() + "_s", r["t"])
        if r["armed"] and "arm_s" not in events:
            events["arm_s"] = r["t"]
    events.pop("disarmed_s", None)
    disarm = [r["t"] for r in rows if r["mode"] == "DISARMED" and "arm_s" in events and r["t"] > events["arm_s"]]
    if disarm:
        events["disarm_s"] = disarm[0]
    failsafe = "FAILSAFE" in modes
    summary["events"] = events
    summary["modes"] = modes
    summary["failsafe"] = failsafe
    summary["fault"] = max(r["fault"] for r in rows)
    summary["complete"] = (not failsafe) and "LAND" in modes and modes[-1] == "DISARMED"
    summary["flags"] = {
        "attitude_gt": bool(rows[-1]["flags"] & bridge.FLAG_ATTITUDE_GT),
        "altitude_gt": bool(rows[-1]["flags"] & bridge.FLAG_ALTITUDE_GT),
    }

    armed = [r for r in rows if r["armed"]]
    summary["flight"] = {
        "duration_s": len(armed) * _dt(rows),
        "max_tilt": max((_tilt(r) for r in armed), default=0.0),
        "max_alt": max((r["pos"][2] for r in armed), default=0.0),
    }

    # HOVER, utan insvängningen efter varje inträde.
    hover = [r for a, b in _segments(rows, "HOVER") for r in rows[a:b] if r["t"] - rows[a]["t"] >= settle_s]
    if hover:
        summary["hover"] = {
            "duration_s": len(hover) * _dt(rows),
            "alt_err": stats(r["pos"][2] - r["alt_sp"] for r in hover),
            "speed_xy": stats(_speed_xy(r) for r in hover),
            "tilt": stats(_tilt(r) for r in hover),
        }

    # OFFBOARD: följning av hastighetsbörvärdet.
    segs = _segments(rows, "OFFBOARD")
    off = [r for a, b in segs for r in rows[a:b]]
    if off:
        overshoot = None
        moving = [r for r in off if math.hypot(*r["vsp"]) > 0.05]
        if moving:
            overshoot = max(
                (r["vel"][0] * r["vsp"][0] + r["vel"][1] * r["vsp"][1]) / math.hypot(*r["vsp"]) ** 2 - 1.0
                for r in moving
            )
        summary["offboard"] = {
            "duration_s": len(off) * _dt(rows),
            "vel_err": stats(math.hypot(r["vel"][0] - r["vsp"][0], r["vel"][1] - r["vsp"][1]) for r in off),
            "overshoot": overshoot,
            "alt_err": stats(r["pos"][2] - r["alt_sp"] for r in off),
            "yaw_err": stats(wrap_pi(r["rpy"][2] - r["yaw_sp"]) for r in off),
            "tilt": stats(_tilt(r) for r in off),
        }

        # Inbromsningen: hastighet bakåt längs det senaste börvärdets riktning
        # (överslängen åt fel håll när paketen slutar).
        a, b = segs[-1]
        last = next((r["vsp"] for r in reversed(rows[a:b]) if math.hypot(*r["vsp"]) > 0.05), None)
        after = (
            [r for r in rows[b:] if r["mode"] == "HOVER" and r["t"] - rows[b]["t"] < brake_s] if b < len(rows) else []
        )
        if last is not None and after:
            n = math.hypot(*last)
            along = [(r["vel"][0] * last[0] + r["vel"][1] * last[1]) / n for r in after]
            summary["brake"] = {"reverse_speed": max(0.0, -min(along)), "speed_xy": stats(_speed_xy(r) for r in after)}

    # Skattningsfelet mot facit, medan motorerna är armerade.
    att = [r for r in armed if math.isfinite(r["f_rpy"][0])]
    alt = [r for r in armed if math.isfinite(r["f_alt"])]
    summary["estimation"] = {
        "att_err": stats(max(abs(r["f_rpy"][0] - r["rpy"][0]), abs(r["f_rpy"][1] - r["rpy"][1])) for r in att),
        "yaw_err": stats(wrap_pi(r["f_rpy"][2] - r["rpy"][2]) for r in att),
        "alt_err": stats(r["f_alt"] - r["pos"][2] for r in alt),
        "vz_err": stats(r["f_vz"] - r["vel"][2] for r in alt),
    }
    return summary


def _dt(rows) -> float:
    return (rows[-1]["t"] - rows[0]["t"]) / (len(rows) - 1) if len(rows) > 1 else 0.0


# --- Inspelning ---------------------------------------------------------------

CSV_COLUMNS = [
    "t",
    "mode",
    "armed",
    "flags",
    "fault",
    "x",
    "y",
    "z",
    "vx",
    "vy",
    "vz",
    "roll",
    "pitch",
    "yaw",
    "f_roll",
    "f_pitch",
    "f_yaw",
    "f_alt",
    "f_vz",
    "alt_sp",
    "vx_sp",
    "vy_sp",
    "yaw_sp",
    "thrust",
    "climb_sp",
]


class FlightRecorder:
    """Samlar facit och telemetri per steg, och skriver ut dem när körningen är slut.

    Stegen paras ihop på sim-tiden: FC:n skickar telemetrin för steget med
    samma tidsstämpel som state-paketet den svarar på.
    """

    def __init__(self, out_dir, meta: dict):
        self.out_dir = pathlib.Path(out_dir)
        self.meta = dict(meta)
        self._truth: dict[int, tuple] = {}
        self._telem: dict[int, bridge.Telemetry] = {}
        self._was_armed = False
        self._idle_since_us: int | None = None

    def add_truth(self, timestamp_us: int, pos, vel, quat_xyzw):
        self._truth[timestamp_us] = (tuple(pos), tuple(vel), quat_to_euler(quat_xyzw))

    def add_telemetry(self, packets):
        for p in packets:
            self._telem[p.timestamp_us] = p
            armed = bool(p.flags & bridge.FLAG_ARMED)
            self._was_armed |= armed
            if armed or p.mode not in ("DISARMED", "FAILSAFE"):
                self._idle_since_us = None
            elif self._idle_since_us is None:
                self._idle_since_us = p.timestamp_us

    def done(self) -> bool:
        """Uppdraget är slut: disarmad (eller i failsafe) i DONE_AFTER_S efter att ha flugit."""
        if not self._was_armed or self._idle_since_us is None or not self._telem:
            return False
        latest = max(self._telem)
        return latest - self._idle_since_us >= DONE_AFTER_S * 1e6

    def rows(self) -> list[dict]:
        out = []
        for t_us in sorted(self._telem.keys() & self._truth.keys()):
            p = self._telem[t_us]
            pos, vel, rpy = self._truth[t_us]
            out.append(
                {
                    "t": t_us * 1e-6,
                    "mode": p.mode,
                    "armed": bool(p.flags & bridge.FLAG_ARMED),
                    "flags": p.flags,
                    "fault": p.fault,
                    "pos": pos,
                    "vel": vel,
                    "rpy": rpy,
                    "f_rpy": p.filter_rpy,
                    "f_alt": p.filter_altitude_m,
                    "f_vz": p.filter_climb_rate_m_s,
                    "alt_sp": p.altitude_setpoint_m,
                    "vsp": p.velocity_setpoint_xy,
                    "yaw_sp": p.yaw_setpoint_rad,
                    "thrust": p.thrust_n,
                    "climb_sp": p.climb_setpoint_m_s,
                }
            )
        return out

    def finish(self) -> dict:
        """Skriv steps.csv och summary.json. Returnerar sammanfattningen."""
        rows = self.rows()
        summary = summarize(rows)
        meta = dict(self.meta)
        if not meta.get("label"):
            meta["label"] = default_label(summary.get("flags"))
        meta["truth_steps"] = len(self._truth)
        meta["telemetry_steps"] = len(self._telem)
        summary = {"meta": meta, **summary}

        self.out_dir.mkdir(parents=True, exist_ok=True)
        with open(self.out_dir / "steps.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(CSV_COLUMNS)
            for r in rows:
                w.writerow(
                    [
                        f"{r['t']:.3f}",
                        r["mode"],
                        int(r["armed"]),
                        r["flags"],
                        r["fault"],
                        *(
                            f"{v:.5g}"
                            for v in (
                                *r["pos"],
                                *r["vel"],
                                *r["rpy"],
                                *r["f_rpy"],
                                r["f_alt"],
                                r["f_vz"],
                                r["alt_sp"],
                                *r["vsp"],
                                r["yaw_sp"],
                                r["thrust"],
                                r["climb_sp"],
                            )
                        ),
                    ]
                )
        (self.out_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
        return summary


def default_label(flags: dict | None) -> str:
    """Variantens namn från vad regleringen flög på."""
    if not flags:
        return "okänd"
    if flags["attitude_gt"] and flags["altitude_gt"]:
        return "facit"
    if flags["attitude_gt"]:
        return "facit_attityd"
    if flags["altitude_gt"]:
        return "facit_hojd"
    return "filter"


# --- Gemensamt för sim:arna ------------------------------------------------------


def add_args(parser):
    g = parser.add_argument_group("inspelning (A/B)")
    g.add_argument("--seed", type=int, default=1, help="seed för barometerns brus och drift")
    g.add_argument("--record", metavar="KATALOG", help="spela in körningen: steps.csv och summary.json")
    g.add_argument("--label", default="", help="variantens namn i inspelningen (standard: från FC:ns flaggor)")
    g.add_argument(
        "--stop-when-done",
        action="store_true",
        help="avsluta när uppdraget är slut (disarmad efter flygning, eller failsafe)",
    )


def git_info() -> dict:
    def run(*cmd):
        return subprocess.run(
            ["git", "-C", str(REPO_DIR), *cmd], capture_output=True, text=True, timeout=5
        ).stdout.strip()

    try:
        return {"rev": run("rev-parse", "--short", "HEAD"), "dirty": bool(run("status", "--porcelain"))}
    except (OSError, subprocess.SubprocessError):
        return {}


def make_meta(args, sim_name: str) -> dict:
    return {
        "label": args.label,
        "seed": args.seed,
        "sim": sim_name,
        "argv": sys.argv[1:],
        "git": git_info(),
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
    }


class Session:
    """Telemetri, inspelning och (valfritt) skriptad planerare för en sim-körning.

    Sim:en anropar step() efter lockstep-väntan i varje steg, och
    offboard_setpoint() före state-paketet.
    """

    def __init__(self, args, sim_name: str, offboard_script: "bridge.OffboardScript | None" = None):
        self.recorder = FlightRecorder(args.record, make_meta(args, sim_name)) if args.record else None
        self.script = offboard_script
        self.stop_when_done = args.stop_when_done
        need = self.recorder or self.script or self.stop_when_done
        self.telemetry = bridge.TelemetryReceiver() if need else None
        self._done_tracker = self.recorder or FlightRecorder("", {})

    def offboard_setpoint(self, timestamp_us: int):
        if self.script is None:
            return None
        mode = self.telemetry.latest.mode if self.telemetry and self.telemetry.latest else None
        return self.script.setpoint(timestamp_us, mode)

    def step(self, timestamp_us: int, pos, vel, quat_xyzw) -> bool:
        """Spela in steget. True om sim:en ska avsluta (--stop-when-done)."""
        if self.telemetry is None:
            return False
        packets = self.telemetry.drain()
        self._done_tracker.add_telemetry(packets)
        if self.recorder:
            self.recorder.add_truth(timestamp_us, pos, vel, quat_xyzw)
        return self.stop_when_done and self._done_tracker.done()

    def finish(self):
        if self.recorder:
            s = self.recorder.finish()
            print(
                f"[record] {s['meta']['label']} seed {s['meta']['seed']}: {s.get('steps', 0)} steg, "
                f"{'klart' if s.get('complete') else 'INTE klart'} -> {self.recorder.out_dir}",
                flush=True,
            )
        if self.telemetry:
            self.telemetry.close()
