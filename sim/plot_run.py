"""Plot a recorded flight (steps.csv from flight_record.py).

One run: truth, filter estimate and setpoint per signal, stacked on a shared
time axis, with the FC's flight modes shaded in the background.

    ~/ISAC/.venv/bin/python3 sim/plot_run.py runs/ab/diag/filter/seed_1
    ~/ISAC/.venv/bin/python3 sim/plot_run.py runs/ab/diag/filter/seed_1 --show
    ~/ISAC/.venv/bin/python3 sim/plot_run.py RUN --t0 8 --t1 20 -o /tmp/zoom.png

Several runs with --compare: the true (flown) signals of each run overlaid,
aligned on a common event, for A/B comparisons:

    ~/ISAC/.venv/bin/python3 sim/plot_run.py --compare \
        runs/ab/diag/facit/seed_1 runs/ab/diag/filter/seed_1 --align offboard

A run directory may be given as the directory or as its steps.csv. Without
-o, the figure is written next to the run (plot.png) or, for --compare, to
the current directory (compare.png). Needs matplotlib (in the Isaac venv).
"""

import argparse
import csv
import json
import math
import pathlib

# Categorical slots from the reference palette, in fixed order.
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TRUTH, ESTIMATE, SETPOINT = SERIES[0], SERIES[1], SERIES[2]
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e6e6e6"
MODE_SHADES = ["#f4f4f4", "#e9e9e9"]  # alternating background bands for modes

DEG = 180.0 / math.pi

# (title, unit, scale, truth column, estimate column, setpoint column)
PANELS = [
    ("Altitude", "m", 1.0, "z", "f_alt", "alt_sp"),
    ("Climb rate vz", "m/s", 1.0, "vz", "f_vz", "climb_sp"),
    ("Velocity vx (world)", "m/s", 1.0, "vx", None, "vx_sp"),
    ("Velocity vy (world)", "m/s", 1.0, "vy", None, "vy_sp"),
    ("Roll", "deg", DEG, "roll", "f_roll", None),
    ("Pitch", "deg", DEG, "pitch", "f_pitch", None),
    ("Yaw", "deg", DEG, "yaw", "f_yaw", "yaw_sp"),
    ("Thrust", "N", 1.0, None, None, "thrust"),
]

ALIGN_EVENTS = {"none": None, "arm": "arm_s", "takeoff": "takeoff_s", "hover": "hover_s", "offboard": "offboard_s"}


def run_dir(path: str) -> pathlib.Path:
    p = pathlib.Path(path)
    return p.parent if p.name == "steps.csv" else p


def load_steps(directory: pathlib.Path) -> dict[str, list]:
    """steps.csv as columns. Numbers become floats (nan stays nan), mode stays text."""
    with open(directory / "steps.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f"{directory / 'steps.csv'}: no steps")
    cols: dict[str, list] = {}
    for key in rows[0]:
        if key == "mode":
            cols[key] = [r[key] for r in rows]
        else:
            cols[key] = [float(r[key]) for r in rows]
    return cols


def load_summary(directory: pathlib.Path) -> dict:
    path = directory / "summary.json"
    return json.loads(path.read_text()) if path.exists() else {}


def mode_spans(t: list[float], modes: list[str]) -> list[tuple[float, float, str]]:
    """Contiguous (start, end, mode) spans."""
    spans, start = [], 0
    for i in range(1, len(modes) + 1):
        if i == len(modes) or modes[i] != modes[start]:
            end = t[i] if i < len(t) else t[-1]
            spans.append((t[start], end, modes[start]))
            start = i
    return spans


def run_label(directory: pathlib.Path, summary: dict) -> str:
    meta = summary.get("meta", {})
    label = meta.get("label") or directory.parent.name
    seed = meta.get("seed")
    return f"{label} (seed {seed})" if seed is not None else label


def window(t, t0, t1):
    lo = 0 if t0 is None else next((i for i, x in enumerate(t) if x >= t0), len(t))
    hi = len(t) if t1 is None else next((i for i, x in enumerate(t) if x > t1), len(t))
    return slice(lo, hi)


def scaled(values, scale):
    return [v * scale for v in values]


def style_axis(ax, title, unit):
    ax.set_title(f"{title} [{unit}]", loc="left", fontsize=9, color=TEXT, pad=3)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(TEXT_2)
    ax.tick_params(colors=TEXT_2, labelsize=8)


def shade_modes(axes, spans, label_axis):
    for k, (a, b, mode) in enumerate(spans):
        for ax in axes:
            ax.axvspan(a, b, color=MODE_SHADES[k % 2], linewidth=0, zorder=0)
        if b - a > 0.0:
            label_axis.annotate(
                mode,
                xy=((a + b) / 2, 1.0),
                xycoords=("data", "axes fraction"),
                xytext=(0, 4 + 10 * (k % 2)),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=7,
                color=TEXT_2,
                annotation_clip=True,
            )


def plot_single(directory: pathlib.Path, t0, t1):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    cols = load_steps(directory)
    summary = load_summary(directory)
    sl = window(cols["t"], t0, t1)
    t = cols["t"][sl]
    if not t:
        raise SystemExit("no steps in the selected time window")

    fig, axes = plt.subplots(len(PANELS), 1, sharex=True, figsize=(11, 1.55 * len(PANELS) + 1.2))
    for ax, (title, unit, scale, truth, est, sp) in zip(axes, PANELS, strict=True):
        style_axis(ax, title, unit)
        if sp:
            ax.plot(t, scaled(cols[sp][sl], scale), color=SETPOINT, lw=1.5, ls=(0, (4, 2)), zorder=2)
        if est:
            ax.plot(t, scaled(cols[est][sl], scale), color=ESTIMATE, lw=1.5, zorder=3)
        if truth:
            ax.plot(t, scaled(cols[truth][sl], scale), color=TRUTH, lw=1.5, zorder=4)
    shade_modes(axes, mode_spans(t, cols["mode"][sl]), axes[0])
    axes[-1].set_xlabel("sim time [s]", color=TEXT_2, fontsize=9)

    handles = [
        Line2D([], [], color=TRUTH, lw=2),
        Line2D([], [], color=ESTIMATE, lw=2),
        Line2D([], [], color=SETPOINT, lw=2, ls=(0, (4, 2))),
    ]
    fig.legend(
        handles,
        ["truth (sim)", "estimate (FC filter)", "setpoint / command (FC)"],
        loc="upper right",
        ncol=3,
        frameon=False,
        fontsize=9,
    )
    fig.suptitle(run_label(directory, summary), x=0.01, ha="left", fontsize=12, color=TEXT)
    fig.text(0.01, 0.965, describe(summary), fontsize=8, color=TEXT_2, va="top")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    return fig


def describe(summary: dict) -> str:
    """One line with the headline metrics from summary.json."""
    parts = []
    if "complete" in summary:
        parts.append("complete" if summary["complete"] else "NOT complete")
    if summary.get("failsafe"):
        parts.append(f"FAILSAFE (fault {summary.get('fault')})")
    off = summary.get("offboard")
    if off and off.get("overshoot") is not None:
        parts.append(f"overshoot {100 * off['overshoot']:.0f} %")
    hover = summary.get("hover")
    if hover and hover.get("alt_err"):
        parts.append(f"hover alt err RMS {1000 * hover['alt_err']['rms']:.0f} mm")
    est = summary.get("estimation", {})
    if est.get("att_err"):
        parts.append(f"roll/pitch est err RMS {1000 * est['att_err']['rms']:.1f} mrad")
    git = summary.get("meta", {}).get("git", {})
    if git.get("rev"):
        parts.append(f"git {git['rev']}{' (dirty)' if git.get('dirty') else ''}")
    return "  ·  ".join(parts)


def plot_compare(directories: list[pathlib.Path], align: str, t0, t1):
    import matplotlib.pyplot as plt

    if len(directories) > len(SERIES):
        raise SystemExit(f"at most {len(SERIES)} runs in one comparison")
    panels = [p for p in PANELS if p[3] or p[0] == "Thrust"]
    fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(11, 1.55 * len(panels) + 1.0))
    for ax, (title, unit, *_) in zip(axes, panels, strict=True):
        style_axis(ax, title, unit)

    event = ALIGN_EVENTS[align]
    for color, directory in zip(SERIES, directories, strict=False):
        cols = load_steps(directory)
        summary = load_summary(directory)
        offset = summary.get("events", {}).get(event, 0.0) if event else 0.0
        if event and event not in summary.get("events", {}):
            print(f"warning: {directory}: no {event} event, not aligned")
        t_all = [x - offset for x in cols["t"]]
        sl = window(t_all, t0, t1)
        t = t_all[sl]
        for ax, (_title, _unit, scale, truth, _est, sp) in zip(axes, panels, strict=True):
            ax.plot(t, scaled(cols[truth or sp][sl], scale), color=color, lw=1.5, label=run_label(directory, summary))

    axes[-1].set_xlabel(f"time from {align} [s]" if event else "sim time [s]", color=TEXT_2, fontsize=9)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncol=min(len(labels), 4), frameon=False, fontsize=9)
    fig.suptitle("Flown signals (truth), thrust as commanded", x=0.01, ha="left", fontsize=12, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("runs", nargs="+", help="run directories (or their steps.csv)")
    ap.add_argument("--compare", action="store_true", help="overlay several runs instead of one figure per run")
    ap.add_argument("--align", choices=ALIGN_EVENTS, default="arm", help="event to align --compare on")
    ap.add_argument("--t0", type=float, help="start of time window [s]")
    ap.add_argument("--t1", type=float, help="end of time window [s]")
    ap.add_argument("-o", "--output", help="output image (only with one run or --compare)")
    ap.add_argument("--show", action="store_true", help="open a window instead of saving")
    args = ap.parse_args()

    import matplotlib

    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    dirs = [run_dir(r) for r in args.runs]
    if args.output and len(dirs) > 1 and not args.compare:
        raise SystemExit("-o needs a single run, or --compare")

    if args.compare:
        figures = [(plot_compare(dirs, args.align, args.t0, args.t1), pathlib.Path(args.output or "compare.png"))]
    else:
        figures = [
            (plot_single(d, args.t0, args.t1), pathlib.Path(args.output) if args.output else d / "plot.png")
            for d in dirs
        ]

    if args.show:
        plt.show()
        return
    for fig, path in figures:
        fig.savefig(path, dpi=130)
        print(path)


if __name__ == "__main__":
    main()
