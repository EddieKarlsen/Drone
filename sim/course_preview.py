"""Förhandsvisning av hinderbanor ovanifrån och i profil (matplotlib).

För att bedöma om generatorn ger vettiga banor innan något byggs i Isaac.
Kräver matplotlib, som finns i Isaac-venvet:

    ~/ISAC/.venv/bin/python3 sim/course_preview.py --seeds 0 1 2 3 --difficulty 0.5 -o /tmp/banor.png
    ~/ISAC/.venv/bin/python3 sim/course_preview.py --json /tmp/bana.json -o /tmp/bana.png
    ~/ISAC/.venv/bin/python3 sim/course_preview.py --seeds 5 --show   # fönster (zoom, panorering)
"""

import argparse
import math
import pathlib

import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon

import course as course_mod

COLORS = {"gate": "#e8590c", "wall": "#495057", "pillar": "#1971c2", "filler": "#adb5bd", "pad": "#2f9e44"}


def box_corners(o):
    c, s = math.cos(o.yaw), math.sin(o.yaw)
    hx, hy = o.size[0] / 2, o.size[1] / 2
    return [
        (o.center[0] + c * u - s * v, o.center[1] + s * u + c * v)
        for u, v in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))
    ]


def draw_top(ax, crs):
    for o in crs.obstacles:
        color = COLORS.get(o.tag, "black")
        if o.kind == "box":
            ax.add_patch(Polygon(box_corners(o), closed=True, color=color))
        else:
            ax.add_patch(Circle(o.center[:2], o.radius, color=color))
    ax.plot([p.x for p in crs.reference_path], [p.y for p in crs.reference_path], "--", color="#c92a2a", lw=0.8)
    for n, g in enumerate(crs.gates, 1):
        ax.annotate(str(n), (g.center[0], g.center[1]), xytext=(4, 4), textcoords="offset points", fontsize=7)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.set_title(
        f"seed {crs.seed}, svårighet {crs.difficulty:g}: {len(crs.gates)} öppningar, {crs.reference_path[-1].s:.0f} m",
        fontsize=9,
    )


def draw_profile(ax, crs):
    s = [p.s for p in crs.reference_path]
    ax.plot(s, [p.z for p in crs.reference_path], color="#c92a2a", lw=1)
    # Öppningarnas höjd vid respektive s (närmaste punkten på linjen).
    for g in crs.gates:
        p = min(crs.reference_path, key=lambda q: math.hypot(q.x - g.center[0], q.y - g.center[1]))
        ax.plot(
            [p.s, p.s],
            [g.center[2] - g.height / 2, g.center[2] + g.height / 2],
            color=COLORS["wall" if g.module == "window" else "gate"],
            lw=3,
        )
    ax.set_ylim(0, 4)
    ax.set_xlabel("s [m]", fontsize=8)
    ax.set_ylabel("z [m]", fontsize=8)
    ax.tick_params(labelsize=7)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2, 3])
    ap.add_argument("--difficulty", type=float, default=0.5)
    ap.add_argument("--json", help="förhandsvisa en sparad bana i stället")
    ap.add_argument("-o", "--output", help="bildfil (default banor.png, utom med --show)")
    ap.add_argument(
        "--show", action="store_true", help="visa i ett fönster i stället för att spara (sparar ändå om -o anges)"
    )
    args = ap.parse_args()
    if not args.show:
        # Bara till fil: fungerar utan skärm (t.ex. över SSH).
        plt.switch_backend("Agg")
        args.output = args.output or "banor.png"

    if args.json:
        courses = [course_mod.Course.from_json(pathlib.Path(args.json).read_text())]
    else:
        courses = [course_mod.generate(seed, args.difficulty) for seed in args.seeds]

    cols = min(len(courses), 2)
    rows = math.ceil(len(courses) / cols)
    fig = plt.figure(figsize=(7 * cols, 7 * rows))
    grid = fig.add_gridspec(rows * 4, cols)
    for k, crs in enumerate(courses):
        r, c = divmod(k, cols)
        draw_top(fig.add_subplot(grid[r * 4 : r * 4 + 3, c]), crs)
        draw_profile(fig.add_subplot(grid[r * 4 + 3, c]), crs)
    fig.tight_layout()
    if args.output:
        fig.savefig(args.output, dpi=110)
        print(f"sparade {args.output}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
