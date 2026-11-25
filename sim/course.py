"""Generator för hinderbanor (utkast).

En bana genereras i två steg:

1. **Mittlinjen** först: raksträckor och cirkelbågar med begränsad
   krökning, och en mjuk höjdprofil. Den är en garanterat flygbar väg och
   ger banan ett flöde, som en racingbana.
2. **Moduler** längs linjen: port, vägg med fönster och pelarslalom.
   Bara parametrarna inom en modul slumpas (öppningens storlek, väggens
   förskjutning, pelarnas avstånd), så varje modul ser designad ut.
   Utfyllnad (pelare och lådor) läggs utanför flygkorridoren och ger djup.

Allt bestäms av (seed, svårighetsgrad), och banan kan sparas som JSON och
laddas igen, så att en körning går att upprepa exakt. Inga beroenden
utöver standardbiblioteket: importeras av både Isaac-sidan och testerna.

Ramar: världen är Isaac Sims Z-upp, marken ligger på z = 0 och yaw är
vinkeln kring z från x-axeln. Ett hinder är en primitiv (låda med yaw
eller stående cylinder), så att Isaac-sidan kan spawna det direkt.

`reference_path` är mittlinjen. Den är facit, till för utvärdering och
visualisering: en planerare som ska lösa banan själv får bara portarna
(eller inte ens dem, om den ska använda djupkameran).

    python3 sim/course.py --seed 3 --difficulty 0.5 -o /tmp/bana.json
"""

import argparse
import dataclasses
import json
import math
import random
from dataclasses import dataclass, field

FORMAT_VERSION = 1

# Drönarens halva spännvidd med propellrar är ca 0,28 m (ARL-Robot-1:
# rotorer på ±0,13 m). Inget hinder får ligga närmare mittlinjen än så här.
CLEARANCE_M = 0.35
# Utfyllnad ska inte se ut att stå i vägen: håll den en bit utanför korridoren.
FILLER_CLEARANCE_M = 1.5
# Mittlinjen får inte komma närmare sig själv än så här (horisontellt), annars
# korsar banan sig själv och modulerna krockar.
MIN_PATH_SEPARATION_M = 4.0

PATH_STEP_M = 0.1
START_HEIGHT_M = 1.0


@dataclass
class Box:
    """Låda med yaw. size är (längs, tvärs, höjd) i lådans egen ram."""
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    yaw: float
    tag: str
    kind: str = "box"


@dataclass
class Cylinder:
    """Stående cylinder."""
    center: tuple[float, float, float]
    radius: float
    height: float
    tag: str
    kind: str = "cylinder"


@dataclass
class Gate:
    """En öppning som ska passeras, i ordning. Normalen pekar längs yaw."""
    center: tuple[float, float, float]
    yaw: float
    width: float
    height: float
    module: str


@dataclass
class PathPoint:
    x: float
    y: float
    z: float
    heading: float
    s: float


@dataclass
class Course:
    seed: int
    difficulty: float
    start: tuple[float, float, float, float]  # x, y, z (mark), yaw
    goal: tuple[float, float, float]
    gates: list[Gate] = field(default_factory=list)
    obstacles: list = field(default_factory=list)
    reference_path: list[PathPoint] = field(default_factory=list)

    def to_dict(self) -> dict:
        d = dataclasses.asdict(self)
        d["format_version"] = FORMAT_VERSION
        return d

    @staticmethod
    def from_dict(d: dict) -> "Course":
        if d.get("format_version") != FORMAT_VERSION:
            raise ValueError(f"okänt banformat: {d.get('format_version')}")
        kinds = {"box": Box, "cylinder": Cylinder}
        return Course(
            seed=d["seed"],
            difficulty=d["difficulty"],
            start=tuple(d["start"]),
            goal=tuple(d["goal"]),
            gates=[Gate(**{**g, "center": tuple(g["center"])}) for g in d["gates"]],
            obstacles=[kinds[o["kind"]](**_tuplify(o)) for o in d["obstacles"]],
            reference_path=[PathPoint(**p) for p in d["reference_path"]],
        )

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), indent=1)

    @staticmethod
    def from_json(text: str) -> "Course":
        return Course.from_dict(json.loads(text))


def _tuplify(d: dict) -> dict:
    return {k: tuple(v) if isinstance(v, list) else v for k, v in d.items()}


# --- Geometri ----------------------------------------------------------------

def distance_to(obstacle, p: tuple[float, float, float]) -> float:
    """Avstånd från punkten till primitivens yta (negativt inuti)."""
    px, py, pz = p
    cx, cy, cz = obstacle.center
    if obstacle.kind == "box":
        dx, dy = px - cx, py - cy
        c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
        local = (c * dx + s * dy, -s * dx + c * dy, pz - cz)
        q = [abs(v) - h / 2 for v, h in zip(local, obstacle.size, strict=True)]
    else:
        q = [math.hypot(px - cx, py - cy) - obstacle.radius, abs(pz - cz) - obstacle.height / 2]
    outside = math.sqrt(sum(max(v, 0.0) ** 2 for v in q))
    return outside + min(max(q), 0.0)


def footprint_radius(obstacle) -> float:
    """Radie på en cirkel i xy som täcker primitiven."""
    if obstacle.kind == "box":
        return math.hypot(obstacle.size[0], obstacle.size[1]) / 2
    return obstacle.radius


def min_clearance(obstacles, path: list[PathPoint]) -> float:
    return min((distance_to(o, (p.x, p.y, p.z)) for o in obstacles for p in path), default=math.inf)


# --- Mittlinjen ----------------------------------------------------------------

def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _altitude_profile(rng: random.Random, length: float, d: float):
    """Mjuk höjdprofil: knutpunkter var ~6:e meter, cosinusinterpolerade."""
    spread = 0.4 + 1.2 * d
    n = max(2, int(length / 6.0) + 1)
    knots = [START_HEIGHT_M] + [START_HEIGHT_M + rng.uniform(0.0, spread) for _ in range(n - 1)]
    knots[-1] = START_HEIGHT_M  # landa på samma höjd som starten

    def z_at(s: float) -> float:
        u = min(max(s / length, 0.0), 1.0) * (n - 1)
        i = min(int(u), n - 2)
        t = (1 - math.cos(math.pi * (u - i))) / 2
        return _lerp(knots[i], knots[i + 1], t)

    return z_at


def _generate_path(rng: random.Random, d: float) -> list[PathPoint]:
    """Raksträckor och bågar. Börjar och slutar rakt."""
    length = 35.0 + 25.0 * d
    max_turn = math.radians(40 + 80 * d)
    min_radius = max(6.0 - 3.0 * d, 3.0)

    segments = [("straight", 5.0, 0.0)]
    total = 5.0
    sign = rng.choice((-1, 1))
    while total < length - 4.0:
        straight = rng.uniform(2.0, 7.0 - 3.0 * d)
        angle = rng.uniform(math.radians(25), max_turn)
        radius = rng.uniform(min_radius, min_radius + 4.0)
        # Oftast byte av sväng: ger en slingrande bana i stället för en spiral.
        sign = -sign if rng.random() < 0.7 else sign
        segments += [("straight", straight, 0.0), ("arc", angle * radius, sign / radius)]
        total += straight + angle * radius
    segments.append(("straight", 4.0, 0.0))
    total += 4.0

    z_at = _altitude_profile(rng, total, d)
    x = y = heading = s = 0.0
    path = [PathPoint(x, y, z_at(0.0), heading, s)]
    for _, seg_len, curvature in segments:
        steps = max(1, round(seg_len / PATH_STEP_M))
        ds = seg_len / steps
        for _ in range(steps):
            heading += curvature * ds / 2
            x += math.cos(heading) * ds
            y += math.sin(heading) * ds
            heading += curvature * ds / 2
            s += ds
            path.append(PathPoint(x, y, z_at(s), heading, s))
    return path


def path_self_separation(path: list[PathPoint]) -> float:
    """Minsta horisontella avstånd mellan delar av linjen som ligger långt
    isär längs linjen (> 3 · MIN_PATH_SEPARATION_M)."""
    sparse = path[::5]
    best = math.inf
    for i, a in enumerate(sparse):
        for b in sparse[i + 1:]:
            if b.s - a.s > 3 * MIN_PATH_SEPARATION_M:
                best = min(best, math.hypot(a.x - b.x, a.y - b.y))
    return best


# --- Moduler -------------------------------------------------------------------
#
# En modul tar en punkt på mittlinjen och returnerar (primitiver, portar).
# Lokala koordinater: u längs linjen, v åt vänster, z uppåt.

def _place(p: PathPoint, u: float, v: float) -> tuple[float, float]:
    c, s = math.cos(p.heading), math.sin(p.heading)
    return p.x + c * u - s * v, p.y + s * u + c * v


def module_gate(rng: random.Random, p: PathPoint, d: float):
    w = rng.uniform(1.9, 2.3) - 0.8 * d
    h = rng.uniform(1.5, 1.8) - 0.5 * d
    t = 0.12  # rörets tjocklek
    bottom = p.z - h / 2
    top = p.z + h / 2
    parts = []
    for side in (-1, 1):
        x, y = _place(p, 0.0, side * (w / 2 + t / 2))
        parts.append(Box((x, y, (top + t) / 2), (t, t, top + t), p.heading, "gate"))
    parts.append(Box((p.x, p.y, top + t / 2), (t, w + 2 * t, t), p.heading, "gate"))
    if bottom > 0.3:
        parts.append(Box((p.x, p.y, bottom - t / 2), (t, w + 2 * t, t), p.heading, "gate"))
    return parts, [Gate((p.x, p.y, p.z), p.heading, w, h, "gate")]


def module_window(rng: random.Random, p: PathPoint, d: float):
    w = rng.uniform(1.7, 2.0) - 0.6 * d
    h = rng.uniform(1.3, 1.6) - 0.5 * d
    wall_w = rng.uniform(4.0, 6.0)
    wall_h = max(p.z + h / 2 + rng.uniform(0.6, 1.2), 3.0)
    t = 0.2
    # Väggen förskjuts i sidled i stället för öppningen: mittlinjen går alltid
    # genom öppningen, men fönstret hamnar på olika ställen i väggen.
    shift = rng.uniform(-1, 1) * (wall_w / 2 - w / 2 - 0.4)
    left_edge, right_edge = shift + wall_w / 2, shift - wall_w / 2
    bottom, top = p.z - h / 2, p.z + h / 2
    parts = []

    def piece(v0: float, v1: float, z0: float, z1: float):
        x, y = _place(p, 0.0, (v0 + v1) / 2)
        parts.append(Box((x, y, (z0 + z1) / 2), (t, abs(v1 - v0), z1 - z0), p.heading, "wall"))

    piece(w / 2, left_edge, 0.0, wall_h)
    piece(right_edge, -w / 2, 0.0, wall_h)
    piece(-w / 2, w / 2, top, wall_h)
    if bottom > 0.05:
        piece(-w / 2, w / 2, 0.0, bottom)
    return parts, [Gate((p.x, p.y, p.z), p.heading, w, h, "window")]


def module_slalom(rng: random.Random, path: list[PathPoint], i: int, d: float):
    """Pelare växelvis på båda sidor, längs linjen (även i svängar)."""
    n = rng.randint(4, 6)
    spacing = rng.uniform(1.4, 1.8)
    r = 0.15
    margin = rng.uniform(0.2, 0.4) + 0.4 * (1 - d)
    side = rng.choice((-1, 1))
    parts = []
    step = round(spacing / PATH_STEP_M)
    for k in range(n):
        p = path[i + k * step]
        x, y = _place(p, 0.0, side * (CLEARANCE_M + r + margin))
        height = rng.uniform(2.5, 3.2)
        parts.append(Cylinder((x, y, height / 2), r, height, "pillar"))
        side = -side
    return parts, []


# --- Generatorn ----------------------------------------------------------------

def generate(seed: int, difficulty: float = 0.5) -> Course:
    if not 0.0 <= difficulty <= 1.0:
        raise ValueError("difficulty ska ligga i [0, 1]")
    d = difficulty
    rng = random.Random(seed)

    for _ in range(100):
        path = _generate_path(rng, d)
        if path_self_separation(path) >= MIN_PATH_SEPARATION_M:
            break
    else:
        raise RuntimeError(f"ingen mittlinje utan korsning för seed {seed}")

    course = Course(seed, d, (0.0, 0.0, 0.0, 0.0), (path[-1].x, path[-1].y, 0.0),
                    reference_path=path)
    # Start- och målplatta, bara för utseendet.
    course.obstacles.append(Box((0.0, 0.0, 0.01), (1.2, 1.2, 0.02), 0.0, "pad"))
    end = path[-1]
    course.obstacles.append(Box((end.x, end.y, 0.01), (1.2, 1.2, 0.02), end.heading, "pad"))

    footprints: list[tuple[float, float, float]] = []  # (x, y, r) per modul

    def fits(parts) -> bool:
        if min_clearance(parts, path) < CLEARANCE_M:
            return False
        for o in parts:
            r = footprint_radius(o)
            if any(math.hypot(o.center[0] - x, o.center[1] - y) < r + fr + 0.3
                   for x, y, fr in footprints):
                return False
        return True

    def add(parts, gates):
        course.obstacles.extend(parts)
        course.gates.extend(gates)
        if parts:
            xs = [o.center[0] for o in parts]
            ys = [o.center[1] for o in parts]
            cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
            r = max(math.hypot(o.center[0] - cx, o.center[1] - cy) + footprint_radius(o)
                    for o in parts)
            footprints.append((cx, cy, r))

    # Moduler längs linjen. Den första är alltid en port (en tydlig start),
    # och två slalomar kommer aldrig i följd: annars kan en bana bli bara
    # pelare, utan något att flyga igenom.
    s = 6.0
    previous = None
    end_s = path[-1].s - 4.0
    while s < end_s:
        i = round(s / PATH_STEP_M)
        p = path[i]
        choices = ["gate", "gate", "window", "slalom"]
        rng.shuffle(choices)
        if previous is None:
            choices = ["gate"]
        elif previous == "slalom":
            choices.remove("slalom")
        placed_len = 0.0
        for kind in choices:
            if kind == "slalom":
                if i + round(9.0 / PATH_STEP_M) >= len(path):
                    continue
                parts, gates = module_slalom(rng, path, i, d)
                length = 8.0
            elif kind == "window":
                parts, gates = module_window(rng, p, d)
                length = 0.0
            else:
                parts, gates = module_gate(rng, p, d)
                length = 0.0
            if fits(parts):
                add(parts, gates)
                placed_len = length
                previous = kind
                break
        s += placed_len + rng.uniform(7.0 - 3.0 * d, 9.0 - 3.0 * d)

    # Utfyllnad utanför korridoren, inom banans område.
    xs = [p.x for p in path]
    ys = [p.y for p in path]
    lo_x, hi_x, lo_y, hi_y = min(xs) - 5, max(xs) + 5, min(ys) - 5, max(ys) + 5
    n_fill = round((0.3 + 0.7 * d) * path[-1].s / 2.5)
    for _ in range(n_fill * 20):
        if n_fill == 0:
            break
        x, y = rng.uniform(lo_x, hi_x), rng.uniform(lo_y, hi_y)
        if rng.random() < 0.5:
            h = rng.uniform(1.5, 3.5)
            o = Cylinder((x, y, h / 2), rng.uniform(0.15, 0.3), h, "filler")
        else:
            sx, sy, sz = rng.uniform(0.6, 1.2), rng.uniform(0.6, 1.2), rng.uniform(0.6, 1.5)
            o = Box((x, y, sz / 2), (sx, sy, sz), rng.uniform(0, math.pi), "filler")
        if min_clearance([o], path) >= FILLER_CLEARANCE_M and fits([o]):
            add([o], [])
            n_fill -= 1
    return course


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--difficulty", type=float, default=0.5)
    ap.add_argument("-o", "--output", help="JSON-fil (annars stdout)")
    args = ap.parse_args()
    text = generate(args.seed, args.difficulty).to_json()
    if args.output:
        with open(args.output, "w") as f:
            f.write(text)
    else:
        print(text)


if __name__ == "__main__":
    main()
