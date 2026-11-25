"""Jämför inspelade körningar (summary.json från flight_record.py) mellan varianter.

    python3 sim/ab_compare.py runs/ab/diag              # alla summary.json under katalogen
    python3 sim/ab_compare.py runs/ab/diag --ref facit  # differenser mot varianten facit

Körningarna grupperas på variantens namn (meta.label). För varje mätvärde
visas medel ± standardavvikelse över seeds och det sämsta värdet. Sedan
jämförs varje variant parvis mot referensen på de seeds som båda har
körts med: medel av differensen (variant − referens) och dess
95 %-konfidensintervall (t-fördelning). Parade differenser på samma seed
tar bort det mesta av bruset, eftersom båda varianterna ser exakt samma
barometerbrus. `*` = intervallet innehåller inte 0, alltså en skillnad
som inte förklaras av seed-spridningen.

Ren Python (standardbiblioteket), inga Isaac-beroenden.
"""

import argparse
import json
import math
import pathlib
import statistics
import sys

# (nyckel i summary.json, rubrik, skala, enhet)
METRICS = [
    ("hover.alt_err.rms", "hover: höjdfel RMS", 1000, "mm"),
    ("hover.alt_err.std", "hover: höjdgung (std)", 1000, "mm"),
    ("hover.alt_err.p95", "hover: höjdfel p95", 1000, "mm"),
    ("hover.speed_xy.rms", "hover: fart i xy RMS", 1000, "mm/s"),
    ("offboard.vel_err.rms", "offboard: hastighetsfel RMS", 1000, "mm/s"),
    ("offboard.overshoot", "offboard: översläng", 100, "%"),
    ("brake.reverse_speed", "inbromsning: fart bakåt", 1000, "mm/s"),
    ("offboard.alt_err.rms", "offboard: höjdfel RMS", 1000, "mm"),
    ("offboard.yaw_err.rms", "offboard: kursfel RMS", 1000, "mrad"),
    ("flight.max_tilt", "max lutning", 1000, "mrad"),
    ("estimation.att_err.rms", "skattning: roll/pitch RMS", 1000, "mrad"),
    ("estimation.att_err.p95", "skattning: roll/pitch p95", 1000, "mrad"),
    ("estimation.yaw_err.mean", "skattning: yaw-fel medel", 1000, "mrad"),
    ("estimation.alt_err.rms", "skattning: höjd RMS", 1000, "mm"),
    ("estimation.vz_err.rms", "skattning: vz RMS", 1000, "mm/s"),
]

# t-fördelningens 97,5 %-kvantil för df = 1..30, annars normalfördelningen.
_T975 = [
    12.706,
    4.303,
    3.182,
    2.776,
    2.571,
    2.447,
    2.365,
    2.306,
    2.262,
    2.228,
    2.201,
    2.179,
    2.160,
    2.145,
    2.131,
    2.120,
    2.110,
    2.101,
    2.093,
    2.086,
    2.080,
    2.074,
    2.069,
    2.064,
    2.060,
    2.056,
    2.052,
    2.048,
    2.045,
    2.042,
]


def t975(df: int) -> float:
    return _T975[df - 1] if 1 <= df <= len(_T975) else 1.96


def lookup(summary: dict, key: str):
    v = summary
    for part in key.split("."):
        if not isinstance(v, dict) or v.get(part) is None:
            return None
        v = v[part]
    return v if isinstance(v, (int, float)) and math.isfinite(v) else None


def load(paths) -> dict[str, dict[int, dict]]:
    """{label: {seed: summary}}. Samma variant och seed två gånger: den senaste vinner."""
    runs: dict[str, dict[int, dict]] = {}
    files = []
    for p in map(pathlib.Path, paths):
        files += [p] if p.is_file() else sorted(p.rglob("summary.json"))
    for f in files:
        s = json.loads(f.read_text())
        meta = s.get("meta", {})
        runs.setdefault(meta.get("label") or "okänd", {})[int(meta.get("seed", 0))] = s
    return runs


def paired(ref: dict[int, dict], other: dict[int, dict], key: str):
    """(medel av differensen, halva 95 %-intervallet eller None, antal par)."""
    diffs = []
    for seed in sorted(ref.keys() & other.keys()):
        a, b = lookup(ref[seed], key), lookup(other[seed], key)
        if a is not None and b is not None:
            diffs.append(b - a)
    if not diffs:
        return None, None, 0
    mean = statistics.fmean(diffs)
    if len(diffs) < 2:
        return mean, None, 1
    half = t975(len(diffs) - 1) * statistics.stdev(diffs) / math.sqrt(len(diffs))
    return mean, half, len(diffs)


def fmt(v, scale, digits=0) -> str:
    return "–" if v is None else f"{v * scale:.{digits}f}"


def report(runs: dict[str, dict[int, dict]], ref: str | None = None) -> str:
    labels = list(runs)
    ref = ref if ref in runs else labels[0]
    lines = ["## Körningar", "", "| variant | seeds | klara | failsafe | sim |", "|---|---|---|---|---|"]
    for label in labels:
        r = runs[label]
        complete = sum(bool(s.get("complete")) for s in r.values())
        failsafe = sum(bool(s.get("failsafe")) for s in r.values())
        sims = ", ".join(sorted({s.get("meta", {}).get("sim", "?") for s in r.values()}))
        lines.append(f"| {label} | {','.join(map(str, sorted(r)))} | {complete}/{len(r)} | {failsafe} | {sims} |")

    lines += [
        "",
        "## Mätvärden",
        "",
        "Medel ± std över seeds, [sämsta]. Sämsta = största värdet (för yaw-medel: största beloppet).",
        "",
        "| mätvärde | enhet | " + " | ".join(labels) + " |",
        "|---|---|" + "---|" * len(labels),
    ]
    for key, title, scale, unit in METRICS:
        cells = []
        for label in labels:
            vals = [v for v in (lookup(s, key) for s in runs[label].values()) if v is not None]
            if not vals:
                cells.append("–")
                continue
            mean = statistics.fmean(vals)
            worst = max(vals, key=abs)
            sd = f" ± {fmt(statistics.stdev(vals), scale)}" if len(vals) > 1 else ""
            cells.append(f"{fmt(mean, scale)}{sd} [{fmt(worst, scale)}]")
        if any(c != "–" for c in cells):
            lines.append(f"| {title} | {unit} | " + " | ".join(cells) + " |")

    others = [label for label in labels if label != ref]
    if others:
        lines += [
            "",
            f"## Parade differenser mot {ref}",
            "",
            "Variant − referens på samma seed, medel och 95 %-konfidensintervall. `*` = intervallet innehåller inte 0.",
            "",
            "| mätvärde | enhet | " + " | ".join(others) + " |",
            "|---|---|" + "---|" * len(others),
        ]
        for key, title, scale, unit in METRICS:
            cells = []
            for label in others:
                mean, half, n = paired(runs[ref], runs[label], key)
                if mean is None:
                    cells.append("–")
                elif half is None:
                    cells.append(f"{mean * scale:+.0f} (n=1)")
                else:
                    sig = "*" if abs(mean) > half else ""
                    cells.append(f"{mean * scale:+.0f} ± {half * scale:.0f}{sig} (n={n})")
            if any(c != "–" for c in cells):
                lines.append(f"| {title} | {unit} | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", help="kataloger (sökes rekursivt) eller summary.json-filer")
    parser.add_argument("--ref", help="referensvariant för de parade differenserna (standard: den första)")
    parser.add_argument("-o", "--output", help="skriv rapporten (Markdown) till fil också")
    args = parser.parse_args(argv)
    runs = load(args.paths)
    if not runs:
        sys.exit("hittade inga summary.json")
    text = report(runs, args.ref)
    print(text)
    if args.output:
        pathlib.Path(args.output).write_text(text)


if __name__ == "__main__":
    main()
