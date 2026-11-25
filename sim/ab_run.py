"""Kör en A/B-matris: varje variant (FC-binär + sim-argument) med samma seeds.

    fc/scripts/build_ab_variants.sh        # bygger facit, facit_attityd, filter och filter_utan_komp
    python3 sim/ab_run.py --sim isaac --seeds 1-5 --out runs/ab/diag \\
        --variant facit=/tmp/drone_ab/facit/fc/zephyr/zephyr.exe \\
        --variant facit_attityd=/tmp/drone_ab/facit_attityd/fc/zephyr/zephyr.exe \\
        --variant filter=/tmp/drone_ab/filter/fc/zephyr/zephyr.exe \\
        --variant "filter_baro01=/tmp/drone_ab/filter/fc/zephyr/zephyr.exe --baro-sigma 0.1" \\
        -- --spawn-height 0.25 --course-seed 3 --offboard-altitude 1.5 --offboard-vx 0.5 \\
           --offboard-yaw-deg 90 --offboard-duration 8

Utan --variant körs standardbyggena från build_ab_variants.sh.
Argument efter `--` går till sim:en i alla körningar, och de efter
binären i en --variant bara till den varianten.

Varje körning startar FC:n och sim:en på nytt (uppdraget körs en gång per
FC-process) och sparas i <out>/<variant>/seed_<n>/ (summary.json,
steps.csv, fc.log, sim.log, run.json). Seeds och varianter körs
omväxlande, så att en långsam drift i datorn inte hamnar på en variant.
Körningar som redan har en summary.json hoppas över (--force kör om dem).
Sist skrivs jämförelsen (ab_compare.py) till <out>/compare.md.

Varje variant ser samma barometerbrus för samma seed (bridge.Barometer),
så att differenserna kan paras. Portarna 5601–5605 måste vara lediga.
"""

import argparse
import datetime
import json
import os
import pathlib
import shlex
import subprocess
import sys
import time

import ab_compare

SIM_DIR = pathlib.Path(__file__).resolve().parent
DEFAULT_ISAAC_PYTHON = pathlib.Path.home() / "ISAC" / ".venv" / "bin" / "python3"
DEFAULT_VARIANT_DIR = pathlib.Path("/tmp/drone_ab")
DEFAULT_VARIANTS = ["facit", "facit_attityd", "filter", "filter_utan_komp"]


def parse_seeds(text: str) -> list[int]:
    """ "1-5" -> [1..5], "1,3,7" -> [1, 3, 7], och kombinationer av dem."""
    seeds = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        seeds += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return seeds


def parse_variant(text: str) -> tuple[str, str, list[str]]:
    """ "namn=binär [sim-argument ...]" -> (namn, binär, argument)."""
    name, sep, rest = text.partition("=")
    words = shlex.split(rest)
    if not sep or not name or not words:
        raise argparse.ArgumentTypeError(f"väntade namn=binär [sim-argument], fick {text!r}")
    return name, os.path.expanduser(words[0]), words[1:]


def sim_command(args, label: str, seed: int, out: pathlib.Path, extra: list[str]) -> list[str]:
    common = ["--seed", str(seed), "--record", str(out), "--label", label, "--stop-when-done"]
    if args.sim == "isaac":
        cmd = [
            str(args.isaac_python),
            str(SIM_DIR / "launch_hover_env.py"),
            "--headless",
            "--max-steps",
            str(int(args.max_sim_s * 100)),
        ]
    else:
        cmd = [sys.executable, str(SIM_DIR / "fake_sim.py"), "--duration", str(args.max_sim_s)]
    return cmd + common + args.sim_args + extra


def stop(proc: subprocess.Popen):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def run_one(args, label: str, exe: str, extra: list[str], seed: int) -> bool:
    out = args.out / label / f"seed_{seed}"
    if (out / "summary.json").exists() and not args.force:
        print(f"[ab] {label} seed {seed}: finns redan, hoppar över", flush=True)
        return True
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").unlink(missing_ok=True)
    cmd = sim_command(args, label, seed, out, extra)
    print(f"[ab] {label} seed {seed} ...", flush=True)
    t0 = time.monotonic()
    with open(out / "fc.log", "w") as fc_log, open(out / "sim.log", "w") as sim_log:
        fc = subprocess.Popen([exe], stdout=fc_log, stderr=subprocess.STDOUT)
        try:
            sim = subprocess.run(cmd, stdout=sim_log, stderr=subprocess.STDOUT, timeout=args.timeout)
            rc = sim.returncode
        except subprocess.TimeoutExpired:
            rc = "timeout"
        finally:
            stop(fc)
    wall = time.monotonic() - t0
    ok = (out / "summary.json").exists()
    (out / "run.json").write_text(
        json.dumps(
            {
                "label": label,
                "seed": seed,
                "fc_exe": exe,
                "sim_cmd": cmd,
                "sim_returncode": rc,
                "wall_s": round(wall, 1),
                "created": datetime.datetime.now().isoformat(timespec="seconds"),
            },
            indent=2,
            ensure_ascii=False,
        )
        + "\n"
    )
    if ok:
        s = json.loads((out / "summary.json").read_text())
        status = "klart" if s.get("complete") else ("FAILSAFE" if s.get("failsafe") else "INTE klart")
        print(f"[ab] {label} seed {seed}: {status} på {wall:.0f} s", flush=True)
    else:
        print(f"[ab] {label} seed {seed}: ingen summary.json (sim {rc}), se {out / 'sim.log'}", flush=True)
    return ok


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    sim_args = []
    if "--" in argv:
        i = argv.index("--")
        argv, sim_args = argv[:i], argv[i + 1 :]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim", choices=["isaac", "fake"], default="isaac")
    parser.add_argument("--seeds", type=parse_seeds, default=[1, 2, 3], help="t.ex. 1-5 eller 1,4,9 (standard 1-3)")
    parser.add_argument(
        "--variant", type=parse_variant, action="append", default=[], help="namn=binär [sim-argument], flera gånger"
    )
    parser.add_argument(
        "--out", type=pathlib.Path, default=pathlib.Path("runs/ab") / datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    )
    parser.add_argument("--ref", help="referensvariant i jämförelsen (standard: den första)")
    parser.add_argument("--max-sim-s", type=float, default=60.0, help="längsta sim-tid per körning")
    parser.add_argument("--timeout", type=float, default=600.0, help="längsta väggtid per körning, s")
    parser.add_argument("--isaac-python", type=pathlib.Path, default=DEFAULT_ISAAC_PYTHON)
    parser.add_argument("--force", action="store_true", help="kör om körningar som redan finns")
    args = parser.parse_args(argv)
    args.sim_args = sim_args

    variants = args.variant or [
        (v, str(DEFAULT_VARIANT_DIR / v / "fc" / "zephyr" / "zephyr.exe"), []) for v in DEFAULT_VARIANTS
    ]
    for name, exe, _ in variants:
        if not os.access(exe, os.X_OK):
            sys.exit(f"{name}: hittar ingen körbar FC-binär {exe} (se fc/scripts/build_ab_variants.sh)")
    names = [name for name, _, _ in variants]
    if len(set(names)) != len(names):
        sys.exit(f"varianterna måste ha olika namn: {names}")

    print(f"[ab] {len(variants)} varianter x {len(args.seeds)} seeds på {args.sim} -> {args.out}", flush=True)
    failed = 0
    for seed in args.seeds:
        for name, exe, extra in variants:
            failed += not run_one(args, name, exe, extra, seed)

    runs = ab_compare.load([args.out / name for name in names if (args.out / name).exists()])
    if runs:
        text = ab_compare.report(runs, args.ref)
        (args.out / "compare.md").write_text(text)
        print(text)
        print(f"[ab] jämförelsen sparad i {args.out / 'compare.md'}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
