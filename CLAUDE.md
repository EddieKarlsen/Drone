# Drone

A flight controller (FC) written from scratch, developed and validated in
simulation only. `fc/` is a Zephyr RTOS application in C++ built for
`native_sim/native/64`; `sim/` is the Python side (Isaac Lab scene, a
GPU-free fake sim, the UDP bridge, recording and A/B tooling).
`PROJECT_GOALS.md` has the phases and the decisions behind them.

## Language

- Everything **tracked in git** is written in **English**: code, comments,
  docs, commit messages, script output.
- Files **ignored by git** (e.g. `NEXT_STEPS.md`, `runs/`) may be in Swedish.
- Older tracked files are still in Swedish; translate them when they are
  substantially rewritten, not piecemeal.
- Talk to the user in Swedish.

## Two environments, never mixed

- **NCS toolchain** (west, twister, FC build): `source fc/scripts/ncs_env.sh`.
  It sets `PYTHONHOME`/`PYTHONPATH` to the toolchain's Python 3.12, which
  breaks Isaac in the same shell.
- **Isaac venv** (`~/ISAC/.venv/bin/python3`, Python 3.11): Isaac Lab,
  numpy/scipy/matplotlib, the fast Python tests.

The `Makefile` picks the right one per target; prefer it over raw commands.

## Commands

```sh
make help                 # all targets
make build                # FC -> /tmp/drone_fc_build (CONF="-DCONFIG_...=y" for variants)
make test                 # ztest unit tests, ASan/UBSan (ARGS="-s drone.fc.pid")
make integ                # builds FC with sanitizers, runs sim/tests against it (~4 min)
make pytest               # fast Python tests without the FC binary (seconds)
make lint                 # pre-commit on all files: clang-format, ruff, fast tests
make tidy                 # clang-tidy on fc/src (after make build)
make fake-sim ARGS="--duration 20"
make isaac ARGS="--headless --max-steps 2200"
make plot ARGS="runs/ab/<name>/<variant>/seed_1"   # or --compare dir1 dir2 --align offboard
```

Integration tests and sims use UDP ports 5601-5605: only one sim/FC pair at
a time. Isaac Sim 5.1 hangs on exit (worked around with `skip_cleanup=True`).

## Code rules (fc/)

- C++17 embedded subset: no heap, no exceptions/RTTI in the control loop.
- Built with gcc and strict warnings as errors (`cmake/strict_warnings.cmake`:
  `-Wconversion -Wshadow -Wold-style-cast ...`).
- Control logic (`pid`, `mixer`, `commander`, `flight_control`, `estimator`,
  `altitude`, `offboard`) is pure C++ without Zephyr dependencies, so it is
  unit-testable. Zephyr glue lives in `main.cpp` and `drivers/`.
- The app only talks to Zephyr's sensor and PWM APIs; the sim link sits
  behind fake drivers (`drivers/sim_*.c`) so the code stays portable.
- `airframe.hpp` is the only file that changes for another airframe.
- Gains live in `flight_control.cpp` `default_config()`;
  `fc/analysis/stability.py` parses them from there, so keep that format.
- Formatting: `.clang-format` (C++), Zephyr style in `fc/drivers` and
  `fc/include`. Python: `ruff.toml`. The pre-commit hook enforces both.

## Workflow

- Test first: unit test in `fc/tests/<module>/`, closed-loop test in
  `fc/tests/control/` when behaviour changes, integration test in
  `sim/tests/` for anything crossing the bridge.
- Diagnose in Isaac with A/B runs before tuning: `make ab-variants`, then
  `sim/ab_run.py`; results in `runs/ab/<name>/compare.md`.
- Don't tune PID gains to hide estimator errors.
- One feature per branch (`feat/...`, `fix/...`, `chore/...`) off `Beta`;
  small commits per logical step.
