#!/usr/bin/env bash
# Run clang-tidy on the C++ sources in fc/src using the compile database
# from a gcc build of the FC. gcc-only flags are stripped so clang can
# parse the commands; the gcc build itself is unaffected.
#
#   tools/run-clang-tidy.sh                    # all of fc/src
#   tools/run-clang-tidy.sh fc/src/pid.cpp     # selected files
#
# BUILD_DIR defaults to /tmp/drone_fc_build (see `make build`).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-/tmp/drone_fc_build}"
DB="$BUILD_DIR/fc/compile_commands.json"
TIDY_DB_DIR="$BUILD_DIR/clang-tidy"

if [[ ! -f "$DB" ]]; then
    echo "No $DB: build the FC first (make build)." >&2
    exit 1
fi

# Strip flags clang does not understand from the gcc compile database.
mkdir -p "$TIDY_DB_DIR"
python3 - "$DB" "$TIDY_DB_DIR/compile_commands.json" <<'PY'
import json, re, shlex, sys
GCC_ONLY = re.compile(
    r"^(-fno-reorder-functions|-fno-freestanding|-fno-printf-return-value|-fno-defer-pop|"
    r"-fmacro-prefix-map=.*|-fdiagnostics-color=.*|--param=.*|-fno-ipa-.*|-mfp16-format=.*|"
    r"-fsanitize=float-cast-overflow|-Wno-pointer-sign|-Wlogical-op|-Wduplicated-.*|-Wuseless-cast|"
    r"-Wformat-signedness|-specs=.*|-fno-tree-.*|-Wno-volatile|-fno-pic)$")
db = json.load(open(sys.argv[1]))
for e in db:
    args = e.get("arguments") or shlex.split(e["command"])
    e["arguments"] = [a for a in args if not GCC_ONLY.match(a)]
    e.pop("command", None)
json.dump(db, open(sys.argv[2], "w"), indent=1)
PY

cd "$REPO_DIR"
if [[ $# -gt 0 ]]; then
    files=("$@")
else
    mapfile -t files < <(git ls-files 'fc/src/*.cpp')
fi
exec clang-tidy -p "$TIDY_DB_DIR" --quiet --extra-arg=-Wno-unknown-warning-option "${files[@]}"
