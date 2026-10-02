#!/usr/bin/env bash
# Kör alla FC-tester (fc/tests/*) med twister på native_sim/native/64, med
# AddressSanitizer och UndefinedBehaviorSanitizer. Extra argument skickas
# vidare till twister, t.ex. `--coverage` eller `-s drone.fc.pid`.
#
#   fc/scripts/run_tests.sh
#
# Rapporter (JSON/JUnit) hamnar i $TWISTER_OUT (default /tmp/drone_twister).
set -euo pipefail

FC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$FC_DIR/scripts/ncs_env.sh"

cd "$NCS_DIR"
exec west twister \
    -T "$FC_DIR/tests" \
    -p native_sim/native/64 \
    -O "${TWISTER_OUT:-/tmp/drone_twister}" \
    --enable-asan --enable-ubsan \
    --inline-logs \
    "$@"
