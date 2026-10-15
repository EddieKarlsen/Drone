#!/usr/bin/env bash
# Bygger FC-binären med ASan/UBSan (plus float-cast-overflow, som inte
# ingår i GCC:s -fsanitize=undefined) och kör alla tester i sim/tests mot
# den: bryggans enhetstester, kontraktstester mot FC-koden och
# integrationstesterna. Extra argument skickas vidare till pytest.
#
#   fc/scripts/run_integration.sh
#   fc/scripts/run_integration.sh -k lockstep
#
# Portarna 5601–5605 måste vara lediga (Isaac/fake_sim får inte köra).
set -euo pipefail

FC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_DIR="$(dirname "$FC_DIR")"
BUILD_DIR="${DRONE_ITEST_BUILD:-/tmp/drone_fc_itest}"
source "$FC_DIR/scripts/ncs_env.sh"

(
    cd "$NCS_DIR"
    west build -b native_sim/native/64 "$FC_DIR" -d "$BUILD_DIR" -- \
        -DCONFIG_ASAN=y -DCONFIG_UBSAN=y -DCONFIG_COMPILER_WARNINGS_AS_ERRORS=y \
        -DEXTRA_CFLAGS=-fsanitize=float-cast-overflow \
        -DEXTRA_CXXFLAGS=-fsanitize=float-cast-overflow
)

cd "$REPO_DIR"
DRONE_FC_EXE="$BUILD_DIR/fc/zephyr/zephyr.exe" exec python3 -m pytest sim/tests "$@"
