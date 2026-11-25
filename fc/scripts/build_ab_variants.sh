#!/usr/bin/env bash
# Bygger FC:n i standardvarianterna för A/B-diagnosen
# (sim/ab_run.py), var och en i en egen katalog:
#
#   facit          attityd, höjd och vz från sim:ens facit = bara regulatorn
#   facit_attityd  bara attityden från facit, höjden från höjdfiltret
#   filter         den vanliga builden: allt från filtren
#   filter_utan_komp  som filter, men utan accelerationskompensation i
#                  attitydfiltret (CONFIG_DRONE_ATTITUDE_ACCEL_COMP=n)
#
#   fc/scripts/build_ab_variants.sh            # till /tmp/drone_ab/<variant>
#   DRONE_AB_DIR=~/ab fc/scripts/build_ab_variants.sh
#
# Filtren körs i skuggläge i facit-varianterna, så skattningsfelet syns i
# telemetrin i alla.
set -euo pipefail

FC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${DRONE_AB_DIR:-/tmp/drone_ab}"
source "$FC_DIR/scripts/ncs_env.sh"

build() {
    local name="$1"
    shift
    echo "== $name"
    (cd "$NCS_DIR" && west build -b native_sim/native/64 "$FC_DIR" -d "$OUT_DIR/$name" --pristine -- "$@")
}

build facit -DCONFIG_DRONE_ATTITUDE_GROUND_TRUTH=y -DCONFIG_DRONE_ALTITUDE_GROUND_TRUTH=y
build facit_attityd -DCONFIG_DRONE_ATTITUDE_GROUND_TRUTH=y
build filter
build filter_utan_komp -DCONFIG_DRONE_ATTITUDE_ACCEL_COMP=n

for name in facit facit_attityd filter filter_utan_komp; do
    echo "$OUT_DIR/$name/fc/zephyr/zephyr.exe"
done
