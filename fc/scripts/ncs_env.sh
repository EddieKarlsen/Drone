# Sätter upp NCS-toolchainen (west, twister, pytest, gcovr) i det aktuella
# skalet. Sourcas av skripten här, eller manuellt: `source fc/scripts/ncs_env.sh`.
NCS_DIR="${NCS_DIR:-$HOME/ncs/v3.2.4}"
TCROOT="${TCROOT:-$HOME/ncs/toolchains/2ac5840438}"

export PATH="$TCROOT/bin:$TCROOT/usr/bin:$TCROOT/usr/local/bin:$TCROOT/opt/bin:$PATH"
export LD_LIBRARY_PATH="$TCROOT/lib:$TCROOT/lib/x86_64-linux-gnu:$TCROOT/usr/local/lib:${LD_LIBRARY_PATH:-}"
export PYTHONHOME="$TCROOT/usr/local"
export PYTHONPATH="$TCROOT/usr/local/lib/python3.12:$TCROOT/usr/local/lib/python3.12/site-packages"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$TCROOT/opt/zephyr-sdk"
export ZEPHYR_BASE="$NCS_DIR/zephyr"
