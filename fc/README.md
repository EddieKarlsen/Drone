# fc — Zephyr flight controller (native_sim)

Fas 0/1-skelett: fyra trådar (sensor → estimator → control → mixer)
kopplade via `k_msgq`, allt stubbat (TODO-kommentarer i `src/main.cpp`).
Body-loopen körs redan end-to-end och är verifierad byggbar/körbar under
`native_sim/native/64`.

## Bygga och köra

Projektet ligger utanför NCS-workspacet (`~/ncs/v3.2.4`) och länkas mot
det via `find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})`. Kör från
valfri katalog, men `west` måste hitta workspacet — enklast genom att stå
i `~/ncs/v3.2.4` när du bygger.

```sh
export TCROOT=$HOME/ncs/toolchains/2ac5840438
export PATH="$TCROOT/bin:$TCROOT/usr/bin:$TCROOT/usr/local/bin:$TCROOT/opt/bin:$TCROOT/opt/nanopb/generator-bin:$TCROOT/nrfutil/bin:$TCROOT/opt/zephyr-sdk/arm-zephyr-eabi/bin:$TCROOT/opt/zephyr-sdk/riscv64-zephyr-elf/bin:$PATH"
export LD_LIBRARY_PATH="$TCROOT/lib:$TCROOT/lib/x86_64-linux-gnu:$TCROOT/usr/local/lib:$LD_LIBRARY_PATH"
export PYTHONHOME="$TCROOT/usr/local"
export PYTHONPATH="$TCROOT/usr/local/lib/python3.12:$TCROOT/usr/local/lib/python3.12/site-packages"
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR="$TCROOT/opt/zephyr-sdk"
export NRFUTIL_HOME="$TCROOT/nrfutil/home"

cd ~/ncs/v3.2.4
west build -b native_sim/native/64 ~/repos/Drone/fc -d /tmp/drone_fc_build --pristine
/tmp/drone_fc_build/zephyr/zephyr.exe
```

Överväg att spara env-exporten ovan som ett `source`-bart script
(t.ex. `~/ncs/env.sh`) om du bygger ofta.

**Varför `native_sim/native/64` och inte bara `native_sim`:** standard-
boarden är 32-bitars och kräver `gcc-multilib`/`libc6-dev-i386`, som inte
är installerat på den här maskinen. 64-bitarsvarianten kräver ingen
multilib och är verifierad fungerande.

## Struktur

- `src/main.cpp` — allt just nu. Fyra `K_THREAD_DEFINE`-trådar
  (sensor/estimator/control/mixer) kopplade via `k_msgq`. Varje tråds
  TODO-kommentar pekar på vad som hör hemma där i fas 1 (se
  `../PROJECT_GOALS.md`).

## Nästa steg (fas 1)

1. Sim-brygga: sensor-tråden ska läsa IMU-data från Isaac Lab (`../sim/`)
   istället för att skicka nollor; mixer-tråden ska skriva motor-duty
   dit istället för att bara logga.
2. Estimator: komplementärfilter (eller ground-truth från sim till att
   börja med, för att isolera kontrollproblemet).
3. Control: kaskad-PID (rate → attityd → höjd) mot en hover-setpoint.
