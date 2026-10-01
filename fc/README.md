# fc — Zephyr flight controller (native_sim)

Fas 1-skelett: fyra trådar (sensor → estimator → control → mixer)
kopplade via `k_msgq`. Sensor- och mixer-trådarna pratar med sim:en via
två "fake drivers" bakom Zephyrs sensor- och PWM-API:er. Estimatorn
skickar ground truth vidare, och control är fortfarande en stub (noll
thrust). Verifierad byggbar/körbar under `native_sim/native/64` och
end-to-end i lockstep mot både `../sim/fake_sim.py` och Isaac Lab
(`../sim/launch_hover_env.py --headless`).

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
/tmp/drone_fc_build/fc/zephyr/zephyr.exe
```

NCS bygger med sysbuild, så binären hamnar under `fc/` i build-katalogen.
`--stop_at=<sekunder>` stoppar binären efter angiven tid.

## Köra mot sim

Starta FC-binären, sedan sim:en (vilken ordning som helst fungerar):

```sh
/tmp/drone_fc_build/fc/zephyr/zephyr.exe
python3 ~/repos/Drone/sim/fake_sim.py --duration 5       # snabbtest, ingen GPU
~/ISAC/.venv/bin/python3 ~/repos/Drone/sim/launch_hover_env.py  # Isaac Lab
```

FC:n loggar attityd, höjd och vz en gång per sim-sekund. Protokoll och
lockstep beskrivs i `../sim/bridge.py`.

Överväg att spara env-exporten ovan som ett `source`-bart script
(t.ex. `~/ncs/env.sh`) om du bygger ofta.

**Varför `native_sim/native/64` och inte bara `native_sim`:** standard-
boarden är 32-bitars och kräver `gcc-multilib`/`libc6-dev-i386`, som inte
är installerat på den här maskinen. 64-bitarsvarianten kräver ingen
multilib och är verifierad fungerande.

## Struktur

- `src/main.cpp`: applikationen. Fyra `K_THREAD_DEFINE`-trådar kopplade
  via `k_msgq`. Sensor-tråden väcks av IMU:ns `SENSOR_TRIG_DATA_READY`,
  så hela pipelinen går i takt med sim:ens fysiksteg. Koden pratar bara
  med alias `imu0` och `zephyr,user`-`pwms` i devicetree.
- `drivers/sim_imu.c` (`drone,sim-imu`): tar emot sim-state över UDP.
  Ger accel/gyro/attityd via standardkanaler och ground truth via extra
  kanaler i `include/drone/sim_imu.h`.
- `drivers/sim_pwm.c` (`drone,sim-pwm`): skickar motor-duty
  (pulse/period) över UDP när sista kanalen skrivs.
- `boards/native_sim_native_64.{overlay,conf}`: kopplar in sim-drivrutinerna
  och host-sockets (NSOS) bara för native_sim. Vid portning byts de här
  mot en riktig board-overlay, och applikationskoden rörs inte.
- `dts/bindings/`, `Kconfig`: bindings och Kconfig för drivrutinerna.

## Nästa steg (fas 1)

1. Mixer: riktig X-mixer härledd från ARL-robotens `allocation_matrix`
   (se `../sim/README.md`).
2. Control: kaskad-PID (rate → attityd → höjd) mot en hover-setpoint, med
   dt från `state.timestamp_us` (sim-tid).
3. Estimator: komplementärfilter på accel/gyro, som ersätter ground truth.
