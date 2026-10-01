# Drone — projektmål

## Vision

Bygga en egen flight controller (FC) från grunden, primärt som ett
simuleringsprojekt för att täppa kunskapsluckor inom embedded systems,
kontrollteori och robotik-autonomi. Inget fysiskt bygge planerat just nu —
all utveckling och validering sker i simulering.

## Beslut som är tagna

- **Språk:** C++ (embedded-vänlig delmängd — ingen heap-allokering, inga
  exceptions/RTTI i kontrollloopen)
- **RTOS:** Zephyr, byggt/kört via `native_sim` (host-binär, ingen hårdvara
  krävs). Valt över FreeRTOS för mer idiomatiskt C++-stöd, modernare
  build-system (CMake + Kconfig + devicetree) och starkare
  branschrelevans för CV:t.
- **Simulator:** Isaac Lab / Isaac Sim (redan installerat, se nedan)
- **Ingen fysisk hårdvara** just nu — arkitekturen ska ändå hållas
  porteringsbar (se "Porteringsstrategi" nedan)

## Faser

### Fas 0 — Infrastruktur (pågående)
Repo-scaffolding, byggkedja verifierad, projektstruktur på plats.

### Fas 1 — Hover-loop
Zephyr-FC (native_sim) kör kaskad-PID (rate → attityd → höjd) mot en
Isaac Lab-simulering av en quadcopter. Mål: arm → takeoff till hover-höjd →
hold → land → disarm, helt i simulering. FC och sim kopplas ihop via en
bro (socket eller motsvarande IPC) mellan `fc/` och `sim/`.

### Fas 2 — Perception + ROS2
ROS2-lager läggs till på "companion computer"-sidan (inte på FC:n).
Isaac Sims depth-/kamerasensorer exponeras som ROS2-topics. Egen
byggnadsklots för occupancy/costmap från djupdata.

**Inför fas 2 — överväg Isaac-uppgradering** (utrett 2026-10-01):
- Isaac Sim 6.x har bättre ROS 2 Jazzy-stöd (Python 3.12) och fixar i
  `SimulationApp.close()` (`close_stage_async`, GIL-deadlock NVBug 5948099,
  shutdown-watchdog). Vi har idag ett hängande `close()` på 5.1 som går
  runt med `close(skip_cleanup=True)` i `sim/launch_hover_env.py`.
- Kräver Isaac Lab 3.0 (var bara beta/EA vid utredningen: stor
  arkitekturomläggning, Python 3.12, nytt venv). Kolla att
  `isaaclab_contrib`-multirotorn (ARL-Robot-1) finns kvar och hur API:t ser ut.
- Kolla läget på isaac-sim/IsaacSim#729 (livelock i `update()`/`close()` på
  Blackwell-GPU:er som vår RTX 5070, öppen på 6.0.1). Om den fortfarande är
  öppen löser uppgraderingen inte nödvändigtvis vårt hängande.
- Undvik alpha-releaser (t.ex. 7.0.0a1) som bas.

### Fas 3 — Autonom hinderbana (MPC)
MPC som lokal planerare/undvikare, körs som ROS2-nod, tar
djupdata-baserade hinder-constraints + ett målkoordinat, publicerar
velocity/attityd-setpoints ner till FC:ns befintliga kaskad-PID. Ev. YOLO
för specifika markörer/portar i banan (komplement till, inte ersättning
för, djupbaserat undvikande).

### Fas 4 — Stretch: RL-jämförelse
Träna en RL-policy (Isaac Lab, rsl-rl/skrl redan installerat) för samma
hinderbana, jämför med MPC-lösningen. Inte en förutsättning för fas 3.

## Icke-mål

- Ingen fysisk drönare byggs inom överskådlig tid (budget)
- Ingen egen VLM/LLM tränas — för dyrt att träna, för långsamt för
  realtidsloopen. Eventuell användning av en färdigtränad modell hör i så
  fall hemma på uppdragsnivå, inte i kontroll-/undvikande-loopen.
- GA används inte som online-beslutsfattare (fel verktyg för realtid) —
  möjlig framtida roll: offline-tuning av kontroller-gains.

## Porteringsstrategi (för den dag hårdvara blir aktuellt)

FC-koden ska bara prata med Zephyrs `sensor`- och `pwm`-API:er, aldrig
direkt mot register eller mot sim-bryggan. Sim-kopplingen ligger bakom en
tunn "fake driver". Då blir porting till riktig MCU i huvudsak: ny
board/devicetree-fil + riktig sensor-/PWM-driver + säkerhetslager
(failsafe, watchdog, armerings-switch) — kontrollogiken, RTOS-strukturen
och state machine rör man inte.

## Installerad miljö (verifierad 2026-09-29)

- **Isaac Lab 2.3.2 / Isaac Sim 5.1.0** i `~/ISAC/.venv` (Python 3.11 via
  uv). Torch 2.7.0+cu128, gymnasium, rsl-rl-lib, skrl — RL-stacken finns
  redan för fas 4. ROS2-bridge-extensions (`isaacsim.ros2.bridge` m.fl.)
  finns installerade, men ingen ROS2-distro är installerad på systemet
  ännu (behövs i fas 2 — kolla Isaac Sim 5.1:s dokumentation för
  kompatibel distro, troligen Humble eller Jazzy).
- **Nordic Connect SDK v3.2.4** i `~/ncs/v3.2.4`, med Zephyr 4.2.99 och en
  fristående toolchain (`~/ncs/toolchains/2ac5840438`) som inkluderar
  ninja, dtc, cmake, och `zephyr-sdk` (arm-zephyr-eabi + riscv64-zephyr-elf
  cross-korskompilatorer — dvs. hårdvaruportering är inte blockerad av
  verktyg den dagen det blir aktuellt).
- **native_sim-caveat:** standardboarden `native_sim` (32-bit) kräver
  `gcc-multilib`/`libc6-dev-i386` som inte är installerat. Använd istället
  `native_sim/native/64` — verifierad byggbar och körbar (`west build -b
  native_sim/native/64 ...`), se `fc/README.md`.
- **NCS/`PYTHONPATH`-fälla:** `~/.bashrc` satte tidigare `PYTHONPATH` mot
  NCS-toolchainens Python 3.12-paket i *varje* terminal, vilket fick Isaac
  Sim (Python 3.11-venv) att krascha vid uppstart (fel numpy laddades).
  Fixat: exporten ligger nu i en opt-in-funktion, kör `ncs-shell` i
  terminalen innan du använder `west`/`nrfutil` — annars är miljön ren.
- GPU: RTX 5070, drivrutin OK, CUDA 13.0 (driver-sidan; Isaac Lab-venvet
  har egna CUDA 12.8-hjul via torch).
