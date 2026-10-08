# sim — Isaac Lab-sidan

Kör med det redan installerade Isaac Lab-venvet:

```sh
~/ISAC/.venv/bin/python3 sim/launch_hover_env.py
```

Snabbtest av bryggan utan Isaac/GPU (vertikal punktmassa, startar direkt):

```sh
python3 sim/fake_sim.py --duration 5
```

## Filer

- `bridge.py`: wire-protokollet (state 72 byte ut, barometer 12 byte ut,
  4x float duty in), lockstep och barometermodellen (`Barometer`). Inga
  Isaac-beroenden.
- `launch_hover_env.py`: Isaac Lab-scenen med ARL-Robot-1.
- `fake_sim.py`: vertikal punktmassa med ARL-robotens massa och Isaacs
  motorfördröjning. Räcker för att flyga höjdloopen och uppdraget
  (används av integrationstestet), men inte för attityd. Från början en
  minimal ersättare för att testa protokoll och lockstep
  mot FC:n. Den är verifierad end-to-end (1 motorpaket per fysiksteg, och
  höjden FC:n ser stämmer med sim:ens).

**Status: verifierad headless mot FC:n (2026-10-01).** Med varm cache
startar den på ca 6 s och tar ca 2,7 GB RAM och 2,4 GB VRAM. Första
körningen laddar ner NTNU ARL-Robot-1-modellen från NVIDIAs publika
cloud-Nucleus, så internet krävs då.

```sh
~/ISAC/.venv/bin/python3 sim/launch_hover_env.py --headless --max-steps 500  # utan fönster
~/ISAC/.venv/bin/python3 sim/launch_hover_env.py                             # med fönster
```

Övriga flaggor: `--spawn-height <m>` (default 0,3), `--zero-g`
(gravitationen avstängd, används av FC:ns motortest), `--baro-sigma <m>`
(barometerbrus, default 0,5) och `--baro-drift <m>` (default 0,3). De två
sista finns även i `fake_sim.py`.

**Barometern** (`bridge.Barometer`): sann höjd plus vitt brus och en
långsam drift (Gauss–Markov, τ = 300 s), 25 Hz, omräknad till tryck med
standardatmosfären. Skickas på port 5603 före state-paketet i samma steg,
och ingår inte i lockstep. Fast seed, så körningarna är reproducerbara.

`simulation_app.close()` hänger i `close_stage()` (100 % CPU, Isaac Sim 5.1),
så skriptet avslutar med `skip_cleanup=True`.

## Tester

`tests/` körs med pytest (finns i NCS-toolchainen, se
`../fc/scripts/ncs_env.sh`):

- `test_bridge.py`: paketformatet, kontrakt mot FC-sidan (structen i
  `sim_imu.c`, portar och kanaler i overlayn, antal rotorer) och
  lockstep. Ingen FC behövs.
- `test_fc_integration.py`: den riktiga FC-binären mot bryggan, inklusive
  uppdraget och varje failsafe (sim:en tystnar, glapp, trasig data i
  luften, lutning). Hoppas
  över om inte `DRONE_FC_EXE` är satt.

```sh
../fc/scripts/run_integration.sh   # bygger FC:n och kör allt
```

## Vad den gör

- Spawnar NTNU ARL-Robot-1 (`isaaclab_assets.robots.arl_robot_1.ARL_ROBOT_1_CFG`)
  — en quadcopter med fyra individuellt styrbara rotorer
  (isaaclab_contrib `Multirotor`/`ThrusterCfg`), valdes istället för
  Bitcraze Crazyflien eftersom Isaac Labs eget Crazyflie-exempel bara
  applicerar redan hopräknad total thrust+moment, inte fyra separata
  rotor-kommandon.
- Startar UDP-bryggan (`bridge.SimBridge`): tar emot motor-duty
  (4x float, 0..1) på port 5602 och skickar IMU-data plus ground truth
  (kvaternion, gyro, accel, position, hastighet, tid) till port 5601 varje
  fysiksteg (100 Hz). När FC:n har svarat körs sim:en i lockstep, alltså
  ett steg per motorpaket.
- Gyro och hastighet räknas från poseändringen mellan två steg, inte från
  PhysX hastighetstillstånd. När drönaren står på marken rapporterar
  PhysX restvärden från kontaktlösaren (ca 34/14/−18 mrad/s och vz 23
  mm/s) fast posen är helt konstant, vilket fick FC:ns attitydfilter att
  skatta en falsk gyrobias och yaw att driva. Poseskillnaden ger 0 i vila
  och samma värden i luften, med 5 ms fördröjning. Accelerometern tas
  fortfarande från PhysX (stämmer i vila: (0, 0, 9,81)).

## Rotorlayout (ARL-Robot-1)

Motorindex i duty-paketet följer `thruster_names`: `back_left_prop`,
`back_right_prop`, `front_left_prop`, `front_right_prop`. Skriptet
skriver ut ordningen vid start, så kontrollera den. Om man läser
`allocation_matrix` baklänges (rad 3 = τx = y·F, rad 4 = τy = −x·F,
rad 5 = yaw) får man den här layouten i kroppsramen:

| idx | namn        | x [m]  | y [m]  | yaw-moment |
|-----|-------------|--------|--------|------------|
| 0   | back_left   | +0.13  | −0.13  | −0.07·F    |
| 1   | back_right  | −0.13  | −0.13  | +0.07·F    |
| 2   | front_left  | −0.13  | +0.13  | −0.07·F    |
| 3   | front_right | +0.13  | +0.13  | +0.07·F    |

Namnen stämmer alltså inte med en FLU-kroppsram (x fram, y vänster).
FC:ns mixer (`../fc/src/airframe.hpp`) bygger därför på matrisen, inte på
namnen. Isaac applicerar `allocation_matrix @ thrust` som kraft och moment
i kroppsramen vid tyngdpunkten, så matrisen *är* dynamiken.

Layouten och tecknen är verifierade dynamiskt med FC:ns motortest
(`--zero-g`, se `../fc/README.md`, "Tester").

Fysikaliska data som skriptet skriver ut vid start: massa 1,240 kg och
tröghet för rot-länken (diagonal) ≈ 0,013 / 0,014 / 0,013 kg·m².

## Vad som INTE är gjort än

- Ingen positionsreglering: FC:n håller hastigheten i x/y nära 0 men
  inte positionen, så drönaren kan glida lite under transienter.
