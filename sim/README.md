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
  4x float duty in, offboard-börvärden 24 byte till FC:n, telemetri 56
  byte från FC:n), lockstep, barometermodellen (`Barometer`),
  planerarens sändare (`OffboardLink`), telemetrimottagaren
  (`TelemetryReceiver`) och den skriptade planeraren (`OffboardScript`).
  Inga Isaac-beroenden.
- `flight_record.py`: spelar in en körning (facit + FC:ns telemetri per
  steg) och räknar mätvärden per fas. Se "A/B-jämförelser" nedan.
- `ab_run.py`, `ab_compare.py`: kör en matris av varianter x seeds och
  jämför dem parvis.
- `launch_hover_env.py`: Isaac Lab-scenen med ARL-Robot-1.
- `offboard_send.py`: skickar ett fast offboard-börvärde för hand, för att
  prova OFFBOARD mot Isaac (eller `fake_sim.py --realtime`).
- `fake_sim.py`: vertikal punktmassa med ARL-robotens massa och Isaacs
  motorfördröjning. Räcker för att flyga höjdloopen och uppdraget
  (används av integrationstestet), men inte för attityd. Från början en
  minimal ersättare för att testa protokoll och lockstep
  mot FC:n. Den är verifierad end-to-end (1 motorpaket per fysiksteg, och
  höjden FC:n ser stämmer med sim:ens).
- `course.py` (utkast): generator för hinderbanor. Mittlinjen genereras
  först (raksträckor och bågar, mjuk höjdprofil), sedan läggs moduler
  (port, vägg med fönster, pelarslalom) längs den och utfyllnad utanför
  korridoren. Bestäms av `(seed, svårighetsgrad)` och sparas som JSON.
  Hindren är lådor och cylindrar, som `launch_hover_env.py` spawnar som
  statiska kolliderare (`--course` eller `--course-seed`, se nedan).
- `course_preview.py`: ritar banor ovanifrån och i profil (matplotlib,
  finns i Isaac-venvet), för att bedöma layouten utan Isaac.

```sh
python3 sim/course.py --seed 3 --difficulty 0.5 -o /tmp/bana.json
~/ISAC/.venv/bin/python3 sim/course_preview.py --seeds 0 1 2 3 --difficulty 0.5 -o /tmp/banor.png
~/ISAC/.venv/bin/python3 sim/course_preview.py --seeds 3 --show   # fönster i stället för fil
```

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
sista finns även i `fake_sim.py`, liksom inspelningsflaggorna `--seed`,
`--record`, `--label` och `--stop-when-done` (se "A/B-jämförelser").

`--offboard-altitude <m>` slår på en skriptad planerare i sim-tid
(`bridge.OffboardScript`): `--offboard-vx/--offboard-vy` (m/s, världsram),
`--offboard-yaw-deg` och `--offboard-duration` (s, default 8). Börvärdena
skickas från start och slutar `--offboard-duration` sekunder efter att
FC:n gått till OFFBOARD (enligt telemetrin). Till skillnad från
`offboard_send.py` (väggklocka) flyger då varje körning exakt samma sak.

`fake_sim.py --offboard-altitude <m>` spelar även en enkel planerare: den
skickar ett offboard-börvärde (höjden över marken, hastighet 0) varje steg
mellan `--offboard-start` och `--offboard-end` (sim-sekunder). FC:n går
då HOVER -> OFFBOARD -> HOVER och landar. Integrationstestet
`test_offboard_mission_against_fake_sim` använder det.

```sh
python3 sim/fake_sim.py --duration 26 --offboard-altitude 1.5 --offboard-end 10
```

Mot Isaac skickar `offboard_send.py` börvärdena i stället: hastighet
(`--vx`, `--vy`, världsram), höjd över marken (`--altitude`) och kurs
(`--yaw-deg`) i 50 Hz under `--duration` sekunder (väggklocka) eller tills
Ctrl-C. Starta det före HOVER, annars landar uppdraget efter 5 s hover.
Paket som kommer tidigare ignoreras. När paketen slutar går FC:n tillbaka
till HOVER efter 0,5 s och landar efter 5 s till. Det finns ingen
återkoppling, så en hastighet flyttar drönaren hastighet × tid.

```sh
python3 sim/offboard_send.py --altitude 1.5 --vx 0.5 --yaw-deg 90 --duration 8
```

**Hinderbana:** `--course <fil.json>` spawnar en sparad bana, och
`--course-seed <n>` (med `--course-difficulty`, default 0,5) genererar en
direkt. Hindren är statiska kolliderare i samma färger som
`course_preview.py`, och start- och målplattan är bara visuella. Banan
börjar i origo, där drönaren spawnar. Verifierat 2026-10-13 att en kropp
blir liggande på ett hinder och faller igenom plattorna.

```sh
~/ISAC/.venv/bin/python3 sim/launch_hover_env.py --course-seed 3 --course-difficulty 1.0
```

## A/B-jämförelser

För att avgöra *var* ett fel sitter (regulatorn, attitydfiltret eller
höjdfiltret) flygs samma sak med olika FC-varianter, och mätvärdena
jämförs. Tre delar:

1. **Telemetri från FC:n** (port 5605, `fc/include/drone/telemetry_link.h`):
   läge, börvärden, thrust och filtrens skattningar varje reglersteg. Filtren
   skickas även när regleringen flyger på facit, och flaggorna säger vad den
   använde, så att skattningsfelet syns i alla varianter.
2. **Inspelning** (`flight_record.py`, `--record <katalog>` i båda sim:arna):
   `steps.csv` (ett steg per rad) och `summary.json` med metadata (variant,
   seed, git-revision, argument), händelser och mätvärden. Mätvärdena är
   statistik över hela fasen: medel, RMS, std, p95 och max. RMS går att
   jämföra med en teoretisk σ, och p95 varierar mindre mellan seeds än max.
   Faser: `hover` (utom 1 s insvängning), `offboard`, `brake` (3 s efter
   OFFBOARD, med farten bakåt) och `estimation` (skattningsfelet medan
   motorerna är armerade).
3. **Matris och jämförelse** (`ab_run.py`, `ab_compare.py`): varje variant
   körs med samma seeds. Samma seed ger samma barometerbrus, så skillnaden
   mellan två varianter kan paras seed för seed. Jämförelsen visar medel ±
   std och sämsta över seeds, och sedan parade differenser mot en referens
   med 95 %-konfidensintervall (`*` = intervallet innehåller inte 0).

Diagnosen från `NEXT_STEPS.md` (A = all facit, B = bara attityden från
facit, den vanliga builden och den med mindre barometerbrus):

```sh
fc/scripts/build_ab_variants.sh     # /tmp/drone_ab/{facit,facit_attityd,filter}
python3 sim/ab_run.py --sim isaac --seeds 1-5 --out runs/ab/diag --ref facit \
    --variant facit=/tmp/drone_ab/facit/fc/zephyr/zephyr.exe \
    --variant facit_attityd=/tmp/drone_ab/facit_attityd/fc/zephyr/zephyr.exe \
    --variant filter=/tmp/drone_ab/filter/fc/zephyr/zephyr.exe \
    --variant "filter_baro01=/tmp/drone_ab/filter/fc/zephyr/zephyr.exe --baro-sigma 0.1" \
    -- --spawn-height 0.25 --course-seed 3 --offboard-altitude 1.5 --offboard-vx 0.5 \
       --offboard-yaw-deg 90 --offboard-duration 8
python3 sim/ab_compare.py runs/ab/diag --ref filter   # samma data, annan referens
```

Varje körning startar FC:n och sim:en på nytt och slutar när uppdraget är
klart (`--stop-when-done`). Resultaten hamnar i
`runs/ab/diag/<variant>/seed_<n>/` (även `fc.log` och `sim.log`), och
jämförelsen i `runs/ab/diag/compare.md`. Redan körda körningar hoppas
över, så matrisen kan byggas ut med fler seeds eller varianter. `--sim
fake` kör samma sak mot `fake_sim.py` (bara höjden, ingen GPU).

En körning för hand, utan matrisen:

```sh
/tmp/drone_ab/filter/fc/zephyr/zephyr.exe &
~/ISAC/.venv/bin/python3 sim/launch_hover_env.py --headless --stop-when-done --seed 3 \
    --record runs/manuell --offboard-altitude 1.5 --offboard-vx 0.5
```

**Barometern** (`bridge.Barometer`): sann höjd plus vitt brus och en
långsam drift (Gauss–Markov, τ = 300 s), 25 Hz, omräknad till tryck med
standardatmosfären. Skickas på port 5603 före state-paketet i samma steg,
och ingår inte i lockstep. Fast seed (`--seed`, default 1), så körningarna är
reproducerbara.

`simulation_app.close()` hänger i `close_stage()` (100 % CPU, Isaac Sim 5.1),
så skriptet avslutar med `skip_cleanup=True`.

## Tester

`tests/` körs med pytest (finns i NCS-toolchainen, se
`../fc/scripts/ncs_env.sh`):

- `test_bridge.py`: paketformatet, kontrakt mot FC-sidan (structarna i
  `sim_imu.c` och `sim_baro.c`, portar och kanaler i overlayn, antal
  rotorer, ISA-konstanterna), barometermodellen och lockstep. Ingen FC
  behövs.
- `test_flight_record.py`: inspelningen och mätvärdena på en syntetisk
  flygning med kända fel, jämförelsen (parade differenser) och körskriptets
  argument. Ingen FC behövs.
- `test_course.py`: hinderbanorna. Samma seed ger samma bana,
  JSON-formatet, att inget hinder ligger i flygkorridoren (0,35 m från
  mittlinjen), att linjen inte korsar sig själv, att öppningarna ligger
  på linjen i ordning och att svårighetsgraden gör banan trängre och
  längre. Ingen FC behövs.
- `test_fc_integration.py`: den riktiga FC-binären mot bryggan, inklusive
  uppdraget och varje failsafe (sim:en tystnar, glapp, trasig data i
  luften, lutning), och offboard (uppdraget via OFFBOARD mot
  `fake_sim.py`, inget OFFBOARD före HOVER, trasiga paket kastas),
  telemetrin (ett paket per steg med rätt tid och läge), en inspelad
  flygning och `ab_run.py` från början till slut mot `fake_sim.py`. Hoppas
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

## Sensorer: modellen, vad FC:n använder och avvikelse mot facit

### Vad modellen har (utrett 2026-10-08)

ARL-Robot-1-modellen (`Robots/NTNU/ARL-Robot-1/arl_robot_1.usd` på
Nucleus) har **inga sensorer**. Vid genomgång av alla prims i USD-filen
fanns bara `base_link` och de fyra propellrarna (rigid bodies, fasta joints
mot `base_link`), var och en med visuell geometri och kollisionsgeometri.
Det finns ingen kamera, ingen avståndssensor (ultraljud/ToF/lidar), inget
optiskt flöde och ingen IMU-prim. `ARL_ROBOT_1_CFG` definierar bara
thrusterna, och `activate_contact_sensors=True` slår bara på möjligheten
att lägga till kontaktsensorer.

Alla sensordata räknas därför fram i `launch_hover_env.py` (IMU) och
`bridge.py` (barometer) från simulatorns tillstånd. En avståndssensor nedåt
kan läggas till som en Isaac Lab `RayCaster` (t.ex. i fas 2, ihop med
optiskt flöde från en kamera). Landningsdetekteringen bygger därför på
thrust och vz i stället för markkontakt (se `../fc/README.md`, "Flyglägen
och failsafe"). Isaacs kontaktsensorer skulle bara vara facit, eftersom
det inte finns någon motsvarighet på hårdvaran.

### Vad som används nu

| Storhet | Källa i sim:en | FC:n använder den till | Brus/fel som läggs på |
|---|---|---|---|
| Gyro | poseändringen mellan två steg (5 ms fördröjning) | attitydfiltret | inget |
| Accelerometer | PhysX `body_lin_acc_w`, roterad till kroppsramen | attitydfiltret, höjdfiltret | inget |
| Barometer | `bridge.Barometer`: sann höjd → tryck, 25 Hz | höjdfiltret | σ = 0,5 m vitt brus, 0,3 m drift (τ = 300 s) |
| Roll/pitch | **skattad** (komplementärfilter) | regleringen, failsafe | – |
| Yaw | **skattad** (integrerat gyro, ingen magnetometer) | regleringen | – |
| Höjd, vz | **skattad** (höjdfiltret, sedan 2026-10-08; facit med `CONFIG_DRONE_ALTITUDE_GROUND_TRUTH`) | regleringen, commandern | – |
| Horisontell hastighet | **facit** | hastighetsloopen | inget |
| Position x/y | facit (skickas, används inte) | – | – |

Isaacs IMU har varken brus eller bias. Resultaten nedan är därför bättre
än vad en riktig IMU skulle ge. FC:ns closed-loop-test i C++
(`../fc/tests/control`) lägger på IMU-brus och gyrobias, och är det
pessimistiska komplementet.

### Typisk avvikelse mot facit i Isaac

Från FC-loggen, som skriver största felet per sekund. Uppdraget är arm,
takeoff till 1 m, hover 5 s och landning. Höjdsiffrorna är uppmätta i
skuggläge (regleringen på facit).

| Skattning | Uppmätt avvikelse | Kommentar |
|---|---|---|
| Roll/pitch | 0–4 mrad (2026-10-02, 2026-10-08) | Första sekunden upp till ca 390 mrad: spawn-fallet (5 cm) innan filtret riktat in sig. Det är rättat långt före arm. |
| Yaw | konstant ca −48 mrad | Förskjutning från inriktningen vid start. Driver inte, eftersom gyrot är biasfritt i Isaac. |
| Höjd (skuggläge), brusfri barometer | hover 2–3 mm, takeoff ≤ 7 mm, på marken ≤ 8 mm | Visar att prediktionen med accelerometern stämmer med Isaac. |
| vz (skuggläge), brusfri barometer | hover 3–5 mm/s, takeoff ≤ 22 mm/s, touchdown 83 mm/s | Vid touchdown fångar PhysX-accelerometern (en sampling per steg) inte hela kontaktstöten. Läker inom 1–2 s. |
| Höjd (skuggläge), σ = 0,5 m | 100–350 mm (snitt ≈ 220 mm) | Teoretiskt σ_h ≈ 12 cm vid ω = 0,7 (`../fc/src/altitude.hpp`), så max per sekund blir 1,5–3σ. |
| vz (skuggläge), σ = 0,5 m | 60–200 mm/s (snitt ≈ 150 mm/s) | Teoretiskt σ_vz ≈ 8 cm/s. |
| Accelerometerbias (skattad) | brusfri −4…+3 mm/s², σ = 0,5 m −35…+26 mm/s² | Ingen systematisk avvikelse: Isaacs accelerometer har ingen bias. |

Samma flygning mot `fake_sim.py` ger nästan identiska siffror, vilket är
vad integrationstestet kontrollerar (`test_altitude_shadow_during_mission`).

## Vad som INTE är gjort än

- Ingen positionsreglering: FC:n håller hastigheten i x/y nära 0 men
  inte positionen, så drönaren kan glida lite under transienter.
