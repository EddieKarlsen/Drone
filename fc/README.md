# fc — Zephyr flight controller (native_sim)

Fas 1-skelett: fyra trådar (sensor → estimator → control → mixer)
kopplade via `k_msgq`. Sensor- och mixer-trådarna pratar med sim:en via
två "fake drivers" bakom Zephyrs sensor- och PWM-API:er. Estimatorn
skickar ground truth vidare, och mixern är klar och verifierad i Isaac.
Commandern (state machine och failsafe) och kaskadregulatorn är
inkopplade, och fas 1-uppdraget (arm, takeoff till 1 m, hover, land,
disarm) flyger i Isaac Lab (`../sim/launch_hover_env.py --headless`) och
mot `../sim/fake_sim.py`.

**Verifierat i Isaac 2026-10-02** (headless, `--max-steps 2200`), med
attityden från komplementärfiltret: hela uppdraget utan failsafe.
Höjdfel i hover under 2 mm efter insvängningen, skattningsfel roll/pitch
0–4 mrad mot facit, horisontell hastighet inom ±36 mm/s och hover-thrust
12,17 N (= m·g).

Attityden skattas från gyro och accelerometer, och höjd och vz från
accelerometer och barometer (höjdfiltret). Filtret loggar sitt fel mot
facit en gång per sekund (`höjdfilter: ...`). Horisontell hastighet kommer
fortfarande från sim:ens ground truth (på hårdvara: GPS eller optiskt
flöde). `CONFIG_DRONE_ALTITUDE_GROUND_TRUTH=y` tar höjden från facit i
stället, och filtret körs då i skuggläge (`höjdfilter (skugga): ...`).

FC:n armar först när höjdfiltret är initierat (1 s barometer) och
sensorerna sedan varit friska i 1 s, alltså ca 2 s efter första samplet.
Med barometerbrus σ = 0,5 m är hover-höjden osäker på ungefär ±0,3 m
(markreferensen vid arm plus skattningsfelet i luften).
Vilka sensorer drönarmodellen har (inga), varifrån varje storhet kommer och
hur mycket skattningarna typiskt avviker från facit i Isaac står i
`../sim/README.md`, "Sensorer".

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
- `src/airframe.hpp`: rotorgeometri, massa, tröghet och thrust→duty
  (ESC-modellen) för ARL-Robot-1. Det är bara den här filen som ändras för
  en annan drönare.
- `src/mixer.hpp/.cpp`: kraft/moment → thrust per rotor, som pseudoinversen
  av effektivitetsmatrisen. Om något mättas behålls momentet (attityden)
  och total thrust offras. Mixern är ren C++ utan Zephyr-beroenden.
- `src/flight_control.hpp/.cpp`: kaskaden. Höjd (P → vz, PI → thrust med
  m·g och lutningskompensation), horisontell hastighet (PI → roll/pitch),
  attityd (P → rate) och rate (PID → moment). Gains i `default_config()`.
- `src/estimator.hpp/.cpp`: komplementärfilter (Mahony) för attityden,
  med biasskattning, accel-grind, snabb inriktning vid start och
  accelerationskompensation (`CONFIG_DRONE_ATTITUDE_ACCEL_COMP`, på som
  standard): accelerometern jämförs med den förväntade specifika kraften,
  med den horisontella accelerationen deriverad ur hastigheten
  (`HorizontalAccel`).
  Begränsningarna (yaw utan magnetometer, accelerometern på en multirotor
  i luften) står i headern. `CONFIG_DRONE_ATTITUDE_GROUND_TRUTH` tar
  attityden från facit i stället, för felsökning. Estimator-tråden loggar
  skattningsfelet mot facit en gång per sekund.
- `src/altitude.hpp/.cpp`: komplementärfilter av tredje ordningen för
  höjd, vz och accelerometerbias (accelerometer + barometer), med
  innovationsgrind och återställning efter glapp. Gains och brusanalys
  står i headern. Initieras från medelvärdet av 1 s barometer. Körs i
  estimator-tråden och ger regleringen höjd och vz.
- `src/state.hpp`: `StateEstimate`, `quat_to_euler` och `world_up_in_body`.
- `src/commander.hpp/.cpp`: flyglägen (DISARMED, IDLE, TAKEOFF, HOVER,
  OFFBOARD, LAND, FAILSAFE), failsafe och fas 1-uppdraget. Diagram och regler står
  överst i headern. Ren C++.
- `src/offboard.hpp/.cpp`: offboard-börvärden från planeraren. Kastar
  NaN/inf, begränsar fart (2 m/s) och höjd (0,3–5 m över marken), wrappar
  yaw och avgör timeout (0,5 s) i FC:ns egen tid. Ren C++.
- `src/pid.hpp/.cpp`: PID för kaskaden. Anti-windup, D på mätvärdet med
  valfritt lågpass, börvärdesvikt på P-delen (2-DOF), skydd mot NaN,
  dt ≤ 0 och glapp. Ren C++.
- `analysis/stability.py`: stabilitetsanalys av kaskaden (Laplace,
  frekvensplanet) med gainerna inlästa ur koden. Se "Stabilitetsanalys".
- `tests/`: ztest-sviter, se "Tester".
- `scripts/run_tests.sh`: kör enhetstesterna med twister och sanitizers.
- `scripts/run_integration.sh`: bygger FC:n med sanitizers och kör
  `../sim/tests` mot den.
- `scripts/build_ab_variants.sh`: bygger FC:n med all facit, bara
  attityden från facit och utan facit, för `../sim/ab_run.py`.
- `scripts/ncs_env.sh`: NCS-miljön (`source fc/scripts/ncs_env.sh` för
  att få `west` och toolchainens `python3` med pytest i skalet).
- `drivers/sim_imu.c` (`drone,sim-imu`): tar emot sim-state över UDP.
  Ger accel/gyro/attityd via standardkanaler och ground truth via extra
  kanaler i `include/drone/sim_imu.h`.
- `drivers/sim_baro.c` (`drone,sim-baro`): tar emot tryck över UDP
  (25 Hz, utanför lockstep) och ger `SENSOR_CHAN_PRESS` i kPa. Ger
  `-ENODATA` från `sample_fetch` när inget nytt sampel har kommit.
- `drivers/offboard_udp.c` (`CONFIG_DRONE_OFFBOARD_UDP`, port 5604): tar
  emot offboard-paket och lägger dem i `offboard_msgq`
  (`include/drone/offboard_link.h`). Bara transport, ingen tolkning. På
  hårdvara byts den mot en UART-länk som fyller samma kö.
- `drivers/telemetry_udp.c` (`CONFIG_DRONE_TELEMETRY_UDP`, port 5605):
  skickar ett telemetripaket per reglersteg till sim:en (läge, börvärden,
  thrust och filtrens skattningar, `include/drone/telemetry_link.h`).
  Används för inspelning och A/B-jämförelser (`../sim/README.md`). Ingen
  lyssnare är ok.
- `drivers/sim_pwm.c` (`drone,sim-pwm`): skickar motor-duty
  (pulse/period) över UDP när sista kanalen skrivs.
- `boards/native_sim_native_64.{overlay,conf}`: kopplar in sim-drivrutinerna
  och host-sockets (NSOS) bara för native_sim. Vid portning byts de här
  mot en riktig board-overlay, och applikationskoden rörs inte.
- `dts/bindings/`, `Kconfig`: bindings och Kconfig för drivrutinerna.

## Stabilitetsanalys

`analysis/stability.py` ställer upp kaskaden (rate → attityd → hastighet,
och vz → höjd) som överföringsfunktioner med gainerna ur `default_config()`
och trögheten ur `airframe.hpp`. Analysen följer alltså koden. Motorerna
modelleras med samma fördröjning åt båda hållen (Isaac: 65 ms upp och 5 ms
ner, så modellen är pessimistisk), och 20 ms tidsfördröjning för samplingen
och gyrot. För varje loop skrivs överkorsning, fasmarginal,
förstärkningsmarginal, känslighetstopp Ms och fördröjningsmarginal ut.
Stabiliteten avgörs av de slutna polerna. Analysen görs nominellt, i ett
värsta fall (motor τ = 100 ms, +20 % massa och tröghet, 30 ms fördröjning)
och med en parameter ändrad i taget. Kräver numpy och scipy:

```sh
~/ISAC/.venv/bin/python3 fc/analysis/stability.py           # kodens gains
~/ISAC/.venv/bin/python3 fc/analysis/stability.py --kp-att 3 1.5 --step
```

Kör den i ett skal utan `ncs-shell` (NCS-miljöns `PYTHONPATH` krockar med
Isaac-venvet). `--step` ger hastighetsloopens stegsvar, som förutsade
Isaacs översläng i OFFBOARD (18 %) exakt.

**Analysen 2026-10-15** visade att attitydloopen låg för nära rate-loopen
(5,5 mot 7,8 rad/s, tumregeln är minst 3 gånger). Rate-loopen begränsas av
motorfördröjningen. I värsta fallet var attitydloopen nästan odämpad
(fasmarginal 9°) och hastighetsloopen instabil. Closed-loop-testet med
samma modellfel (`test_closed_loop_offboard_goto_worst_case`) bekräftade
det: drönaren svängde upp sig till 49° lutning. Attityd-kp sänktes därför
från 4 till 3 (yaw 2 → 1,5). Nominella marginaler därefter:

| loop | ω_c | fasmarginal | förstärkningsmarginal | Ms |
|---|---|---|---|---|
| rate roll/pitch | 8 rad/s | 47° | 20 dB | 1,4 |
| attityd roll/pitch | 4 rad/s | 67–70° | 11 dB | 1,7 |
| attityd yaw | 2 rad/s | 71° | 11 dB | 1,7 |
| hastighet x/y | 1,4 rad/s | 53° | 12 dB | 1,4 |
| vz / höjd | 4,9 / 2,4 rad/s | 55° / 64° | 20 / 12 dB | 1,4 / 1,6 |

I värsta fallet är alla loopar stabila (attityd 38°). Priset är en
långsammare attitydloop: hastighetsöverslängen ökar nominellt från 18 till
22 % i modellen.

Överslängen vid ett hastighetssteg kommer från PI:ns nolla (−ki/kp =
−1/3 rad/s, långt under överkorsningen), inte från stabiliteten. En ramp
eller ett lågpass på börvärdet hjälper därför nästan inte (18 % med ramp i
modellen). Hastighetsloopen har i stället börvärdesvikt b = 0,7
(`pid::Config::setpoint_weight`): P-delen ser bara 0,7 av börvärdet, medan
I-delen ser hela felet. Återkopplingen, och därmed stabiliteten och
störningsdämpningen, är oförändrad. Överslängen går från 22 till 0 % i
modellen (`--b` sveper vikten), och 90 % av farten nås efter 1,6 s i
stället för 1,0 s. Closed-loop-testet: maxfart 1,86 → 1,51 m/s mot
planerarens gräns 1,5. I Isaac (3 seeds, `runs/ab/setpoint_weight/`,
parat mot kp 3 utan vikt): översläng i OFFBOARD 27 → 9 %, fart bakåt vid
inbromsningen 105 → 4 mm/s, max lutning 75 → 59 mrad. Hastighetsfelet
(RMS) ökar något (+9 mm/s, inte signifikant), eftersom farten byggs upp
långsammare. Även farten i hover går ner (68 → 43 mm/s), eftersom hover-
fasen efter OFFBOARD börjar med ett steg i börvärdet till 0. `sim/tests/test_stability_analysis.py` håller
marginalerna och överslängen som regressionsskydd.

## Kompilatorflaggor

Vår egen kod (app-target, drivrutinerna och testerna) byggs med en
defensiv uppsättning varningar från `cmake/strict_warnings.cmake`, och
`CONFIG_COMPILER_WARNINGS_AS_ERRORS` gör dem till fel. Några exempel:
`-Wextra -Wshadow -Wconversion -Wsign-conversion -Wfloat-equal
-Wdouble-promotion -Wold-style-cast -Wnull-dereference -Wswitch-enum
-Wstack-usage=512 -Wvla`. Zephyrs headers markeras som system-headers
för vår target, annars ger de ett par hundra varningar som inte är våra.

Undantag som är medvetna: `K_THREAD_DEFINE` i `main.cpp` och
`#include <zephyr/ztest.h>` i testerna stänger lokalt av
`-Wold-style-cast`, eftersom casten sker inne i Zephyrs makron.

`prj.conf` slår dessutom på körtidsskydd: `CONFIG_ASSERT` (kernel-asserts),
`CONFIG_STACK_SENTINEL` (stacköverskrivning upptäcks vid kontextbyte) och
`CONFIG_STACK_CANARIES` (`-fstack-protector`).

Obs: på native_sim kör Zephyr-trådarna på värdens pthread-stackar, så
stackskydden och Zephyrs thread analyzer (finns inte för `ARCH_POSIX`)
säger lite där. Stackbudgeten kontrolleras i stället statiskt med
`-Wstack-usage=512` per funktion. Hela anropskedjor kan mätas med
`-DEXTRA_CXXFLAGS=-fstack-usage` (`.su`-filerna i build-katalogen).

## Tester

Enhetstesterna använder ztest och körs med twister som native_sim-binärer,
med AddressSanitizer och UndefinedBehaviorSanitizer. Varningar räknas som
fel (`CONFIG_COMPILER_WARNINGS_AS_ERRORS`). Skriptet sätter själv upp
NCS-miljön:

```sh
fc/scripts/run_tests.sh                  # alla sviter
fc/scripts/run_tests.sh -s drone.fc.pid  # en svit
```

- `tests/mixer/`: mixern (invers, tecken, desaturering).
- `tests/estimator/`: filtret (initiering, stöt vid start, snabb
  inriktning, gyro följer rotation, konvergens mot accelerometern,
  biasskattning och dess gräns, accel-grind, ogiltiga indata) och
  accelerationskompensationen (lutningen står kvar i konstant acceleration
  i sidled, utan kompensation dras den mot plant, a_w = 0 ger samma som
  utan, NaN ignoreras) samt derivatan ur hastigheten.
- `tests/altitude/`: höjdfiltret (initiering, stigning utan eftersläpning,
  rotation till världsramen, konvergens, biasskattning och dess gräns,
  brus mot analysen, grind, återställningar, ogiltiga indata).
  Mutationskontrollerat.
- `tests/control/`: kaskaden (tecken, gränser, lutningskompensation,
  yaw-wrap, reset, NaN). Innehåller också ett closed-loop-test som flyger
  hela uppdraget genom den riktiga commandern, regulatorn och mixern mot
  en 6-DOF-modell med Isaacs motorfördröjning och störmoment. Det körs
  både nominellt och med en avvikande modell (+20 % massa, långsammare
  motorer, större störning), och båda fallen även med filtret i loopen
  (modellens IMU med brus och, i det robusta fallet, gyrobias). Tre
  fall har även höjdfiltret i loopen (barometer brusfri, σ = 0,5 m, och
  robust med drift), och skriver ut höjdskattningens fel och tiderna för
  arm, landning, touchdown och disarm. Fyra closed-loop-tester flyger i
  OFFBOARD: en planerare med facit flyger till en punkt 3,6 m bort och
  0,5 m upp med kursen 90°, utan och med filtren i loopen, med filtren men
  utan accelerationskompensation, och i stabilitetsanalysens värsta fall
  (långsamma motorer, +20 % massa och tröghet, 20 ms fördröjning; modellen
  har fördröjning och tröghetsfel för det). Två tester
  flyger barometerscenarierna (nominellt och robust) med 20 seeds för
  bruset, skriver ut fördelningen (medel, p95, sämsta) av höjdfel,
  höjdskattningens RMS och glidning, och kräver att varje seed klarar
  gränserna. Uppmätt 2026-10-15: höjdskattningens RMS i snitt 122 mm (teori
  σ_h ≈ 12 cm), och glidningen i det robusta fallet 541/640/664 mm
  (medel/p95/sämsta). Enkeltestets gräns på 0,6 m var alltså satt efter en
  enda seed.
- `tests/commander/`: arm-villkor, takeoff/landning och
  landningsdetekteringen (oberoende av höjden, tål vz-brus), varje failsafe
  (timeout, glapp, NaN, lutning), att failsafe låser sig och att
  uppdraget aldrig armar om. OFFBOARD: bara från HOVER med börvärde,
  tillbaka till HOVER när börvärdena tar slut, landning och failsafe
  därifrån, och att uppdraget lämnar över och tar tillbaka. Mutationskontrollerade som PID:en.
- `tests/offboard/`: offboard-mottagaren (giltighet, timeout, kastade
  paket, fart- och höjdgräns, yaw-wrap). Mutationskontrollerad.
- `tests/pid/`: PID:en (P/I/D var för sig, anti-windup, D på mätvärdet,
  D-filter, börvärdesvikt, skydd mot NaN, dt ≤ 0 och glapp). Den innehåller också ett
  closed-loop-test av rate-loopen mot en modell med drönarens tröghet,
  motorfördröjning och ett störmoment.

Testerna är kontrollerade med mutationer: varje skydd i `pid.cpp` som
tas bort får minst ett test att fallera.

Obs: `zassert_within(a, ...)` utvärderar `a` två gånger. Anropa aldrig
något med sidoeffekter (t.ex. `update()`) inuti det. Använd `assert_near`
i `tests/pid/src/main.cpp`.

Coverage (gcovr, HTML-rapport i `/tmp/drone_twister_cov/coverage/`):

```sh
TWISTER_OUT=/tmp/drone_twister_cov fc/scripts/run_tests.sh --coverage --coverage-tool gcovr --coverage-basedir ~/repos/Drone/fc
```

Senast (2026-10-02): 100 % av raderna och 95 % av grenarna i `src/`. Det
som saknas är avrundningsskydd som inte går att nå och grenar som
sanitizern lägger in.

### Integrationstester

`run_integration.sh` bygger den riktiga FC-binären med ASan, UBSan och
`-fsanitize=float-cast-overflow` och kör sedan alla pytest-tester i
`../sim/tests` mot den. Testet spelar sim och kontrollerar varje paket:
lockstep 1:1, giltig duty i [0, 1], att ogiltiga paket (NaN/inf/för
stora värden) kastas och att FC:n klarar extrem men giltig data. Hela
uppdraget flygs på höjdfiltret mot `fake_sim.py`, både utan barometerbrus
(skattningsfel under 20 mm) och med σ = 0,5 m. FC:n får inte arma utan
barometer. Telemetrin, inspelningen och `ab_run.py` testas också.
Ett sanitizer-fynd i FC-loggen räknas som fel. Portarna 5601–5605
måste vara lediga.

```sh
fc/scripts/run_integration.sh
```

Allt på en gång (ca 2,5 min, mest integrationssviten): `fc/scripts/run_tests.sh && fc/scripts/run_integration.sh`.

Motortest mot Isaac verifierar att mixern, rotorlayouten och tecknen
stämmer i hela kedjan. FC:n ger korta pulser av roll-, pitch- och
yaw-moment och sedan thrust, och loggar ändringen i gyro och vz:

```sh
west build -b native_sim/native/64 ~/repos/Drone/fc -d /tmp/drone_fc_mt --pristine -- -DEXTRA_CONF_FILE=mixer_test.conf
/tmp/drone_fc_mt/fc/zephyr/zephyr.exe
~/ISAC/.venv/bin/python3 ~/repos/Drone/sim/launch_hover_env.py --headless --zero-g --spawn-height 1.0 --max-steps 1100
```

Förväntat: `roll+`, `pitch+` och `yaw+` ger ungefär +1000 mrad/s på
respektive gyroaxel och nära 0 på de andra. Verifierat 2026-10-01:
+1003, +985 respektive +953 mrad/s. Det stämmer med τ·t/I ≈ 0,1 Nm ·
~0,13 s / 0,013 kg·m², där t är kortare än pulsen på grund av motorernas
fördröjning. Thrust-steget ger positiv vz, men storleken går inte att lita
på eftersom drönaren har roterat av de tidigare pulserna.

## Flyglägen och failsafe

Med `CONFIG_DRONE_AUTO_MISSION` (default på) armar FC:n 1 s efter första
samplet, begär takeoff efter 1 s på tomgång, svävar i 5 s och landar.
Uppdraget körs en gång. Lägesbyten loggas (`läge IDLE -> TAKEOFF`).

Landningen detekteras utan höjden, som PX4:s land detector: i LAND
rampas börvärdet ner till 1 m under markhöjden, och drönaren räknas som
landad när thrusten är under 60 % av hover och |vz| under 0,25 m/s i
sammanlagt 1 s. Höjdskattningen från barometern är för osäker (±0,3 m)
för ett höjdvillkor. Touchdown till disarm tar 1,5–2,5 s, eftersom
regulatorn först ska trycka ner thrusten. Verifierat i Isaac 2026-10-08
(höjd från facit, före inkopplingen av filtret): touchdown vid t ≈ 13,2 s, thrust 6,65 N en sekund
senare och disarm efter ca 1,6 s, samma som i closed-loop-testet.

**OFFBOARD:** en planerare utanför FC:n (companion computer) skickar
hastighet i x/y (världsram), höjd över markhöjden vid arm och yaw på port
5604 (format i `../sim/bridge.py`). Uppdraget går till OFFBOARD när det
finns ett giltigt börvärde i HOVER, men aldrig före. FC:n behåller
ansvaret för stabilitet och failsafe och tar bara emot börvärden, som
PX4:s offboard-läge. Slutar börvärdena komma (0,5 s i FC-tid) går FC:n
tillbaka till HOVER på uppmätt höjd, och uppdraget landar efter
hover-tiden (5 s). Utan planerare flyger uppdraget alltså som i fas 1.
Statusloggen visar börvärdet en gång per sekund
(`offboard: vsp=[x y] mm/s yaw_sp=... mrad`).

Hastighet och inte position som börvärde: kaskaden har redan en
hastighetsloop, medan en positionsloop kräver en positionsskattning som
inte finns utan facit.

**Acceleration i sidled:** accelerometern mäter då bara thrusten, och
utan kompensation drar attitydfiltret skattningen mot "plant" (70–90 mrad
fel mitt i accelerationen). Accelerationskompensationen
(`CONFIG_DRONE_ATTITUDE_ACCEL_COMP`, `src/estimator.hpp`) tar bort det.
Uppmätt 2026-10-15 i Isaac (3 seeds, `../sim/ab_run.py`, samma flygning som
diagnosen i `../NEXT_STEPS.md`): överslängen i OFFBOARD 51 % → 18 % (facit
21 %), farten bakåt vid inbromsningen 304 → 85 mm/s (facit 88), roll/pitch-
felet 13 → 1 mrad RMS, och farten i hover 182 → 59 mm/s (facit 59). I
closed-loop-testet: 156 → 19 mm från målet (facit 24). Överslängen som
finns kvar är regulatorns egen, som med facit. Hastigheten kommer i sim
från facit; på hårdvara (GPS, optiskt flöde) är den brusigare, och
derivatans lågpass (`HorizontalAccelConfig::tau_s`) får avvägas därefter.

Failsafe stänger av motorerna och låser sig tills sensorerna varit friska
i 1 s. Därefter krävs en ny arm, och uppdraget armar inte om. Utlösare:

- Inget state på `CONFIG_DRONE_SENSOR_TIMEOUT_MS` (500 ms väggklocka).
  Control-tråden skickar då duty 0 själv, utan att vänta på nästa sample.
- Glapp över 50 ms i sim-tid mellan giltiga sampel (kastade/tappade paket).
- NaN/inf i state-estimatet.
- Lutning över 60° i mer än 0,2 s.

När motorerna inte är armerade går mixer-tråden förbi mixern och skriver
duty 0. Motortestet (`mixer_test.conf`) går förbi commandern.

## Nästa steg (fas 1)

Fas 1 är klar: uppdraget flyger i Isaac med egen attitydskattning. Kvar
innan fas 2, se `../NEXT_STEPS.md`:

1. Verifiera i Isaac att uppdraget flyger på höjdfiltret (barometer med
   brus och drift). Filtret är inkopplat i regleringen och testat mot
   `fake_sim.py`.
2. Finjustering av gains i Isaac (rate-loopen kan troligen bli snabbare).
