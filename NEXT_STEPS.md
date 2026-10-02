# Nästa steg

Senast uppdaterad: 2026-10-02

## ➡️ Härnäst: kaskad-PID (fas 1)

Mål: arm → takeoff till hover-höjd → hold → land → disarm i Isaac
(se `PROJECT_GOALS.md`, fas 1).

### Struktur

Tre loopar i kaskad, där den yttre ger börvärde till den inre:

```
höjd-PID ──> total thrust (N)
attityd-PID (roll/pitch/yaw) ──> rate-börvärde (rad/s)
rate-PID ──> moment (Nm) ──> mixer
```

- **Rate (innerst):** gyro → moment. Börja här och tuna den först.
- **Attityd:** vinkelfel → rate-börvärde, oftast bara P.
- **Höjd:** höjdfel och vz → thrust, med feedforward på hover-thrust m·g.

### Det som redan finns

- `run_commander()` i `fc/src/main.cpp` har en TODO där kaskaden ska in.
  Den ska fylla `ControlOutput.wrench` (thrust i N, moment i Nm) när
  `control_active`, mot `altitude_setpoint_m`, och nollställa
  regulatorerna när `control_active` slår om. Commandern sköter arm,
  börvärdesramper och failsafe (`fc/src/commander.hpp`).
- `StateEstimate` innehåller attityd, rates, höjd, vz och `timestamp_us`
  (sim-tid). Använd den för dt, inte `k_uptime`.
- Mixern (`fc/src/mixer.hpp`) är verifierad i Isaac och prioriterar
  moment före thrust vid mättnad.

### Data att utgå från (`fc/src/airframe.hpp`)

- Massa 1,24 kg, så hover kräver ca 12,2 N totalt (ca 3 N per motor,
  duty ≈ 0,30).
- Tröghet ca 0,013 / 0,014 / 0,013 kg·m².
- Motorerna har fördröjning: ca 50–80 ms upp och 5 ms ner. Det begränsar
  hur hård rate-loopen kan vara.
- Thrust per motor 0,1–10 N.

### Förslag på arbetsordning

1. ~~PID-klass i ren C++ med anti-windup och derivata på mätvärdet, med
   ztest-tester.~~ Klar 2026-10-02: `fc/src/pid.hpp`, `fc/tests/pid/`,
   körs med `fc/scripts/run_tests.sh`. Gains i closed-loop-testet
   (kp 0,08, ki 0,2, kd 0,001) är en rimlig startpunkt för rate-loopen.
2. Rate-loopen ensam i `--zero-g`: hålla rate 0 efter en störning.
3. Attityd-loopen ovanpå: hålla nivå.
4. Höjd-loopen med gravitation: takeoff och hover på t.ex. 1 m.
5. ~~Enkel state machine för arm/takeoff/hover/land/disarm.~~ Klar
   2026-10-02 med failsafe: `fc/src/commander.hpp`, `fc/tests/commander/`
   och integrationstester i `sim/tests`.

## Senare (fas 1)

- När PID:en är inkopplad: lägg till ett closed-loop-integrationstest i
  `sim/tests` (FC:n mot en enkel fysikmodell i Python som når hover-höjd),
  så att hela kedjan testas utan Isaac.
- ESC-timeout i sim:en: riktiga ESC:er stänger av om signalen försvinner.
  `bridge.py` kan sätta duty 0 om inget motorpaket kommit på ca 100 ms,
  så att en kraschad FC beter sig som i verkligheten.
- Mjukare failsafe för fel som inte är IMU-fel (t.ex. tappad länk till
  companion computer i fas 2): kontrollerad landning i stället för
  motorerna av.
- Auto-disarm om drönaren står i IDLE för länge utan takeoff.
- Watchdog per tråd (`CONFIG_TASK_WDT`) inför riktig hårdvara.

- Komplementärfilter på accel/gyro som ersätter ground truth i estimatorn.
