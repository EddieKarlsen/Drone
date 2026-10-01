# sim — Isaac Lab-sidan

Kör med det redan installerade Isaac Lab-venvet:

```sh
~/ISAC/.venv/bin/python3 sim/launch_hover_env.py
```

**Status: skriven men INTE körd i den här sessionen.** Isaac Sim-uppstart
är tungt (GPU, minuter i kallstart), så den är inte startad/verifierad
här — kör och felsök interaktivt, det är lättare med Kit-fönstret uppe än
blint. Första körningen laddar ner NTNU ARL-Robot-1-modellen från NVIDIAs
publika cloud-Nucleus, så internet krävs då.

## Vad den gör

- Spawnar NTNU ARL-Robot-1 (`isaaclab_assets.robots.arl_robot_1.ARL_ROBOT_1_CFG`)
  — en quadcopter med fyra individuellt styrbara rotorer
  (isaaclab_contrib `Multirotor`/`ThrusterCfg`), valdes istället för
  Bitcraze Crazyflien eftersom Isaac Labs eget Crazyflie-exempel bara
  applicerar redan hopräknad total thrust+moment, inte fyra separata
  rotor-kommandon.
- Startar en icke-blockerande UDP-brygga (`SimBridge`): tar emot
  motor-duty (4x float, 0..1) på port 5602, skickar ground-truth state
  (roll/pitch/yaw/altitud/tid) till port 5601, varje fysik-steg (100 Hz).
- Protokollet är dokumenterat i filens header-kommentar och motsvarar
  `MotorOutput`/`StateEstimate` i `../fc/src/main.cpp`.

## Vad som INTE är gjort än

`../fc/src/main.cpp`:s `sensor_thread_fn`/`mixer_thread_fn` pratar inte
med den här bryggan än — de är fortfarande TODO-stubbar (skickar/loggar
bara nollor). Att koppla ihop dem är nästa steg. Se `../PROJECT_GOALS.md`
fas 1.
