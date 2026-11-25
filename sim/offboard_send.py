"""Skickar offboard-börvärden för hand, för att prova OFFBOARD i Isaac.

En planerare utan återkoppling: samma börvärde (hastighet i världsram,
höjd över marken vid arm, kurs) skickas med fast takt i väggklocktid,
under --duration sekunder eller tills Ctrl-C. Sedan slutar paketen, och
FC:n går efter 0,5 s tillbaka till HOVER, håller positionen och landar
efter 5 s.

Starta skriptet innan drönaren når HOVER: paket som kommer tidigare
ignoreras, och utan börvärden landar uppdraget efter 5 s hover.

    python3 sim/offboard_send.py --altitude 1.5 --vx 0.5 --duration 6

Länken är inte i lockstep. Timeouten räknas i FC:ns tid (sim-tid), så
skriptet hänger med så länge sim:en inte går mycket fortare än realtid
(takten 50 Hz räcker upp till ca 25 gånger realtid).
"""

import argparse
import math
import time

from bridge import DEFAULT_OFFBOARD_PORT, OffboardLink

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument(
    "--altitude", type=float, default=1.0, help="höjd över marken vid arm, m (FC:n begränsar till 0,3–5)"
)
parser.add_argument("--vx", type=float, default=0.0, help="hastighet i x (världsram), m/s")
parser.add_argument("--vy", type=float, default=0.0, help="hastighet i y (världsram), m/s")
parser.add_argument("--yaw-deg", type=float, default=0.0, help="kurs i grader från x-axeln")
parser.add_argument(
    "--duration", type=float, default=math.inf, help="sekunder (väggklocka) att skicka, standard tills Ctrl-C"
)
parser.add_argument("--rate", type=float, default=50.0, help="paket per sekund")
parser.add_argument("--port", type=int, default=DEFAULT_OFFBOARD_PORT)
args = parser.parse_args()

link = OffboardLink(args.port)
yaw_rad = math.radians(args.yaw_deg)
period_s = 1.0 / args.rate
print(
    f"skickar v=({args.vx:.2f}, {args.vy:.2f}) m/s, höjd {args.altitude:.2f} m, kurs {args.yaw_deg:.0f}° "
    f"till 127.0.0.1:{args.port} (Ctrl-C för att sluta)",
    flush=True,
)

start = time.monotonic()
next_send = start
try:
    while time.monotonic() - start < args.duration:
        now_us = int(time.monotonic() * 1e6)
        link.send(now_us, (args.vx, args.vy), args.altitude, yaw_rad)
        next_send += period_s
        time.sleep(max(0.0, next_send - time.monotonic()))
except KeyboardInterrupt:
    pass
finally:
    link.close()
print(f"slutade efter {time.monotonic() - start:.1f} s, FC:n går tillbaka till HOVER", flush=True)
