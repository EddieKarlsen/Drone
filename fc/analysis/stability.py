"""Stabilitetsanalys av kaskaden i frekvensplanet, med gainerna ur koden.

    ~/ISAC/.venv/bin/python3 fc/analysis/stability.py              # marginaler + känslighet
    ~/ISAC/.venv/bin/python3 fc/analysis/stability.py --kp-att 3   # prova en annan attityd-kp
    ~/ISAC/.venv/bin/python3 fc/analysis/stability.py --step       # hastighetsloopens stegsvar

Gainerna läses ur src/flight_control.cpp (default_config) och trögheten ur
src/airframe.hpp, så analysen följer koden. Kräver numpy och scipy (finns
i Isaac-venvet).

Modell per axel, inifrån och ut (samma kaskad som flight_control.hpp):

  rate:      L = PID(s) · M(s) · e^(−s·Td) / (I·s)       moment -> ω
  attityd:   L = kp_att · T_rate(s) / s
  hastighet: L = PI(s) · T_att(s) / s                    acc_cmd/g -> lutning -> g·θ
  vz:        L = PI(s) · M(s) · e^(−s·Td) / (m_kvot·s)
  höjd:      L = kp_alt · T_vz(s) / s

M(s) = 1/(τ·s + 1) är motorfördröjningen (Isaac: 50–80 ms upp, 5 ms ner;
modellen tar samma τ åt båda hållen, alltså något pessimistiskt). Td är
tidsfördröjningen: ett reglersteg (10 ms), sample-and-hold (5 ms) och
gyrots 5 ms (poseskillnaden i launch_hover_env.py), ca 20 ms. T_x =
L_x/(1 + L_x) är den slutna inre loopen. Fördröjningen tas med exakt
(e^(−jωTd)) i frekvenssvaret.

Linjärt och med små vinklar: ingen mättning och inget luftmotstånd.
Attitydfiltret är försummat (raten kommer direkt från gyrot). Stegsvaret
(--step) förutsade Isaacs översläng i OFFBOARD (18 %) exakt 2026-10-15.

Mått: överkorsningsfrekvens ω_c, fasmarginal (PM), förstärkningsmarginal
(GM), känslighetstopp Ms = max |1/(1 + L)| (under ca 2 räknas som robust)
och fördröjningsmarginal PM/ω_c (hur mycket mer fördröjning loopen tål).
Stabiliteten avgörs av de slutna polerna (fördröjningen som Padé (3, 3)),
eftersom marginalerna kan lura när |L| korsar 1 flera gånger.
"""

import argparse
import pathlib
import re
from dataclasses import dataclass, replace

FC_DIR = pathlib.Path(__file__).resolve().parents[1]
G = 9.81


# --- Gainerna ur koden (ingen numpy behövs, testas i sim/tests) ------------------


@dataclass(frozen=True)
class Gains:
    rate: tuple            # ((kp, ki, kd), ...) per axel roll, pitch, yaw
    d_cutoff_hz: float
    attitude_kp: tuple     # roll, pitch, yaw
    velocity: tuple        # (kp, ki)
    velocity_b: float      # börvärdesvikt på P-delen (pid::Config::setpoint_weight)
    altitude_kp: float
    climb: tuple           # (kp, ki)
    inertia: tuple         # kg·m², roll, pitch, yaw


def _f(text: str) -> float:
    return float(text.rstrip("f"))


def read_gains(fc_dir: pathlib.Path = FC_DIR) -> Gains:
    src = (fc_dir / "src" / "flight_control.cpp").read_text()
    cfg = src[src.index("Config default_config()"):]
    cfg = cfg[:cfg.index("\n}\n")]
    rate = {int(a): (_f(kp), _f(ki), _f(kd)) for a, kp, ki, kd in
            re.findall(r"c\.rate\[(\d)\] = rate_pid\(([\d.]+f?), ([\d.]+f?), ([\d.]+f?), [\d.]+f?\);", cfg)}
    att = {int(a): _f(v) for a, v in re.findall(r"c\.attitude_kp\[(\d)\] = ([\d.]+f?);", cfg)}

    def field(name):
        return _f(re.search(rf"c\.{re.escape(name)} = ([\d.]+f?);", cfg).group(1))

    d_cutoff = _f(re.search(r"c\.d_cutoff_hz = ([\d.]+f?);", src).group(1))
    b = re.search(r"c\.velocity\.setpoint_weight = ([\d.]+f?);", cfg)
    airframe = (fc_dir / "src" / "airframe.hpp").read_text()
    inertia = re.search(r"kInertiaKgM2\[3\] = \{([^}]*)\}", airframe).group(1)
    return Gains(
        rate=tuple(rate[a] for a in range(3)),
        d_cutoff_hz=d_cutoff,
        attitude_kp=tuple(att[a] for a in range(3)),
        velocity=(field("velocity.kp"), field("velocity.ki")),
        velocity_b=_f(b.group(1)) if b else 1.0,
        altitude_kp=field("altitude_kp"),
        climb=(field("climb.kp"), field("climb.ki")),
        inertia=tuple(_f(v.strip()) for v in inertia.split(",")),
    )


@dataclass(frozen=True)
class Plant:
    tau_m: float = 0.065        # motorfördröjning, s
    delay_s: float = 0.02       # tidsfördröjning, s
    mass_ratio: float = 1.0     # verklig massa / modellens
    inertia_ratio: float = 1.0  # verklig tröghet / modellens


NOMINAL = Plant()
# Värsta fallet i analysen 2026-10-15: långsammare motorer, tyngre och mer
# tröghet än regulatorn tror, och mer fördröjning (filter, ESC).
WORST = Plant(tau_m=0.1, delay_s=0.03, mass_ratio=1.2, inertia_ratio=1.2)


# --- Analysen -----------------------------------------------------------------------


def loops(g: Gains, p: Plant, w):
    """{loopnamn: L(jω)} för alla loopar, med de inre looparna slutna."""
    import numpy as np

    s = 1j * w
    wf = 2 * np.pi * g.d_cutoff_hz
    motor = 1 / (p.tau_m * s + 1)
    delay = np.exp(-s * p.delay_s)

    def pid(kp, ki, kd=0.0):
        return kp + ki / s + kd * s * wf / (s + wf)

    def closed(L):
        return L / (1 + L)

    out = {}
    names = ("roll", "pitch", "yaw")
    t_att = []
    for a in range(3):
        L = pid(*g.rate[a]) * motor * delay / (g.inertia[a] * p.inertia_ratio * s)
        out[f"rate {names[a]}"] = L
        La = g.attitude_kp[a] * closed(L) / s
        out[f"attityd {names[a]}"] = La
        t_att.append(closed(La))
    # Hastigheten i x går via pitch (y via roll, nästan samma tröghet).
    out["hastighet x/y"] = pid(*g.velocity) * t_att[1] / s
    Lvz = pid(*g.climb) * motor * delay / (p.mass_ratio * s)
    out["vz"] = Lvz
    out["höjd"] = g.altitude_kp * closed(Lvz) / s
    return out


@dataclass
class Margins:
    wc: float
    pm: float
    gm_db: float
    ms: float
    delay_margin_ms: float
    stable: bool = True        # från de slutna polerna (closed_loop_poles)
    max_real: float = 0.0      # största realdel bland polerna, 1/s


def margins(L, w) -> Margins:
    import numpy as np

    mag, ph = np.abs(L), np.unwrap(np.angle(L))
    cross = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    i = cross[-1]
    pm = 180 + np.degrees(ph[i])
    j = np.where((ph[:-1] > -np.pi) & (ph[1:] <= -np.pi))[0]
    gm = float(-20 * np.log10(mag[j[0]])) if len(j) else float("inf")
    ms = float(np.max(np.abs(1 / (1 + L))))
    return Margins(float(w[i]), float(pm), gm, ms, float(np.radians(pm) / w[i] * 1000))


def frequencies():
    import numpy as np

    return np.logspace(-3, 3.5, 200000)


def _pade3(td: float):
    """e^(−s·Td) som Padé (3, 3): (täljare, nämnare) som np.poly1d."""
    import numpy as np

    c = [td ** 3 / 120, td ** 2 / 10, td / 2, 1.0]
    return np.poly1d([-c[0], c[1], -c[2], c[3]]), np.poly1d(c)


def closed_loop_poles(g: Gains, p: Plant) -> dict:
    """{loopnamn: polerna i den slutna loopen (med de inre slutna)}.

    Marginalerna i frekvensplanet kan lura när |L| korsar 1 flera gånger
    (en inre resonans), så stabiliteten avgörs av polerna. Fördröjningen
    tas som Padé (3, 3).
    """
    import numpy as np

    s = np.poly1d([1.0, 0.0])
    wf = 2 * np.pi * g.d_cutoff_hz
    dn, dd = _pade3(p.delay_s) if p.delay_s > 0 else (np.poly1d([1.0]), np.poly1d([1.0]))
    motor_d = p.tau_m * s + 1
    out = {}
    names = ("roll", "pitch", "yaw")
    att = []
    for a in range(3):
        kp, ki, kd = g.rate[a]
        # PID med D-filter: (kp·s(s+wf) + ki(s+wf) + kd·wf·s²) / (s(s+wf))
        cn, cd = kp * s * (s + wf) + ki * (s + wf) + kd * wf * s * s, s * (s + wf)
        rn, rd = cn * dn, cd * motor_d * dd * g.inertia[a] * p.inertia_ratio * s + cn * dn  # T_rate
        out[f"rate {names[a]}"] = rd.roots
        an, ad = g.attitude_kp[a] * rn, s * rd + g.attitude_kp[a] * rn                   # T_att
        out[f"attityd {names[a]}"] = ad.roots
        att.append((an, ad))
    kpv, kiv = g.velocity
    an, ad = att[1]
    out["hastighet x/y"] = (s * s * ad + (kpv * s + kiv) * an).roots
    kpc, kic = g.climb
    vn, vd = (kpc * s + kic) * dn, s * s * motor_d * dd * p.mass_ratio + (kpc * s + kic) * dn  # T_vz
    out["vz"] = vd.roots
    out["höjd"] = (s * vd + g.altitude_kp * vn).roots
    return out


def analyse(g: Gains, p: Plant) -> dict[str, Margins]:
    w = frequencies()
    poles = closed_loop_poles(g, p)
    result = {}
    for name, L in loops(g, p, w).items():
        m = margins(L, w)
        m.max_real = float(max(poles[name].real))
        m.stable = m.max_real < 0
        result[name] = m
    return result


def velocity_step(g: Gains, p: Plant = NOMINAL, step_m_s: float = 0.5, t_end: float = 8.0):
    """Hastighetsloopens svar på ett steg i börvärdet: (översläng, tid till 90 %).

    Räknas med invers FFT av det slutna frekvenssvaret, så fördröjningen
    tas med exakt. Det gäller bara ett stabilt system: None annars.

    Med börvärdesvikten b ser P-delen bara b·r: r -> v blir
    (b·kp + ki/s)·P / (1 + C·P). Återkopplingen (och stabiliteten) är
    densamma, bara börvärdets väg ändras.
    """
    import numpy as np

    if not analyse(g, p)["hastighet x/y"].stable:
        return None
    n, dt = 2 ** 16, 0.005
    w = 2 * np.pi * np.fft.rfftfreq(n, dt)
    w[0] = 1e-9
    L = loops(g, p, w)["hastighet x/y"]
    kp, ki = g.velocity
    s = 1j * w
    T_ref = L * (g.velocity_b * kp + ki / s) / (kp + ki / s) / (1 + L)
    impulse = np.fft.irfft(T_ref, n) / dt
    y = np.cumsum(impulse)[: int(t_end / dt)] * dt * step_m_s
    t = np.arange(len(y)) * dt
    return float(y.max() / step_m_s - 1), float(t[np.argmax(y >= 0.9 * step_m_s)])


# --- Utskrift -----------------------------------------------------------------------


def print_table(title: str, result: dict[str, Margins]):
    print(f"\n{title}")
    print(f"{'loop':15s} {'ω_c rad/s':>9s} {'PM':>7s} {'GM':>9s} {'Ms':>5s} {'fördr.marg.':>11s} {'max Re(pol)':>11s}")
    for name, m in result.items():
        gm = "∞" if m.gm_db == float("inf") else f"{m.gm_db:.1f} dB"
        flag = "" if m.stable else "  INSTABIL"
        print(f"{name:15s} {m.wc:9.2f} {m.pm:6.1f}° {gm:>9s} {m.ms:5.2f} {m.delay_margin_ms:8.0f} ms "
              f"{m.max_real:10.2f}{flag}")


SENSITIVITY = [
    ("nominellt", NOMINAL),
    ("motor τ 100 ms", replace(NOMINAL, tau_m=0.1)),
    ("tröghet +20 %", replace(NOMINAL, inertia_ratio=1.2)),
    ("fördröjning 30 ms", replace(NOMINAL, delay_s=0.03)),
    ("värsta (alla ovan, +20 % massa)", WORST),
]


def print_sensitivity(g: Gains):
    print("\nKänslighet: en modellparameter i taget (fasmarginal / förstärkningsmarginal)")
    keys = ["rate pitch", "attityd pitch", "attityd yaw", "hastighet x/y", "höjd"]
    print(f"{'fall':32s} " + " ".join(f"{k:>15s}" for k in keys))
    for name, p in SENSITIVITY:
        r = analyse(g, p)
        cells = [f"{r[k].pm:5.1f}°/{r[k].gm_db:4.1f} dB" if r[k].stable else "INSTABIL" for k in keys]
        print(f"{name:32s} " + " ".join(f"{c:>15s}" for c in cells))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--kp-att", type=float, nargs="+", metavar="KP",
                        help="attityd-kp för roll/pitch (och yaw om två värden) i stället för kodens")
    parser.add_argument("--step", action="store_true", help="hastighetsloopens stegsvar (0 -> 0,5 m/s)")
    parser.add_argument("--b", type=float, nargs="+", metavar="B",
                        help="börvärdesvikter att prova i stegsvaret (hastighetsloopen)")
    args = parser.parse_args(argv)

    g = read_gains()
    if args.kp_att:
        kp, kp_yaw = args.kp_att[0], (args.kp_att[1] if len(args.kp_att) > 1 else g.attitude_kp[2])
        g = replace(g, attitude_kp=(kp, kp, kp_yaw))
    print(f"Gains: rate {g.rate}, attityd kp {g.attitude_kp}, hastighet PI {g.velocity} b {g.velocity_b}, "
          f"höjd kp {g.altitude_kp}, vz PI {g.climb}")
    print_table(f"Nominellt: motor τ = {NOMINAL.tau_m * 1000:.0f} ms, fördröjning {NOMINAL.delay_s * 1000:.0f} ms",
                analyse(g, NOMINAL))
    print_table("Värsta: motor τ = 100 ms, +20 % massa och tröghet, fördröjning 30 ms", analyse(g, WORST))
    print_sensitivity(g)
    if args.step:
        print()
        for name, p in (("nominellt", NOMINAL), ("värsta", WORST)):
            r = velocity_step(g, p)
            text = "instabil" if r is None else f"översläng {r[0] * 100:.1f} %, 90 % efter {r[1]:.2f} s"
            print(f"Hastighetssteg 0 -> 0,5 m/s, {name}: {text}")
    if args.b:
        print()
        for b in args.b:
            gb = replace(g, velocity_b=b)
            cells = []
            for name, p in (("nominellt", NOMINAL), ("värsta", WORST)):
                r = velocity_step(gb, p)
                cells.append(f"{name} " + ("instabil" if r is None else f"{r[0] * 100:5.1f} % / {r[1]:.2f} s"))
            print(f"b = {b:4.2f}: översläng / 90 %-tid: " + ", ".join(cells))


if __name__ == "__main__":
    main()
