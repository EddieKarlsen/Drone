"""Tester för stabilitetsanalysen (fc/analysis/stability.py).

Inläsningen av gainerna ur koden kräver bara standardbiblioteket.
Analysen själv kräver numpy och scipy (Isaac-venvet) och hoppas annars
över:

    ~/ISAC/.venv/bin/python3 -m pytest sim/tests/test_stability_analysis.py
"""

import sys

import pytest
from conftest import REPO_DIR

sys.path.insert(0, str(REPO_DIR / "fc" / "analysis"))
import stability  # noqa: E402


def test_reads_gains_from_code():
    g = stability.read_gains()
    assert len(g.rate) == 3 and all(len(r) == 3 for r in g.rate)
    assert all(kp > 0 and ki >= 0 and kd >= 0 for kp, ki, kd in g.rate)
    assert len(g.attitude_kp) == 3 and all(k > 0 for k in g.attitude_kp)
    assert g.velocity[0] > 0 and g.climb[0] > 0 and g.altitude_kp > 0
    assert g.d_cutoff_hz > 0
    assert g.inertia == pytest.approx((0.013, 0.014, 0.013))


def test_reads_setpoint_weight():
    assert 0.0 < stability.read_gains().velocity_b < 1.0


def test_reads_changed_gains(tmp_path):
    """Analysen följer koden: en ändrad gain syns."""
    fc = stability.FC_DIR
    (tmp_path / "src").mkdir()
    src = (fc / "src" / "flight_control.cpp").read_text()
    src = src.replace("c.velocity.kp = ", "c.velocity.kp = 9.25f; //", 1)
    (tmp_path / "src" / "flight_control.cpp").write_text(src)
    (tmp_path / "src" / "airframe.hpp").write_text((fc / "src" / "airframe.hpp").read_text())
    assert stability.read_gains(tmp_path).velocity[0] == 9.25


# --- Analysen (numpy/scipy) ---------------------------------------------------------


@pytest.fixture(scope="module")
def np():
    pytest.importorskip("scipy")
    return pytest.importorskip("numpy")


# Regressionsskydd för gainerna: alla loopar stabila med marginal nominellt,
# och stabila även i värsta fallet (fasmarginal i attitydloopen över 30°).
def test_current_gains_are_robust(np):
    g = stability.read_gains()
    nominal = stability.analyse(g, stability.NOMINAL)
    for name, m in nominal.items():
        assert m.stable, name
        assert m.pm > 40, (name, m.pm)
        assert m.ms < 2.0, (name, m.ms)
    worst = stability.analyse(g, stability.WORST)
    assert all(m.stable for m in worst.values()), {k: m.max_real for k, m in worst.items()}
    assert worst["attityd pitch"].pm > 30


# Det gamla attityd-kp 4 var instabilt i värsta fallet (hastighetsloopen),
# vilket closed-loop-testet bekräftade (test_closed_loop_offboard_goto_worst_case).
def test_old_attitude_gain_was_unstable_in_worst_case(np):
    from dataclasses import replace

    g = replace(stability.read_gains(), attitude_kp=(4.0, 4.0, 2.0))
    worst = stability.analyse(g, stability.WORST)
    assert not worst["hastighet x/y"].stable
    assert worst["attityd pitch"].pm < 15


# Ett enkelt fall med känt svar: I-regulatorn k/s på 1/(τs+1) ger
# L = k/(s(τs+1)), med fasmarginal 90° − atan(ω_c·τ).
def test_margins_known_case(np):
    w = stability.frequencies()
    k, tau = 2.0, 0.1
    L = k / (1j * w * (1j * w * tau + 1))
    m = stability.margins(L, w)
    wc = np.sqrt((-1 + np.sqrt(1 + 4 * k * k * tau * tau)) / (2 * tau * tau))
    assert m.wc == pytest.approx(wc, rel=1e-3)
    assert m.pm == pytest.approx(90 - np.degrees(np.arctan(wc * tau)), abs=0.1)
    assert m.gm_db == float("inf")


# Stegsvaret förutsade Isaacs översläng (18 %) med attityd-kp 4 och utan
# börvärdesvikt.
def test_velocity_step_matches_isaac_with_old_gain(np):
    from dataclasses import replace

    g = replace(stability.read_gains(), attitude_kp=(4.0, 4.0, 2.0), velocity_b=1.0)
    overshoot, t90 = stability.velocity_step(g)
    assert overshoot == pytest.approx(0.18, abs=0.01)
    assert stability.velocity_step(g, stability.WORST) is None, "instabilt: inget stegsvar"


# Börvärdesvikten tar bort överslängen utan att ändra stabiliteten.
def test_setpoint_weight_removes_overshoot(np):
    from dataclasses import replace

    g = stability.read_gains()
    over, _ = stability.velocity_step(g)
    assert over < 0.05
    over_b1, _ = stability.velocity_step(replace(g, velocity_b=1.0))
    assert over_b1 > 0.15
    m, m_b1 = stability.analyse(g, stability.NOMINAL), stability.analyse(replace(g, velocity_b=1.0), stability.NOMINAL)
    assert m["hastighet x/y"].pm == m_b1["hastighet x/y"].pm
