"""Tester för course.py: reproducerbarhet, filformat och att banan går att flyga.

Inga Isaac-beroenden, ingen FC behövs.
"""

import itertools
import math

import pytest

import course
from course import CLEARANCE_M, FILLER_CLEARANCE_M, MIN_PATH_SEPARATION_M

SEEDS = range(12)
DIFFICULTIES = (0.0, 0.5, 1.0)


@pytest.fixture(scope="module")
def courses():
    return {(seed, d): course.generate(seed, d) for seed in SEEDS for d in DIFFICULTIES}


def test_same_seed_gives_same_course():
    assert course.generate(7, 0.5).to_json() == course.generate(7, 0.5).to_json()


def test_different_seeds_give_different_courses():
    assert course.generate(1, 0.5).to_json() != course.generate(2, 0.5).to_json()


def test_json_roundtrip():
    c = course.generate(3, 0.7)
    again = course.Course.from_json(c.to_json())
    assert again.to_json() == c.to_json()
    assert again.gates == c.gates
    assert again.obstacles == c.obstacles


def test_unknown_format_version_is_rejected():
    d = course.generate(0).to_dict()
    d["format_version"] = 999
    with pytest.raises(ValueError):
        course.Course.from_dict(d)


def test_difficulty_out_of_range_is_rejected():
    with pytest.raises(ValueError):
        course.generate(0, 1.5)


# --- Geometrin ------------------------------------------------------------------


def test_distance_to_box_with_yaw():
    box = course.Box((0.0, 0.0, 1.0), (2.0, 0.2, 2.0), math.pi / 2, "t")
    # Vriden 90°: lådan är 2 m lång i y och 0,2 m tjock i x.
    assert course.distance_to(box, (1.1, 0.0, 1.0)) == pytest.approx(1.0)
    assert course.distance_to(box, (0.0, 1.5, 1.0)) == pytest.approx(0.5)
    assert course.distance_to(box, (0.0, 0.0, 1.0)) == pytest.approx(-0.1)


def test_distance_to_cylinder():
    cyl = course.Cylinder((0.0, 0.0, 1.0), 0.5, 2.0, "t")
    assert course.distance_to(cyl, (2.0, 0.0, 1.0)) == pytest.approx(1.5)
    assert course.distance_to(cyl, (0.0, 0.0, 3.0)) == pytest.approx(1.0)
    assert course.distance_to(cyl, (3.5, 0.0, 6.0)) == pytest.approx(5.0)


# --- Flygbarhet -------------------------------------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("d", DIFFICULTIES)
def test_no_obstacle_in_flight_corridor(courses, seed, d):
    c = courses[seed, d]
    assert course.min_clearance(c.obstacles, c.reference_path) >= CLEARANCE_M


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("d", DIFFICULTIES)
def test_fillers_stay_clear_of_corridor(courses, seed, d):
    c = courses[seed, d]
    fillers = [o for o in c.obstacles if o.tag == "filler"]
    assert course.min_clearance(fillers, c.reference_path) >= FILLER_CLEARANCE_M


@pytest.mark.parametrize("seed", SEEDS)
def test_path_does_not_cross_itself(courses, seed):
    for d in DIFFICULTIES:
        assert course.path_self_separation(courses[seed, d].reference_path) >= MIN_PATH_SEPARATION_M


@pytest.mark.parametrize("seed", SEEDS)
def test_path_is_smooth_and_above_ground(courses, seed):
    for d in DIFFICULTIES:
        path = courses[seed, d].reference_path
        for a, b in itertools.pairwise(path):
            ds = b.s - a.s
            assert math.hypot(b.x - a.x, b.y - a.y) == pytest.approx(ds, rel=1e-3)
            assert abs(b.heading - a.heading) / ds <= 1 / 3.0 + 1e-6  # radie ≥ 3 m
            assert abs(b.z - a.z) / ds < 0.6  # stigning under ca 30°
        assert min(p.z for p in path) >= 0.9


@pytest.mark.parametrize("seed", SEEDS)
def test_gates_are_on_path_in_order(courses, seed):
    for d in DIFFICULTIES:
        c = courses[seed, d]
        assert c.gates, "en bana utan öppningar"
        s_of = []
        for g in c.gates:
            nearest = min(c.reference_path, key=lambda p: math.dist((p.x, p.y, p.z), g.center))
            assert math.dist((nearest.x, nearest.y, nearest.z), g.center) < 0.06
            # Öppningen är vinkelrät mot linjen och rymmer drönaren med marginal.
            assert math.cos(nearest.heading - g.yaw) == pytest.approx(1.0, abs=1e-3)
            assert min(g.width, g.height) / 2 >= CLEARANCE_M
            s_of.append(nearest.s)
        assert s_of == sorted(s_of)


def test_harder_courses_are_tighter_and_longer(courses):
    def mean(values):
        values = list(values)
        return sum(values) / len(values)

    easy = [courses[s, 0.0] for s in SEEDS]
    hard = [courses[s, 1.0] for s in SEEDS]
    assert mean(g.width for c in hard for g in c.gates) < mean(g.width for c in easy for g in c.gates) - 0.4
    assert mean(c.reference_path[-1].s for c in hard) > mean(c.reference_path[-1].s for c in easy) + 10
    assert mean(len(c.gates) for c in hard) > mean(len(c.gates) for c in easy)


def test_all_module_types_appear(courses):
    tags = {o.tag for c in courses.values() for o in c.obstacles}
    assert {"gate", "wall", "pillar", "filler", "pad"} <= tags
