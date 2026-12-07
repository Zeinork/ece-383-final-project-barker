"""The simulation scenarios, played through guard_brain's real target logic.

No ROS or Gazebo needed:  python3 -m pytest tests/test_sim_scenarios.py -v
"""

import math
from pathlib import Path

import pytest

import importlib.util

from test_guard_brain import NAN, WALL0, Clock, FakeNode, gb, msg  # noqa: E402  (also loads ROS stand-ins)

_PKG = Path(__file__).resolve().parents[1] / "guard_robot" / "guard_robot"


def _load(name):
    # by file path: the ROS stand-ins already occupy the name "guard_robot"
    spec = importlib.util.spec_from_file_location(f"sim_{name}", _PKG / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_face, _person = _load("fake_face"), _load("fake_person")
FINAL_STATEMENT, insult_lines = _face.FINAL_STATEMENT, _face.insult_lines
SCENARIOS, state_at = _person.SCENARIOS, _person.state_at


def play(scenario: str, seconds: float, distance: float = 1.8, rate: float = 10.0):
    """Feed a scenario into PresenceMonitor like the brain does.

    Returns (time first present, time encounter ended or None)."""
    clock, wall = Clock(), Clock()
    wall.t = WALL0
    monitor = gb.PresenceMonitor(FakeNode(), clock=clock, wall=wall)
    start = clock.t
    first_present = ended = None
    counting_from = None
    for _ in range(round(seconds * rate)):
        t = clock.t - start
        state = state_at(scenario, t)
        monitor.on_range(msg(distance if state == "visitor" else NAN, wall.t - 0.05))
        if first_present is None and monitor.is_present():
            first_present = t
            counting_from = monitor.now() + gb.REACQUIRE_GRACE  # brain lunges here
        elif first_present is not None and ended is None and monitor.absence_reason(counting_from):
            ended = t
        clock.t += 1 / rate
        wall.t += 1 / rate
    return first_present, ended


def test_states_loop():
    assert state_at("demo", 0) == "nobody"
    assert state_at("demo", 10.5) == "visitor"
    assert state_at("demo", 26) == "nobody"
    assert state_at("demo", 40 + 10.5) == "visitor"  # loops


def test_demo_encounter_timeline():
    first, ended = play("demo", 40)
    assert first == pytest.approx(10 + gb.PRESENT_HOLD, abs=0.15)   # visitor arrives at 10 s
    # leaves at 25 s; gone LOST_TIMEOUT later (the lunge grace has long expired)
    assert ended == pytest.approx(25 + gb.LOST_TIMEOUT, abs=0.15)


def test_flicker_gap_does_not_end_the_encounter():
    gap = SCENARIOS["flicker"][1][0]
    assert gap < gb.LOST_TIMEOUT
    first, ended = play("flicker", 25)
    assert first is not None
    assert ended == pytest.approx(13 + gb.LOST_TIMEOUT, abs=0.15)  # only the real departure ends it


@pytest.mark.parametrize("scenario", ["duke", "never"])
def test_robot_ignores(scenario):
    assert play(scenario, 30) == (None, None)


def test_always_present_never_ends():
    first, ended = play("always", 30)
    assert first is not None and ended is None


def test_fake_face_plays_curran_cycle():
    lines = insult_lines()
    assert len(lines) == 4 and lines[-1] == FINAL_STATEMENT
    assert all("Now leave puny UNC fan." in line for line in lines[:3])


def test_scenario_distances_are_in_zone():
    assert gb.ZONE_MIN_M <= 1.8 <= gb.ZONE_MAX_M
    assert math.isnan(NAN)
