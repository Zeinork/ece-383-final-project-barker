"""Tests for guard_brain.py's target logic, with no ROS installed.

Stand-ins replace rclpy and the message types, so this runs on any laptop:

    python3 -m pytest test_guard_brain.py -v

Finds guard_brain.py in the repo's ROS package (or beside this file, or at $GUARD_BRAIN).
"""

from __future__ import annotations

import importlib.util
import math
import os
import sys
import types
from pathlib import Path

import pytest


# ------------------------------------------------------- ROS stand-ins
def _install_fakes() -> None:
    def module(name: str, **attrs) -> types.ModuleType:
        mod = types.ModuleType(name)
        mod.__dict__.update(attrs)
        sys.modules[name] = mod
        return mod

    class Msg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    module("rclpy", ok=lambda: True)
    module("rclpy.qos", QoSProfile=lambda **kw: kw,
           DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL="transient_local"))
    module("sensor_msgs"); module("sensor_msgs.msg", Range=Msg)
    module("std_msgs"); module("std_msgs.msg", Bool=Msg, String=Msg)
    module("guard_robot"); module("guard_robot.scripts")
    module("guard_robot.scripts.arm", RETRACT=[0.0] * 6,
           WORK=[0.40, 0.02, 2.27, -1.57, -0.84, 1.97],
           ArmNode=object, init_ros=lambda: None, run=lambda *a: None)


_install_fakes()
_repo_copy = Path(__file__).resolve().parents[1] / "guard_robot" / "guard_robot" / "scripts" / "guard_brain.py"
_path = Path(os.environ.get("GUARD_BRAIN", _repo_copy if _repo_copy.exists()
                            else Path(__file__).with_name("guard_brain.py")))
_spec = importlib.util.spec_from_file_location("guard_brain", _path)
gb = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gb)


# ------------------------------------------------------------- helpers
class FakeNode:
    def __init__(self):
        self.logs: list[str] = []
        self.joints = [0.3, 0, 0, 0, 0, 0]

    def create_subscription(self, *args):
        pass

    def current_joint_positions(self):
        return self.joints

    def get_logger(self):
        logs = self.logs
        return types.SimpleNamespace(info=logs.append, warn=logs.append)


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


WALL0 = 1_765_000_000.0  # a realistic time.time()


def msg(distance: float, stamp: float):
    sec = int(stamp)
    return types.SimpleNamespace(
        range=distance,
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(
            sec=sec, nanosec=int((stamp - sec) * 1e9))))


@pytest.fixture
def setup():
    clock, wall = Clock(), Clock()
    wall.t = WALL0
    node = FakeNode()
    monitor = gb.PresenceMonitor(node, clock=clock, wall=wall)

    def feed(distance: float, seconds: float, rate: float = 10.0, stamp_lag: float = 0.05):
        """Publish distance at rate Hz for seconds, advancing both clocks."""
        for _ in range(round(seconds * rate)):
            monitor.on_range(msg(distance, wall.t - stamp_lag))
            clock.t += 1 / rate
            wall.t += 1 / rate

    def wait(seconds: float):
        clock.t += seconds
        wall.t += seconds

    return monitor, feed, wait, node


NAN = float("nan")


# ------------------------------------------------------- range_problem
@pytest.mark.parametrize("distance,ok", [
    (1.2, True), (0.5, True), (4.0, True),
    (NAN, False), (math.inf, False), (-math.inf, False),
    (0.3, False), (4.2, False),
])
def test_range_values(distance, ok):
    assert (gb.range_problem(distance, WALL0, WALL0) is None) == ok


def test_old_stamp_rejected():
    assert "old" in gb.range_problem(1.2, WALL0 - 1.0, WALL0)


def test_future_stamp_rejected():
    assert "future" in gb.range_problem(1.2, WALL0 + 0.5, WALL0)


def test_unstamped_only_with_fake_flag():
    assert gb.range_problem(1.5, 0.0, WALL0) is not None
    assert gb.range_problem(1.5, 0.0, WALL0, allow_unstamped=True) is None


# ------------------------------------------------------ PresenceMonitor
def test_needs_hold_before_present(setup):
    monitor, feed, _, _ = setup
    feed(1.2, 0.5)
    assert monitor.is_valid_now() and not monitor.is_present()
    feed(1.2, 0.5)
    assert monitor.is_present()
    assert monitor.distance() == pytest.approx(1.2)


def test_nan_never_present(setup):
    monitor, feed, _, _ = setup
    feed(NAN, 3)
    assert not monitor.is_present()
    assert monitor.absence_reason() is not None


def test_flicker_resets_hold_but_does_not_end_encounter(setup):
    monitor, feed, _, _ = setup
    feed(1.2, 1.0)
    assert monitor.is_present()
    feed(NAN, 1.0)  # e.g. apparel briefly uncertain
    assert not monitor.is_present()
    assert monitor.absence_reason() is None  # not yet LOST_TIMEOUT
    feed(1.2, 0.3)
    assert monitor.absence_reason() is None
    assert not monitor.is_present()  # a new hold is needed before a NEW lunge


def test_person_leaves(setup):
    monitor, feed, _, _ = setup
    feed(1.2, 1.0)
    feed(NAN, 2.4)
    assert monitor.absence_reason() is None
    feed(NAN, 0.2)
    assert "no eligible target" in monitor.absence_reason()


def test_receiver_dies_while_valid(setup):
    monitor, feed, wait, _ = setup
    feed(1.2, 1.0)
    wait(0.6)  # no messages at all
    assert not monitor.is_present()  # stale after STALE_AFTER
    assert monitor.distance() is None
    assert monitor.absence_reason() is None
    wait(2.0)
    assert "no detector message" in monitor.absence_reason()


def test_silence_counts_toward_absence_after_restart(setup):
    monitor, feed, wait, _ = setup
    feed(1.2, 1.0)
    wait(2.0)        # receiver down while the person was valid
    feed(NAN, 0.6)   # restarts reporting nobody
    assert monitor.absence_reason() is not None  # 2.6 s of invalid in total


def test_stale_timestamps_are_invalid(setup):
    monitor, feed, _, _ = setup
    feed(1.2, 2.0, stamp_lag=1.0)  # data delivered, but measured 1 s ago
    assert not monitor.is_present()


def test_never_any_message(setup):
    monitor, _, _, _ = setup
    assert not monitor.is_present()
    assert "no detector message" in monitor.absence_reason()


# ---------------------------------------------------------- aiming/patrol
def test_arm_camera_lunges_where_the_arm_pointed_when_seen(setup):
    monitor, feed, _, node = setup
    node.joints = [0.75, 0, 0, 0, 0, 0]
    feed(1.2, 1.0)
    brain = gb.GuardBrain.__new__(gb.GuardBrain)
    brain.presence = monitor
    assert gb.CAMERA_ON_ARM is True
    assert brain.lunge_pan(patrol_pan=0.1) == 0.75


def test_fixed_camera_option_lunges_at_sensor_pan(monkeypatch):
    monkeypatch.setattr(gb, "CAMERA_ON_ARM", False)
    brain = gb.GuardBrain.__new__(gb.GuardBrain)
    assert brain.lunge_pan(patrol_pan=1.0) == gb.SENSOR_PAN


def test_after_lunge_person_gets_time_to_be_found_again(setup):
    monitor, feed, _, _ = setup
    feed(1.2, 1.0)
    feed(NAN, 1.0)                     # lunge moved the camera; target lost
    counting_from = monitor.now() + gb.REACQUIRE_GRACE
    feed(NAN, 2.0)                     # 3 s invalid in total: would already be "gone"
    assert monitor.absence_reason() is not None
    assert monitor.absence_reason(counting_from) is None
    feed(1.2, 0.5)                     # detector finds them again
    assert monitor.absence_reason(counting_from) is None


def test_after_lunge_absent_person_still_ends_encounter(setup):
    monitor, feed, _, _ = setup
    feed(1.2, 1.0)
    counting_from = monitor.now() + gb.REACQUIRE_GRACE
    feed(NAN, gb.REACQUIRE_GRACE + gb.LOST_TIMEOUT + 0.2)
    assert monitor.absence_reason(counting_from) is not None


def test_grace_never_excuses_a_dead_receiver(setup):
    monitor, feed, wait, _ = setup
    feed(1.2, 1.0)
    counting_from = monitor.now() + 10
    wait(gb.LOST_TIMEOUT + 0.1)
    assert "no detector message" in monitor.absence_reason(counting_from)


def test_watch_for_person_returns_early(setup, monkeypatch):
    monitor, feed, _, _ = setup
    feed(1.2, 1.0)
    monkeypatch.setattr(gb, "WAIT_PERIOD", 0.01)
    brain = gb.GuardBrain.__new__(gb.GuardBrain)
    brain.presence = types.SimpleNamespace(is_present=lambda: True)
    started = gb.time.monotonic()
    assert brain.watch_for_person(5) is True
    assert gb.time.monotonic() - started < 0.5
    brain.presence = types.SimpleNamespace(is_present=lambda: False)
    assert brain.watch_for_person(0.05) is False


def test_patrol_angles_stay_in_range_and_step():
    sweep = gb.patrol_angles()
    assert all(gb.PATROL_MIN - 1e-9 <= a <= gb.PATROL_MAX + 1e-9 for a in sweep)
    steps = [abs(b - a) for a, b in zip(sweep, sweep[1:] + sweep[:1])]
    assert max(steps) <= gb.PATROL_STEP + 1e-9
