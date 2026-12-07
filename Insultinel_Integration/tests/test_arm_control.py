"""Cancellation race regressions using a fake public MoveIt interface."""

from pathlib import Path
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "linux"))
from arm_control import MotionWorker, DryArm


SETTINGS = {"joint_state_timeout_s": .5, "motion_timeout_s": 2}


class FakeMoveIt:
    def __init__(self):
        self.planning = threading.Event()
        self.release_plan = threading.Event()
        self.executed = threading.Event()
        self.finished = threading.Event()
        self.accepted = threading.Event()
        self.cancel_calls = 0

    def plan(self, joint_positions):
        self.planning.set()
        self.release_plan.wait(2)
        return list(joint_positions)

    def execute(self, trajectory):
        self.executed.set()

    def wait_until_executed(self):
        self.finished.wait(2)
        return False

    def cancel_execution(self):
        self.cancel_calls += 1
        if self.accepted.is_set():
            self.finished.set()
            return True
        return False


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.moveit = FakeMoveIt()
        self.arm = MotionWorker(self.moveit, lambda: ((0.0,) * 6, time.monotonic()), SETTINGS)

    def wait_idle(self):
        deadline = time.monotonic() + 3
        while self.arm.busy and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertFalse(self.arm.busy)

    def tearDown(self):
        self.moveit.release_plan.set()
        self.moveit.accepted.set()
        self.moveit.finished.set()
        self.arm.close()

    def test_cancel_during_planning_prevents_late_execution(self):
        self.arm.move([0] * 6)
        self.assertTrue(self.moveit.planning.wait(.5))
        self.arm.cancel()
        self.moveit.release_plan.set()
        self.wait_idle()
        self.assertFalse(self.moveit.executed.is_set())
        self.assertEqual(self.arm.status, "cancelled")

    def test_cancel_retries_until_delayed_goal_acceptance_and_settling(self):
        self.moveit.release_plan.set()
        self.arm.move([0] * 6)
        self.assertTrue(self.moveit.executed.wait(.5))
        self.arm.cancel()
        time.sleep(.15)
        self.assertTrue(self.arm.busy)
        with self.assertRaises(RuntimeError):
            self.arm.move([1] * 6)
        self.moveit.accepted.set()
        self.wait_idle()
        self.assertGreaterEqual(self.moveit.cancel_calls, 2)
        self.assertEqual(self.arm.status, "cancelled")

    def test_old_cancel_thread_finishes_before_next_motion(self):
        self.arm.move([0] * 6)
        self.assertTrue(self.moveit.planning.wait(.5))
        entered, release = threading.Event(), threading.Event()

        def slow_cancel():
            entered.set()
            release.wait(1)

        self.moveit.cancel_execution = slow_cancel
        self.arm.cancel()
        self.assertTrue(entered.wait(.5))
        self.moveit.release_plan.set()
        deadline = time.monotonic() + .5
        while self.arm._thread.is_alive() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertTrue(self.arm.busy)
        with self.assertRaises(RuntimeError):
            self.arm.move([1] * 6)
        release.set()
        self.wait_idle()

    def test_missing_cancel_api_rejected(self):
        with self.assertRaises(RuntimeError):
            MotionWorker(object(), lambda: ((0.0,) * 6, time.monotonic()), SETTINGS)

    def test_broken_cancel_api_faults_even_when_trajectory_finishes_naturally(self):
        attempts = threading.Event()

        def broken_cancel():
            attempts.set()
            raise RuntimeError("cancellation transport unavailable")

        self.moveit.cancel_execution = broken_cancel
        self.moveit.release_plan.set()
        self.arm.move([0] * 6)
        self.assertTrue(self.moveit.executed.wait(.5))
        self.arm.cancel()
        self.assertTrue(attempts.wait(.5))
        self.moveit.finished.set()  # natural completion is not a working cancel
        self.wait_idle()
        self.assertEqual(self.arm.status, "failed")
        self.assertIn("persistent cancellation error", self.arm.error)

    def test_cancel_api_exception_can_recover_on_later_attempt(self):
        calls = []

        def recovered_cancel():
            calls.append(1)
            if len(calls) == 1:
                raise RuntimeError("transient transport failure")
            self.moveit.finished.set()
            return True

        self.moveit.cancel_execution = recovered_cancel
        self.moveit.release_plan.set()
        self.arm.move([0] * 6)
        self.assertTrue(self.moveit.executed.wait(.5))
        self.arm.cancel()
        self.wait_idle()
        self.assertEqual(self.arm.status, "cancelled")
        self.assertEqual(self.arm.error, "")

    def test_unchanging_sample_timestamp_cannot_confirm_a_stop(self):
        stamp = time.monotonic()
        self.arm = MotionWorker(self.moveit, lambda: ((0.0,) * 6, stamp),
                                {"joint_state_timeout_s": .5, "motion_timeout_s": .35})
        self.moveit.release_plan.set()
        self.moveit.accepted.set()
        self.arm.move([0] * 6)
        self.assertTrue(self.moveit.executed.wait(.5))
        self.arm.cancel()
        self.wait_idle()
        self.assertEqual(self.arm.status, "failed")
        self.assertIn("settled", self.arm.error)

    def test_simulator_never_imports_ros_and_tracks_completion(self):
        now = [0.0]
        arm = DryArm({}, duration=.5, clock=lambda: now[0])
        arm.move([12, 0, 0, 0, 0, 0])
        self.assertTrue(arm.busy)
        now[0] = 1
        self.assertFalse(arm.busy)
        self.assertEqual(arm.joint1_deg, 12)


if __name__ == "__main__":
    unittest.main()
