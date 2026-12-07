"""Behavior contracts tested without ROS, GPIO, or network timing."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "linux"))
from behavior import Behavior, Observation, observation_from_snapshot
from run_insultinel import validate_config


def config():
    return {
        "controller": {"tick_hz": 20, "confirm_s": 2, "release_s": .2,
                       "insult_range_m": 4, "source_timeout_s": .5, "startup_timeout_s": 30},
        "fusion": {"host": "127.0.0.1", "port": 8767},
        "face": {"host": "127.0.0.1", "port": 8768, "heartbeat_hz": 10, "timeout_s": .5},
        "arm": {"joint_names": [f"joint_{i}" for i in range(1, 7)],
                "idle_deg": [0, 0, 0, -90, -90, -90],
                "lunge_deg": [0, -35, 55, -90, 0, -90],
                "scan_min_deg": -70, "scan_max_deg": 70, "scan_step_deg": 5,
                "velocity_scale": .1, "acceleration_scale": .1,
                "motion_timeout_s": 20, "joint_state_timeout_s": 1}}


class FakeArm:
    ready = True
    joint1_deg = 12
    status = "idle"
    error = ""
    busy = False

    def __init__(self):
        self.moves = []
        self.cancels = 0
        self.hold_cancel = False

    def move(self, pose):
        assert not self.busy
        self.moves.append(pose)
        self.busy, self.status = True, "running"

    def complete(self):
        self.busy, self.status = False, "succeeded"

    def cancel(self):
        self.cancels += 1
        if self.busy and not self.hold_cancel:
            self.busy, self.status = False, "cancelled"


class FakeFace:
    def __init__(self):
        self.active = False

    def set_active(self, active):
        self.active = active


class BehaviorTests(unittest.TestCase):
    def setUp(self):
        self.arm, self.face = FakeArm(), FakeFace()
        self.brain = Behavior(self.arm, self.face, config(), log=lambda _: None)

    def observed(self, eligible=False, person=1, frame=1, live=True):
        return Observation(live, eligible, ("session", person) if eligible else None,
                           ("session", frame), "test")

    def tick(self, now, eligible=False, person=1, frame=1, live=True, face=True):
        return self.brain.tick(self.observed(eligible, person, frame, live), face, now)

    def scanning(self):
        self.tick(0)
        self.assertEqual(self.brain.state, "startup")
        self.arm.complete()
        self.tick(.1)
        self.assertEqual(self.brain.state, "scanning")

    def lunging(self):
        self.scanning()
        self.tick(.2, eligible=True)
        self.tick(.3, eligible=True, frame=2)
        self.tick(2.4, eligible=True, frame=3)
        self.assertEqual(self.brain.state, "lunging")

    def insulting(self):
        self.lunging()
        self.assertFalse(self.face.active)
        self.arm.complete()
        self.tick(2.5, eligible=True, frame=4)
        self.assertEqual(self.brain.state, "insulting")
        self.assertTrue(self.face.active)

    def test_waits_for_components_before_initial_motion(self):
        self.tick(0, live=False)
        self.tick(1, face=False)
        self.assertEqual(self.arm.moves, [])
        self.assertEqual(self.tick(31, live=False), "fault")

    def test_first_target_pauses_sweep_and_confirmation_waits_for_stop(self):
        self.scanning()
        self.tick(.2)
        self.assertTrue(self.arm.busy)
        self.arm.hold_cancel = True
        self.tick(.3, eligible=True)
        self.tick(3, eligible=True, frame=2)
        self.assertIsNone(self.brain.confirm_since)
        self.assertEqual(len(self.arm.moves), 2)
        self.arm.busy, self.arm.status = False, "cancelled"
        self.tick(3.1, eligible=True, frame=3)
        self.tick(5.2, eligible=True, frame=4)
        self.assertEqual(self.brain.state, "lunging")
        self.assertEqual(self.arm.moves[-1][0], 12)

    def test_same_cached_frame_cannot_confirm(self):
        self.scanning()
        self.tick(.2, eligible=True)
        self.tick(.3, eligible=True)
        self.tick(5, eligible=True)
        self.assertEqual(self.brain.state, "confirming")

    def test_different_person_restarts_confirmation(self):
        self.scanning()
        self.tick(.2, eligible=True)
        self.tick(.3, eligible=True, frame=2)
        self.tick(2.2, eligible=True, person=2, frame=3)
        self.tick(2.5, eligible=True, person=2, frame=4)
        self.assertEqual(self.brain.state, "confirming")
        self.tick(4.3, eligible=True, person=2, frame=5)
        self.assertEqual(self.brain.state, "lunging")

    def test_audio_only_starts_after_successful_lunge(self):
        self.insulting()

    def test_normal_loss_debounces_then_returns_and_scans(self):
        self.insulting()
        self.tick(3)
        self.tick(3.1)
        self.assertTrue(self.face.active)
        self.tick(3.21)
        self.assertFalse(self.face.active)
        self.assertEqual(self.brain.state, "returning")
        self.tick(3.3)
        self.assertEqual(self.arm.moves[-1][0], 12)
        self.arm.complete()
        self.tick(3.5)
        self.assertEqual(self.brain.state, "scanning")

    def test_loss_during_lunge_waits_for_cancellation_before_returning(self):
        self.lunging()
        self.arm.hold_cancel = True
        self.tick(2.5)
        self.tick(2.71)
        count = len(self.arm.moves)
        self.tick(3)
        self.assertEqual(len(self.arm.moves), count)
        self.arm.busy, self.arm.status = False, "cancelled"
        self.tick(3.1)
        self.assertEqual(len(self.arm.moves), count + 1)

    def test_stale_input_stops_speech_immediately_and_fault_latches(self):
        self.insulting()
        self.tick(3, live=False)
        self.assertFalse(self.face.active)
        self.assertEqual(self.brain.state, "fault")
        self.tick(4, eligible=True)
        self.assertEqual(self.brain.state, "fault")

    def test_face_disconnect_cancels_and_faults(self):
        self.lunging()
        self.tick(2.5, eligible=True, face=False)
        self.assertEqual(self.brain.state, "fault")
        self.assertGreater(self.arm.cancels, 0)

    def test_failed_or_timed_out_motion_does_not_start_speech(self):
        self.lunging()
        self.arm.status, self.arm.error = "failed", "plan rejected"
        self.tick(2.5, eligible=True)
        self.assertEqual(self.brain.state, "fault")
        self.assertFalse(self.face.active)

    def test_motion_timeout_latches_without_submitting_return(self):
        self.lunging()
        count = len(self.arm.moves)
        self.tick(23, eligible=True)
        self.assertEqual(self.brain.state, "fault")
        self.assertEqual(len(self.arm.moves), count)
        self.assertFalse(self.face.active)

    def test_shutdown_disables_speech(self):
        self.insulting()
        self.brain.stop()
        self.assertFalse(self.face.active)


class ObservationTests(unittest.TestCase):
    def packet(self):
        return {"valid": True, "simulated": False, "captured_at": 100,
                "session": "a", "seq": 1, "ultrasonic": {"captured_at": 100},
                "zone_target": {"active": True, "distance_m": 1.2, "person_id": 3,
                                "apparel": "no_duke_cue"}}

    def test_distance_and_stream_validity(self):
        packet = self.packet()
        self.assertTrue(observation_from_snapshot(packet, 100.1).eligible)
        self.assertFalse(observation_from_snapshot(packet, 100.6).live)
        self.assertFalse(observation_from_snapshot(packet, 100.1, insult_range=1).eligible)
        packet["zone_target"]["distance_m"] = None
        self.assertFalse(observation_from_snapshot(packet, 100.1).eligible)
        self.assertTrue(observation_from_snapshot(packet, 100.1).live)
        packet["ultrasonic"]["captured_at"] = 99
        self.assertFalse(observation_from_snapshot(packet, 100.1).live)

    def test_bad_configuration_rejected(self):
        settings = config()
        self.assertIs(validate_config(settings), settings)
        settings["arm"]["lunge_deg"][0] = float("nan")
        with self.assertRaises(ValueError):
            validate_config(settings)


if __name__ == "__main__":
    unittest.main()
