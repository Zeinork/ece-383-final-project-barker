"""Live loopback fusion -> behavior -> face TCP, with NO robot or GPIO.

The fusion publisher is a test fixture using the live packet schema so the
unchanged receiver's full validation runs. Both actuator backends are fakes.
"""
import json
from pathlib import Path
import socketserver
import subprocess
import sys
import tempfile
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "linux"))
sys.path.insert(0, str(ROOT / "pi"))
from arm_control import DryArm
from behavior import Behavior, observation_from_snapshot
from face_client import FaceClient
from fusion_receiver import FusionReader
from say_insult import CommandState, FaceServer


class FusionHandler(socketserver.BaseRequestHandler):
    def handle(self):
        seq = 0
        try:
            while not self.server.stopping.is_set() and self.server.connected:
                seq += 1
                now = time.time()
                enabled = self.server.enabled
                person = {"id": 1, "apparel": "no_duke_cue", "bearing_deg": 0,
                          "distance_m": 1.2, "range_captured_at": now,
                          "range_verified": False, "association": "tentative",
                          "x_right_m": 0, "forward_m": 1.2}
                packet = {"v": 1, "type": "vision_range_fusion", "session": "fixture",
                          "seq": seq, "captured_at": now, "valid": True,
                          "simulated": False, "camera_source": "live",
                          "alignment_confirmed": True,
                          "green_zone": {"radius_m": 4, "min_range_m": .5,
                                         "center_bearing_deg": 0, "half_angle_deg": 7.5},
                          "status": "tentative_person_range" if enabled else "no_person",
                          "people": [person] if enabled else [], "objects": [],
                          "ultrasonic": {"valid": True, "distance_m": 1.2,
                                         "captured_at": now, "seq": seq}}
                self.request.sendall((json.dumps(packet) + "\n").encode())
                self.server.stopping.wait(.02)
        except OSError:
            pass


class FusionFixture(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self):
        self.enabled, self.connected = False, True
        self.stopping = threading.Event()
        super().__init__(("127.0.0.1", 0), FusionHandler)


class IntegrationTests(unittest.TestCase):
    def setUp(self):
        self.source = FusionFixture()
        self.state = CommandState(.5)
        # Deliberately no PlaybackWorker or GPIO: this fixture owns no actuator.
        self.state.ready = True
        self.face_server = FaceServer(("127.0.0.1", 0), self.state)
        for server in (self.source, self.face_server):
            thread = threading.Thread(target=server.serve_forever,
                                      kwargs={"poll_interval": .01}, daemon=True)
            thread.start()
        self.reader = FusionReader(port=self.source.server_address[1])
        self.face = FaceClient(port=self.face_server.server_address[1], hz=20, timeout=.3)
        config = json.loads((ROOT / "config.json").read_text())
        config["controller"].update(confirm_s=.12, release_s=.06)
        self.arm = DryArm(config["arm"], duration=.025)
        self.behavior = Behavior(self.arm, self.face, config, log=lambda _: None, now=time.monotonic())

    def tearDown(self):
        self.behavior.stop()
        self.face.close()
        self.reader.close()
        self.source.stopping.set()
        self.state.stop()
        for server in (self.source, self.face_server):
            server.shutdown()
            server.server_close()

    def until(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            observation = observation_from_snapshot(self.reader.snapshot(), time.time())
            self.behavior.tick(observation, self.face.ready, time.monotonic())
            if predicate():
                return
            time.sleep(.01)
        self.fail(f"condition not reached; state={self.behavior.state}, reason={self.behavior.reason}")

    def activate(self):
        self.until(lambda: self.behavior.state == "scanning")
        self.source.enabled = True
        self.until(lambda: self.behavior.state == "insulting" and self.state.status()["active"])

    def test_live_packet_drives_face_and_target_loss_returns_to_scan(self):
        self.activate()
        self.source.enabled = False
        self.until(lambda: self.behavior.state == "scanning" and not self.state.status()["active"])
        self.assertFalse(self.state.status()["active"])

    def test_source_disconnect_stops_face_and_latches_fault(self):
        self.activate()
        self.source.connected = False
        self.until(lambda: self.behavior.state == "fault" and not self.state.status()["active"])
        self.source.connected = True
        self.until(lambda: self.reader.snapshot().get("valid") is True)
        self.assertEqual(self.behavior.state, "fault")
        self.assertFalse(self.state.status()["active"])


class CommandLineIntegrationTests(unittest.TestCase):
    def test_controller_process_connects_to_real_servers_and_shuts_face_off(self):
        source = FusionFixture()
        source.enabled = True
        class RecordingState(CommandState):
            def __init__(self):
                super().__init__(.5)
                self.ready = True
                self.commands = []

            def accept(self, active):
                self.commands.append(active)
                return super().accept(active)

        state = RecordingState()
        face_server = FaceServer(("127.0.0.1", 0), state)
        for server in (source, face_server):
            threading.Thread(target=server.serve_forever,
                             kwargs={"poll_interval": .01}, daemon=True).start()
        try:
            config = json.loads((ROOT / "config.json").read_text())
            config["controller"].update(confirm_s=.1, release_s=.06)
            config["fusion"]["port"] = source.server_address[1]
            config["face"]["port"] = face_server.server_address[1]
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "config.json"
                path.write_text(json.dumps(config))
                result = subprocess.run(
                    [sys.executable, str(ROOT / "linux/run_insultinel.py"),
                     "--config", str(path), "--arm", "dry-run", "--face", "tcp", "--duration", "2"],
                    capture_output=True, text=True, timeout=6)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("STATE insulting", result.stdout)
            self.assertIn(True, state.commands)
            self.assertFalse(state.commands[-1])
            self.assertFalse(state.status()["active"])
        finally:
            source.stopping.set()
            state.stop()
            for server in (source, face_server):
                server.shutdown()
                server.server_close()


if __name__ == "__main__":
    unittest.main()
