"""Pi command lease, socket transport, and interruptible playback checks (no GPIO)."""
import json
import ast
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pi"))
import say_insult as face


def eventually(predicate, timeout=.7):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.005)
    return bool(predicate())


def command(seq=0, active=True, **overrides):
    value = {"v": 1, "type": "face_command", "session": "unit-controller",
             "seq": seq, "active": active, "sent_at": time.time()}
    value.update(overrides)
    return value


class RecordingHardware:
    def __init__(self, args):
        self.opened = False
        self.closed = False
        self.events = []

    def mouth(self, opened):
        self.opened = opened
        self.events.append((time.monotonic(), opened))

    def close(self):
        self.mouth(False)
        self.closed = True


class FakeProcess:
    def __init__(self, auto_exit=None, exit_code=0):
        self.started = time.monotonic()
        self.auto_exit, self.exit_code = auto_exit, exit_code
        self.returncode = None
        self.terminated = False
        self.killed = False

    def poll(self):
        if self.auto_exit is not None and time.monotonic() - self.started >= self.auto_exit:
            self.returncode = self.exit_code
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def kill(self):
        self.killed = True
        self.returncode = -9

    def wait(self, timeout=None):
        return self.returncode


class ProtocolTests(unittest.TestCase):
    def test_command_validation_rejects_replay_stale_and_bad_types(self):
        good = command()
        self.assertEqual(face.validate_command(good, -1, None), ("unit-controller", 0))
        for bad in (command(active="True"), command(seq=True), command(sent_at=time.time()-1),
                    command(sent_at=time.time()+1), command(sent_at=float("nan")),
                    command(session=""), command(type="other")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                face.validate_command(bad, -1, None)
        with self.assertRaises(ValueError):
            face.validate_command(good, 0, good["session"])
        with self.assertRaises(ValueError):
            face.validate_command(command(session="other"), -1, "unit-controller")

    def test_repeated_true_keeps_generation_and_new_activation_changes_it(self):
        state = face.CommandState(.05)
        state.ready = True
        state.accept(True)
        generation = state.generation
        state.accept(True)
        self.assertEqual(state.generation, generation)
        state.accept(False)
        state.accept(True)
        self.assertNotEqual(state.generation, generation)
        generation = state.generation
        time.sleep(.07)
        state.accept(True)
        self.assertNotEqual(state.generation, generation)

    def test_lease_expires_and_failure_cannot_report_ready(self):
        state = face.CommandState(.04)
        state.ready = True
        state.accept(True)
        generation = state.generation
        time.sleep(.06)
        self.assertFalse(state.active(generation))
        self.assertEqual(state.status()["reason"], "command_timeout")
        state.fail(RuntimeError("missing speaker"))
        self.assertFalse(state.accept(True))
        self.assertFalse(state.status()["ready"])
        self.assertFalse(state.status()["active"])


class PlaybackTests(unittest.TestCase):
    def start_worker(self, timeout=.5, auto_exit=None, exit_code=0, gap=2):
        state = face.CommandState(timeout)
        args = SimpleNamespace(dry_run=False, sound_delay=0, gap=gap,
                               audio_dir=ROOT / "pi", player="fake-player")
        hardware = RecordingHardware(args)
        starts = []
        def popen(argv):
            process = FakeProcess(auto_exit, exit_code)
            starts.append((argv, process))
            return process
        schedules = {filename: [[0.0, "open"], [.01 if auto_exit else 10.0, "close"]]
                     for filename in face.FILES}
        worker = face.PlaybackWorker(state, args, schedules, lambda _: hardware, popen)
        worker.start()
        self.addCleanup(lambda: (state.stop(), worker.join(timeout=1)))
        self.assertTrue(eventually(lambda: state.status()["ready"]))
        return state, worker, hardware, starts

    def test_false_interrupts_long_event_wait_and_next_true_restarts_first_clip(self):
        state, worker, hardware, starts = self.start_worker()
        state.accept(True)
        self.assertTrue(eventually(lambda: hardware.opened))
        state.accept(True)
        time.sleep(.03)
        self.assertEqual(len(starts), 1)
        began = time.monotonic()
        state.accept(False)
        self.assertTrue(eventually(lambda: starts[0][1].terminated and not hardware.opened))
        self.assertLess(time.monotonic() - began, .2)
        state.accept(True)
        self.assertTrue(eventually(lambda: len(starts) == 2))
        self.assertEqual(Path(starts[1][0][1]).name, "insult_0.wav")
        state.stop()
        worker.join(timeout=1)
        self.assertTrue(hardware.closed)

    def test_missing_heartbeat_interrupts_playback(self):
        state, _, hardware, starts = self.start_worker(timeout=.08)
        state.accept(True)
        self.assertTrue(eventually(lambda: hardware.opened))
        self.assertTrue(eventually(lambda: starts[0][1].terminated and not hardware.opened))
        self.assertEqual(state.status()["reason"], "command_timeout")

    def test_false_interrupts_interclip_gap(self):
        state, _, hardware, starts = self.start_worker(auto_exit=.025)
        state.accept(True)
        self.assertTrue(eventually(lambda: starts and starts[0][1].poll() == 0))
        state.accept(False)
        state.accept(True)
        self.assertTrue(eventually(lambda: len(starts) == 2, timeout=.3))
        self.assertEqual(Path(starts[1][0][1]).name, "insult_0.wav")

    def test_audio_failure_stops_worker_and_marks_not_ready(self):
        state, worker, hardware, _ = self.start_worker(auto_exit=.025, exit_code=1)
        with self.assertLogs(face.LOG, level="ERROR"):
            state.accept(True)
            self.assertTrue(eventually(lambda: state.failure is not None))
            worker.join(timeout=1)
        self.assertFalse(state.status()["ready"])
        self.assertFalse(state.status()["active"])
        self.assertTrue(hardware.closed)

    def test_player_that_ignores_terminate_is_killed_with_bounded_waits(self):
        process = FakeProcess()
        calls = []
        def stubborn_wait(timeout=None):
            calls.append(timeout)
            if not process.killed:
                raise subprocess.TimeoutExpired("fake", timeout)
            return -9
        process.wait = stubborn_wait
        face.stop_process(process)
        self.assertTrue(process.terminated)
        self.assertTrue(process.killed)
        self.assertEqual(calls, [.3, .3])

    def test_gpio_close_failure_still_terminates_audio(self):
        state = face.CommandState()
        state.ready = True
        state.accept(True)
        process = FakeProcess()
        args = SimpleNamespace(dry_run=False, sound_delay=0, gap=2,
                               audio_dir=ROOT / "pi", player="fake-player")
        schedules = {filename: [[0.0, "open"]] for filename in face.FILES}
        class FailingHardware:
            def mouth(self, opened):
                if opened:
                    state.accept(False)
                else:
                    raise RuntimeError("GPIO failed while closing")
        worker = face.PlaybackWorker(state, args, schedules, popen=lambda _: process)
        with self.assertRaisesRegex(RuntimeError, "GPIO failed"):
            worker.play(FailingHardware(), "insult_0.wav", state.generation)
        self.assertTrue(process.terminated)


class ScheduleTests(unittest.TestCase):
    def test_saved_schedules_are_valid_and_cover_every_recording(self):
        schedules = face.load_schedules(ROOT / "pi" / "mouth_schedules.json")
        self.assertEqual(set(schedules), set(face.FILES))
        for filename, events in schedules.items():
            self.assertEqual(events[-1][1], "close", filename)
            self.assertTrue((ROOT / "pi" / filename).is_file())

    @unittest.skipUnless((ROOT.parent / "upload" / "say_insult.py").exists(),
                         "Original attachment only exists in the integration workspace")
    def test_schedules_match_original_attachment_exactly(self):
        source = ast.parse((ROOT.parent / "upload" / "say_insult.py").read_text())
        original = {}
        for node in ast.walk(source):
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name) and target.id.endswith("_wav_schedule"):
                        name = target.id[:-len("_wav_schedule")] + ".wav"
                        original[name] = [list(event) for event in ast.literal_eval(node.value)]
        self.assertEqual(face.load_schedules(ROOT / "pi" / "mouth_schedules.json"), original)


class SocketTests(unittest.TestCase):
    def setUp(self):
        self.state = face.CommandState(.08)
        self.state.ready = True
        self.server = face.FaceServer(("127.0.0.1", 0), self.state)
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       kwargs={"poll_interval": .01}, daemon=True)
        self.thread.start()
        self.clients = []

    def tearDown(self):
        for client in self.clients:
            client.close()
        self.state.stop()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=1)

    def connect(self):
        client = socket.create_connection(self.server.server_address, timeout=.5)
        self.clients.append(client)
        return client

    def exchange(self, client, value):
        client.sendall((json.dumps(value) + "\n").encode())
        data = b""
        while not data.endswith(b"\n"):
            data += client.recv(8192)
        return json.loads(data)

    def test_ack_echoes_command_and_disconnect_disables_immediately(self):
        client = self.connect()
        reply = self.exchange(client, command(12))
        self.assertEqual((reply["session"], reply["seq"]), ("unit-controller", 12))
        self.assertTrue(reply["ready"])
        self.assertTrue(reply["active"])
        client.shutdown(socket.SHUT_RDWR)
        client.close()
        self.assertTrue(eventually(lambda: not self.state.status()["active"]))
        self.assertEqual(self.state.status()["reason"], "disconnected")

    def test_invalid_timestamp_rejects_command_and_closes_lease(self):
        client = self.connect()
        self.assertTrue(self.exchange(client, command())["active"])
        reply = self.exchange(client, command(1, sent_at=time.time()-1))
        self.assertFalse(reply["ready"])
        self.assertFalse(reply["active"])
        self.assertIn("stale_command", reply["reason"])
        self.assertTrue(eventually(lambda: not self.state.status()["active"]))

    def test_second_controller_cannot_take_over(self):
        client = self.connect()
        self.assertTrue(self.exchange(client, command())["active"])
        second = self.connect()
        reply = json.loads(second.recv(8192))
        self.assertFalse(reply["ready"])
        self.assertEqual(reply["reason"], "controller_already_connected")
        self.assertTrue(self.state.status()["active"])

    def test_missing_heartbeat_expires_even_with_open_socket(self):
        client = self.connect()
        self.assertTrue(self.exchange(client, command())["active"])
        self.assertTrue(eventually(lambda: not self.state.status()["active"]))
        self.assertEqual(self.state.status()["reason"], "command_timeout")

    def test_idle_heartbeat_timeout_releases_controller_slot(self):
        client = self.connect()
        self.assertFalse(self.exchange(client, command(active=False))["active"])
        self.assertTrue(eventually(lambda: not self.server.controller_lock.locked()))
        replacement = self.connect()
        self.assertTrue(self.exchange(replacement, command())["active"])

    def test_duplicate_service_bind_failure_does_not_start_hardware_worker(self):
        with patch.object(face.PlaybackWorker, "start") as start, \
                patch.object(face.signal, "signal"), patch.object(face.logging, "basicConfig"), \
                patch.object(face.LOG, "exception"):
            code = face.main(["--dry-run", "--port", str(self.server.server_address[1])])
        self.assertEqual(code, 1)
        start.assert_not_called()

    def test_socket_watchdog_closes_mouth_during_clip(self):
        args = SimpleNamespace(dry_run=False, sound_delay=0, gap=2,
                               audio_dir=ROOT / "pi", player="fake-player")
        hardware, process = RecordingHardware(args), FakeProcess()
        schedules = {filename: [[0.0, "open"], [10.0, "close"]] for filename in face.FILES}
        worker = face.PlaybackWorker(self.state, args, schedules, lambda _: hardware,
                                     lambda _: process)
        worker.start()
        self.addCleanup(lambda: (self.state.stop(), worker.join(timeout=1)))
        self.assertTrue(eventually(lambda: self.state.status()["ready"]))
        client = self.connect()
        self.assertTrue(self.exchange(client, command())["active"])
        self.assertTrue(eventually(lambda: hardware.opened))
        self.assertTrue(eventually(lambda: process.terminated and not hardware.opened))
        self.assertEqual(self.state.status()["reason"], "command_timeout")

    def test_socket_watchdog_interrupts_interclip_gap_and_restart_is_first_clip(self):
        args = SimpleNamespace(dry_run=False, sound_delay=0, gap=2,
                               audio_dir=ROOT / "pi", player="fake-player")
        hardware, starts = RecordingHardware(args), []
        def popen(argv):
            process = FakeProcess(.025)
            starts.append((argv, process))
            return process
        schedules = {filename: [[0.0, "open"], [.01, "close"]] for filename in face.FILES}
        worker = face.PlaybackWorker(self.state, args, schedules, lambda _: hardware, popen)
        worker.start()
        self.addCleanup(lambda: (self.state.stop(), worker.join(timeout=1)))
        self.assertTrue(eventually(lambda: self.state.status()["ready"]))
        client = self.connect()
        self.assertTrue(self.exchange(client, command())["active"])
        self.assertTrue(eventually(lambda: starts and starts[0][1].poll() == 0))
        self.assertTrue(eventually(lambda: not self.state.status()["active"]))
        client.shutdown(socket.SHUT_RDWR)
        client.close()
        self.assertTrue(eventually(lambda: not self.server.controller_lock.locked()))
        replacement = self.connect()
        self.assertTrue(self.exchange(replacement, command(0))["active"])
        self.assertTrue(eventually(lambda: len(starts) == 2, timeout=.3))
        self.assertEqual(Path(starts[1][0][1]).name, "insult_0.wav")


class GpioOwnershipTests(unittest.TestCase):
    def test_only_mouth_pin_is_released(self):
        from unittest.mock import Mock
        gpio = Mock()
        gpio.BOARD, gpio.OUT = 10, 0
        package = SimpleNamespace(GPIO=gpio)
        args = SimpleNamespace(pin_board=11, open_angle=125, closed_angle=165)
        with patch.dict(sys.modules, {"RPi": package, "RPi.GPIO": gpio}), patch.object(face.time, "sleep"):
            hardware = face.PiHardware(args)
            hardware.mouth(True)
            hardware.close()
        gpio.PWM.assert_called_once_with(11, 50)
        gpio.cleanup.assert_called_once_with(11)


if __name__ == "__main__":
    unittest.main()
