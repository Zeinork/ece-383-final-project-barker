#!/usr/bin/env python3
"""Persistent Pi mouth/audio service; localhost TCP normally forwarded with SSH."""
from __future__ import annotations

import argparse
import json
import logging
import math
from pathlib import Path
import shutil
import signal
import socket
import socketserver
import subprocess
import threading
import time
import wave

LOG = logging.getLogger("insultinel.face")
FILES = ("insult_0.wav", "insult_1.wav", "insult_2.wav", "final_statement.wav")


def load_schedules(path):
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if set(raw) != set(FILES):
        raise ValueError("Schedules must contain the four supplied audio filenames")
    for filename, events in raw.items():
        previous = -1.0
        if not isinstance(events, list) or not events:
            raise ValueError(f"Empty/invalid schedule for {filename}")
        for event in events:
            if not isinstance(event, list) or len(event) != 2:
                raise ValueError(f"Invalid event for {filename}")
            stamp, action = event
            if (not isinstance(stamp, (int, float)) or isinstance(stamp, bool)
                    or not math.isfinite(stamp) or stamp < 0 or stamp < previous
                    or action not in ("open", "close")):
                raise ValueError(f"Invalid event for {filename}")
            previous = stamp
    return raw


class CommandState:
    """A command lease shared with one playback worker, which alone owns GPIO."""
    def __init__(self, timeout=.5):
        self.timeout = timeout
        self.condition = threading.Condition()
        self.requested = False
        self.received = 0.0
        self.generation = 0
        self.ready = False
        self.failure = None
        self.reason = "starting"
        self.stopping = False

    def _disable(self, reason):
        if self.requested:
            self.generation += 1
        self.requested = False
        self.reason = reason
        self.condition.notify_all()

    def deactivate(self, reason):
        with self.condition:
            self._disable(reason)

    def accept(self, active):
        with self.condition:
            if not self.ready or self.failure or self.stopping:
                return False
            self._expire()
            if active != self.requested:
                self.generation += 1
            self.requested = active
            self.received = time.monotonic()
            self.reason = "enabled" if active else "disabled"
            self.condition.notify_all()
            return True

    def status(self):
        with self.condition:
            self._expire()
            return {"ready": bool(self.ready and not self.failure and not self.stopping),
                    "active": bool(self.requested and self.ready and not self.failure),
                    "reason": self.failure or self.reason}

    def _expire(self):
        if self.requested and time.monotonic() - self.received > self.timeout:
            self._disable("command_timeout")

    def active(self, generation):
        with self.condition:
            self._expire()
            return (self.ready and not self.failure and not self.stopping
                    and self.requested and self.generation == generation)

    def wait_active(self):
        with self.condition:
            while not self.stopping and not self.failure:
                self._expire()
                if self.requested:
                    return self.generation
                self.condition.wait(.02)
            return None

    def wait(self, generation, seconds):
        deadline = time.monotonic() + max(0.0, seconds)
        with self.condition:
            while self.active(generation):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return True
                self.condition.wait(min(.02, remaining))
            return False

    def fail(self, error):
        with self.condition:
            self.failure = f"playback_error: {type(error).__name__}: {error}"
            self.ready = False
            self._disable(self.failure)

    def stop(self):
        with self.condition:
            self.stopping = True
            self.ready = False
            self._disable("shutdown")


class PiHardware:
    def __init__(self, args):
        import RPi.GPIO as GPIO
        self.gpio, self.pin = GPIO, args.pin_board
        self.open_angle, self.closed_angle = args.open_angle, args.closed_angle
        self.servo = None
        GPIO.setmode(GPIO.BOARD)
        try:
            GPIO.setup(self.pin, GPIO.OUT)
            self.servo = GPIO.PWM(self.pin, 50)
            self.servo.start(self._duty(self.closed_angle))
        except BaseException:
            GPIO.cleanup(self.pin)
            raise

    @staticmethod
    def _duty(angle):
        return 2 + angle / 18

    def mouth(self, opened):
        self.servo.ChangeDutyCycle(self._duty(self.open_angle if opened else self.closed_angle))

    def close(self):
        try:
            self.mouth(False)
            time.sleep(.2)
        finally:
            try:
                if self.servo is not None:
                    self.servo.stop()
            finally:
                self.gpio.cleanup(self.pin)


class DryHardware:
    def __init__(self, args):
        self.opened = None

    def mouth(self, opened):
        if opened != self.opened:
            LOG.debug("dry-run mouth %s", "open" if opened else "closed")
            self.opened = opened

    def close(self):
        self.mouth(False)


def stop_process(process):
    """A slow audio player must not indefinitely block cancellation."""
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=.3)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=.3)


class PlaybackWorker(threading.Thread):
    def __init__(self, state, args, schedules, hardware_factory=None, popen=subprocess.Popen):
        super().__init__(name="mouth-playback", daemon=True)
        self.state, self.args, self.schedules = state, args, schedules
        self.factory = hardware_factory or (DryHardware if args.dry_run else PiHardware)
        self.popen = popen

    def wait(self, generation, seconds, process=None):
        deadline = time.monotonic() + max(0.0, seconds)
        while self.state.active(generation):
            if process is not None:
                code = process.poll()
                if code is not None and code != 0:
                    raise RuntimeError(f"Audio player exited with {code}")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return True
            if not self.state.wait(generation, min(.02, remaining)):
                return False
        return False

    def play(self, hardware, filename, generation):
        process = None
        try:
            if not self.state.active(generation):
                return False
            path = Path(self.args.audio_dir) / filename
            LOG.info("%s%s", "dry-run " if self.args.dry_run else "playing ", filename)
            if not self.args.dry_run:
                process = self.popen([self.args.player, str(path)])
            start = time.monotonic() + self.args.sound_delay
            for event_time, action in self.schedules[filename]:
                if not self.wait(generation, start + event_time - time.monotonic(), process):
                    return False
                hardware.mouth(action == "open")
            if process is not None:
                while process.poll() is None:
                    if not self.wait(generation, .02, process):
                        return False
                if process.returncode != 0:
                    raise RuntimeError(f"Audio player exited with {process.returncode}")
            else:
                with wave.open(str(path), "rb") as audio:
                    duration = audio.getnframes() / audio.getframerate()
                if not self.wait(generation, start + duration - time.monotonic()):
                    return False
            return self.state.active(generation)
        finally:
            try:
                hardware.mouth(False)
            finally:
                stop_process(process)

    def run(self):
        hardware = None
        try:
            hardware = self.factory(self.args)
            hardware.mouth(False)
            with self.state.condition:
                self.state.ready = True
                self.state.reason = "disabled"
                self.state.condition.notify_all()
            while (generation := self.state.wait_active()) is not None:
                for filename in FILES:
                    if not self.play(hardware, filename, generation):
                        break
                    if not self.state.wait(generation, self.args.gap):
                        break
        except Exception as error:
            LOG.exception("Mouth playback stopped")
            self.state.fail(error)
        finally:
            if hardware is not None:
                try:
                    hardware.close()
                except Exception as error:
                    self.state.fail(error)
                    LOG.exception("Could not release mouth servo")
            with self.state.condition:
                self.state.ready = False
                self.state.condition.notify_all()


def validate_command(command, previous, session, timeout=.5, now=None):
    if not isinstance(command, dict) or command.get("v") != 1 or command.get("type") != "face_command":
        raise ValueError("bad_command_schema")
    identity, seq = command.get("session"), command.get("seq")
    if not isinstance(identity, str) or not 1 <= len(identity) <= 128:
        raise ValueError("bad_session")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0 or seq <= previous:
        raise ValueError("repeated_or_out_of_order_command")
    if session is not None and identity != session:
        raise ValueError("session_changed_without_reconnect")
    if type(command.get("active")) is not bool:
        raise ValueError("active_must_be_boolean")
    stamp = command.get("sent_at")
    age = (time.time() if now is None else now) - stamp if isinstance(stamp, (int, float)) else math.inf
    if isinstance(stamp, bool) or not math.isfinite(age) or not -.05 <= age <= timeout:
        raise ValueError("stale_command_or_clock_mismatch")
    return identity, seq


class FaceHandler(socketserver.BaseRequestHandler):
    def handle(self):
        if not self.server.controller_lock.acquire(blocking=False):
            self.reply(None, None, ready=False, active=False, reason="controller_already_connected")
            return
        state = self.server.state
        state.deactivate("waiting_for_command")
        session, previous, buffered = None, -1, b""
        last_command = time.monotonic()
        final_reason = "disconnected"
        self.request.settimeout(.1)
        try:
            while not state.stopping:
                if time.monotonic() - last_command > state.timeout:
                    final_reason = "command_timeout"
                    state.deactivate(final_reason)
                    break
                try:
                    chunk = self.request.recv(8192)
                except socket.timeout:
                    state.status()
                    continue
                if not chunk:
                    break
                buffered += chunk
                lines = buffered.split(b"\n")
                buffered = lines.pop()
                if len(buffered) > 8192 or any(len(line) > 8192 for line in lines):
                    raise ValueError("oversized_command")
                for line in lines:
                    command = json.loads(line)
                    session, previous = validate_command(command, previous, session, state.timeout)
                    state.accept(command["active"])
                    last_command = time.monotonic()
                    self.reply(session, previous, **state.status())
        except (OSError, ValueError, TypeError, UnicodeError) as error:
            state.deactivate("invalid_command_or_disconnect")
            self.reply(session, previous, ready=False, active=False, reason=str(error))
        finally:
            state.deactivate(final_reason)
            self.server.controller_lock.release()

    def reply(self, session, seq, **status):
        try:
            self.request.sendall((json.dumps({"v": 1, "type": "face_status", "session": session,
                                            "seq": seq, **status}, allow_nan=False) + "\n").encode())
        except OSError:
            pass


class FaceServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address, state):
        self.state = state
        self.controller_lock = threading.Lock()
        super().__init__(address, FaceHandler)


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8768)
    p.add_argument("--timeout", type=float, default=.5)
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--audio-dir", type=Path, default=Path(__file__).resolve().parent)
    p.add_argument("--schedules", type=Path, default=Path(__file__).with_name("mouth_schedules.json"))
    p.add_argument("--player", default="pw-play")
    p.add_argument("--pin-board", type=int, default=11)
    p.add_argument("--open-angle", type=float, default=125)
    p.add_argument("--closed-angle", type=float, default=165)
    p.add_argument("--sound-delay", type=float, default=.2)
    p.add_argument("--gap", type=float, default=2.0)
    p.add_argument("--verbose", action="store_true")
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if (not 1 <= args.port <= 65535 or args.pin_board != 11
            or not math.isfinite(args.timeout) or not .1 <= args.timeout <= 2
            or not all(math.isfinite(v) and 0 <= v <= 180 for v in (args.open_angle, args.closed_angle))
            or not all(math.isfinite(v) and 0 <= v <= 10 for v in (args.sound_delay, args.gap))):
        p.error("Invalid settings; mouth uses physical BOARD pin 11, separate from sonar pins 16/18")
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    try:
        schedules = load_schedules(args.schedules)
        for filename in FILES:
            with wave.open(str(args.audio_dir / filename), "rb") as audio:
                if audio.getframerate() <= 0 or audio.getnframes() <= 0:
                    raise ValueError(f"Empty audio: {filename}")
        if not args.dry_run and shutil.which(args.player) is None:
            raise ValueError(f"Audio player not found: {args.player}")
    except (OSError, ValueError, wave.Error) as error:
        p.error(str(error))
    state = CommandState(args.timeout)
    worker = PlaybackWorker(state, args, schedules)
    stopping = threading.Event()
    def stop(_signum, _frame):
        state.stop()
        stopping.set()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        with FaceServer((args.host, args.port), state) as server:
            server.timeout = .1
            # Reserve the port before touching GPIO. A duplicate service must
            # not initialize/clean up a pin already owned by the first service.
            worker.start()
            LOG.info("Face service listening at %s:%s%s", args.host, args.port,
                     " (dry-run)" if args.dry_run else "")
            while not stopping.is_set() and not state.failure:
                server.handle_request()
    except OSError:
        LOG.exception("Could not run mouth server")
        return 1
    finally:
        state.stop()
        if worker.ident is not None:
            worker.join(timeout=2)
    return 1 if state.failure or worker.is_alive() else 0


if __name__ == "__main__":
    raise SystemExit(main())
