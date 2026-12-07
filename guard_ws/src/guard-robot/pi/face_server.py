"""Curran's talking face as a service the guard robot can switch on and off.

Runs on the sensor Pi (sentinel), beside ultrasonic_pi.py, so the team needs
one Pi, not two. Put it in a folder with Curran's say_insult.py and the four
.wav files. It reuses Curran's mouth schedules straight from say_insult.py, so
regenerating them there is all it takes to update them. The servo stays on
physical pin 11 (BCM 17); the HC-SR04 uses BCM 23/24, so they do not clash.

While the robot says "start", the face cycles insult_0, insult_1, insult_2,
final_statement (then repeats), moving the mouth with each one and pausing
GAP seconds between them. "stop" cuts the audio and closes the mouth at once.
So does losing the connection, or hearing nothing for HEARTBEAT_TIMEOUT
seconds, so the face can never be left insulting on its own.

It talks to face_bridge.py (on the laptop running guard_brain) over one TCP
connection on the Pi's 127.0.0.1:PORT, which the laptop reaches with its own
SSH tunnel to the Pi (see TEAM_STARTUP.md). One text line per message:
    bridge -> face: "start" or "stop", resent about every 0.5 s
    face -> bridge: "speaking" or "idle", on every change and once a second

Run on the Pi (the WONDERBOOM speaker paired and connected first):
    python3 face_server.py

Test on any computer, with no servo or speaker (prints instead):
    python3 face_server.py --dry-run
"""

from __future__ import annotations

import argparse
import ast
import os
import socket
import subprocess
import threading
import time

PORT = 8768
HEARTBEAT_TIMEOUT = 2.0  # seconds without a command before the face goes quiet
STATUS_PERIOD = 1.0      # seconds between repeated status lines
GAP = 2.0                # seconds of silence between insults (as in say_insult.py)

# Curran's servo settings, from say_insult.py.
SOUND_DELAY = 0.2        # TUNE for Bluetooth speaker latency
SERVO_PIN = 11           # BOARD numbering (physical pin 11)
SERVO_BCM = 17           # the same pin in BCM numbering; the HC-SR04 uses BCM 23 and 24
OPEN_ANGLE = 125
CLOSED_ANGLE = 165


def log(text: str) -> None:
    print(f"[face {time.strftime('%H:%M:%S')}] {text}", flush=True)


# ----------------------------------------------------------------- schedules


def load_schedules(path: str) -> list[tuple[str, list[tuple[float, str]]]]:
    """(wav file, mouth schedule) pairs read from say_insult.py, in play order.

    Every variable named <name>_wav_schedule becomes (<name>.wav, schedule).
    Insults come first in name order; final_statement is always last.
    """
    with open(path, encoding="utf-8") as source:
        tree = ast.parse(source.read())
    found = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)
                and node.targets[0].id.endswith("_wav_schedule")):
            name = node.targets[0].id[: -len("_wav_schedule")]
            found[name] = [(float(t), str(a)) for t, a in ast.literal_eval(node.value)]
    if not found:
        raise ValueError(f"no *_wav_schedule lists found in {path}")
    order = sorted(found, key=lambda n: (n == "final_statement", n))
    return [(f"{name}.wav", found[name]) for name in order]


# --------------------------------------------------------------------- mouth


def pulse_us(angle: float) -> int:
    """Curran's duty cycle 2 + angle/18 percent of a 20 ms (50 Hz) frame, in microseconds."""
    return round((2 + angle / 18) / 100 * 20000)


class LgpioMouth:
    """The SG90 mouth servo through lgpio, the library ultrasonic_pi.py uses,
    so the sensor and the face can share one Pi. Same angles as say_insult.py."""

    def __init__(self, chip: int = 0) -> None:
        import lgpio  # sudo apt install -y python3-lgpio (already there for the sensor)
        self._lgpio = lgpio
        self._gpio = SERVO_BCM
        self._handle = lgpio.gpiochip_open(chip)
        lgpio.gpio_claim_output(self._handle, self._gpio, 0)
        self.close()

    def open(self) -> None:
        self._lgpio.tx_servo(self._handle, self._gpio, pulse_us(OPEN_ANGLE), 50)

    def close(self) -> None:
        self._lgpio.tx_servo(self._handle, self._gpio, pulse_us(CLOSED_ANGLE), 50)

    def shutdown(self) -> None:
        self.close()
        time.sleep(0.5)
        self._lgpio.tx_servo(self._handle, self._gpio, 0)  # stop pulses
        self._lgpio.gpiochip_close(self._handle)


class ServoMouth:
    """The SG90 mouth servo through RPi.GPIO, exactly as Curran tested it
    (--backend rpigpio). Set up once (say_insult.py set it up per insult)."""

    def __init__(self) -> None:
        import RPi.GPIO as GPIO  # only on the Pi
        self._gpio = GPIO
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(SERVO_PIN, GPIO.OUT)
        self._pwm = GPIO.PWM(SERVO_PIN, 50)
        self._pwm.start(0)
        self.close()

    def _angle(self, angle: float) -> None:
        self._pwm.ChangeDutyCycle(2 + angle / 18)

    def open(self) -> None:
        self._angle(OPEN_ANGLE)

    def close(self) -> None:
        self._angle(CLOSED_ANGLE)

    def shutdown(self) -> None:
        self.close()
        time.sleep(0.5)
        self._pwm.stop()
        self._gpio.cleanup()


class PrintMouth:
    """Stand-in for the servo in --dry-run: just counts movements."""

    def __init__(self) -> None:
        self.moves = 0

    def open(self) -> None:
        self.moves += 1

    def close(self) -> None:
        self.moves += 1

    def shutdown(self) -> None:
        pass


# ---------------------------------------------------------------------- face


class Face:
    """Plays insults while wanted; stops the moment it is not."""

    def __init__(self, schedules, mouth, dry_run: bool) -> None:
        self.schedules = schedules
        self.mouth = mouth
        self.dry_run = dry_run
        self.quiet = threading.Event()  # set = must be silent
        self.quiet.set()
        self.finished = threading.Event()
        self.speaking = False
        self._thread = threading.Thread(target=self._perform, daemon=True)
        self._thread.start()

    def want(self, insulting: bool) -> None:
        if insulting and self.quiet.is_set():
            log("start insulting")
            self.quiet.clear()
        elif not insulting and not self.quiet.is_set():
            log("stop insulting")
            self.quiet.set()

    def _perform(self) -> None:
        index = 0
        while not self.finished.is_set():
            if self.quiet.is_set():
                self.speaking = False
                index = 0  # the next person hears insult_0 first
                time.sleep(0.05)
                continue
            self.speaking = True
            wav, schedule = self.schedules[index % len(self.schedules)]
            if self._say(wav, schedule):
                index += 1
                self.quiet.wait(GAP)

    def _say(self, wav: str, schedule) -> bool:
        """One insult with mouth movement. False if stopped part-way."""
        log(f"saying {wav}")
        process = None if self.dry_run else subprocess.Popen(["pw-play", wav])
        start = time.monotonic() + SOUND_DELAY
        try:
            for event_time, action in schedule:
                if self.quiet.wait(max(0.0, start + event_time - time.monotonic())):
                    return False
                if action == "open":
                    self.mouth.open()
                elif action == "close":
                    self.mouth.close()
                else:
                    raise ValueError(f"Unknown action: {action}")
            # Let the audio finish (it runs slightly past the last syllable).
            while process is not None and process.poll() is None:
                if self.quiet.wait(0.05):
                    return False
            if process is not None and process.returncode != 0:
                log(f"pw-play exited with {process.returncode}; is the speaker connected?")
            return True
        finally:
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait()
            self.mouth.close()

    def shutdown(self) -> None:
        self.quiet.set()
        self.finished.set()
        self._thread.join(timeout=2)
        self.mouth.shutdown()


# ------------------------------------------------------------------- network


def serve_one(connection: socket.socket, face: Face) -> None:
    """Handle the bridge's connection until it closes or fails."""
    connection.settimeout(0.1)
    buffered = b""
    last_command = time.monotonic()
    sent, sent_at = None, 0.0
    while True:
        # Heartbeat: silence from the bridge means "stop".
        if time.monotonic() - last_command > HEARTBEAT_TIMEOUT and not face.quiet.is_set():
            log(f"no command for {HEARTBEAT_TIMEOUT:.0f} s")
            face.want(False)
        status = "speaking" if face.speaking else "idle"
        if status != sent or time.monotonic() - sent_at >= STATUS_PERIOD:
            connection.sendall(status.encode() + b"\n")
            sent, sent_at = status, time.monotonic()
        try:
            chunk = connection.recv(4096)
        except socket.timeout:
            continue
        if not chunk:
            return
        buffered += chunk
        *lines, buffered = buffered.split(b"\n")
        if len(buffered) > 4096:
            raise ValueError("oversized line")
        for line in lines:
            command = line.strip().decode(errors="replace")
            if command in ("start", "stop"):
                last_command = time.monotonic()
                face.want(command == "start")
            elif command:
                log(f"ignoring unknown command {command!r}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--schedules", default="say_insult.py",
                        help="file holding Curran's *_wav_schedule lists")
    parser.add_argument("--dry-run", action="store_true",
                        help="no servo or audio; for testing on any computer")
    parser.add_argument("--backend", choices=("lgpio", "rpigpio"), default="lgpio",
                        help="servo library: lgpio (shares the Pi with ultrasonic_pi.py) "
                             "or rpigpio (as in say_insult.py)")
    args = parser.parse_args()

    schedules = load_schedules(args.schedules)
    if not args.dry_run:
        missing = [wav for wav, _ in schedules if not os.path.exists(wav)]
        if missing:
            raise SystemExit(f"Missing audio files here: {', '.join(missing)}")
    log(f"loaded {len(schedules)} insults: {', '.join(w for w, _ in schedules)}")

    if args.dry_run:
        mouth = PrintMouth()
    elif args.backend == "lgpio":
        mouth = LgpioMouth()
    else:
        mouth = ServoMouth()
    face = Face(schedules, mouth, args.dry_run)
    server = socket.create_server(("127.0.0.1", args.port))
    log(f"waiting for face_bridge on 127.0.0.1:{args.port}")
    try:
        while True:
            connection, _ = server.accept()
            log("bridge connected")
            try:
                with connection:
                    serve_one(connection, face)
            except (OSError, ValueError) as error:
                log(f"connection error: {error}")
            # Whatever ended the connection, never keep insulting unattended.
            face.want(False)
            log("bridge disconnected")
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
        face.shutdown()
        log("Goodbye!")


if __name__ == "__main__":
    main()
