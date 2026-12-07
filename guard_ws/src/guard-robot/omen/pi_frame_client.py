"""Omen side of the arm camera: newest frames from pi_camera_server.py.

PiFrameStream behaves like Wynton's LatestCapture (read(), release(),
last_timestamp), so duke_vision_radar.py and calibrate_camera.py can use it in
place of a webcam (add_pi_stream.py adds the --pi-stream option to both).

last_timestamp is the frame's capture time on the Pi, expressed on this
machine's time.monotonic() scale, so duke_vision_radar.py's existing line

    frame_stamp = time.time() - (time.monotonic() - captured)

gives back exactly the Pi's capture time, the same clock that stamps the
HC-SR04 pings. Frames older than max_age (0.5 s, as for the sensor) or
from the future are dropped, so a slow link or a clock problem shows up as
missing frames, never as old frames used as new.

Quick look from the Omen (needs the SSH tunnel to the Pi):
    python pi_frame_client.py 127.0.0.1:8879
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time

import cv2
import numpy as np

MAX_FRAME_BYTES = 8 * 1024 * 1024


def parse_address(address: str) -> tuple[str, int]:
    host, _, port = address.rpartition(":")
    if not host or not port.isdigit() or not 1 <= int(port) <= 65535:
        raise ValueError(f"expected HOST:PORT, got {address!r}")
    return host, int(port)


def check_header(header: dict, now: float, max_age: float, allow_simulated: bool) -> None:
    """Raise ValueError naming the problem if a frame header is unusable."""
    if not isinstance(header, dict) or header.get("v") != 1 or header.get("type") != "pi_camera_frame":
        raise ValueError("bad_frame_header")
    size, seq, stamp = header.get("bytes"), header.get("seq"), header.get("captured_at")
    if not isinstance(size, int) or not 0 < size <= MAX_FRAME_BYTES:
        raise ValueError("bad_frame_size")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 1 or not isinstance(header.get("session"), str):
        raise ValueError("bad_frame_sequence")
    if header.get("simulated") is not False and not allow_simulated:
        raise ValueError("simulated_frames_refused")
    if not isinstance(stamp, (int, float)) or isinstance(stamp, bool) or not math.isfinite(stamp):
        raise ValueError("bad_frame_timestamp")


class PiFrameStream:
    def __init__(self, address: str = "127.0.0.1:8879", max_age: float = 0.5,
                 allow_simulated: bool = False, timeout: float = 10.0) -> None:
        self.host, self.port = parse_address(address)
        self.max_age, self.allow_simulated, self.timeout = max_age, allow_simulated, timeout
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._latest = None   # (frame, monotonic-equivalent capture time, captured_at, seq)
        self._sequence = self._delivered = 0
        self.last_timestamp = None
        self.last_captured_at = None
        self.status = "connecting"
        self.dropped_stale = 0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # Compatibility with cv2.VideoCapture-style callers.
    def isOpened(self) -> bool:  # noqa: N802
        return True

    def set(self, *args) -> bool:
        return False  # resolution is chosen on the Pi (--width/--height there)

    def _set_status(self, status: str) -> None:
        if status != self.status:
            print(f"[arm camera] {status}", flush=True)
            self.status = status

    def read(self):
        """(True, frame) for the newest frame not yet returned; waits up to
        timeout seconds, then (False, None)."""
        with self._condition:
            self._condition.wait_for(lambda: self._sequence != self._delivered or self._stop.is_set(),
                                     timeout=self.timeout)
            if self._sequence == self._delivered or self._stop.is_set():
                print(f"[arm camera] no fresh frame for {self.timeout:.0f} s ({self.status})", flush=True)
                return False, None
            self._delivered = self._sequence
            frame, self.last_timestamp, self.last_captured_at, _ = self._latest
            return True, frame

    def release(self) -> None:
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        self._thread.join(timeout=2)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=1) as connection:
                    # A file object cannot continue after a timeout, so a 5 s silence
                    # ends this connection and the loop reconnects.
                    connection.settimeout(5.0)
                    self._receive(connection.makefile("rb"))
            except (OSError, ValueError) as error:
                self._set_status(f"connection problem: {error}")
            self._stop.wait(0.5)

    def _receive(self, stream) -> None:
        previous = None
        self._set_status("connected, waiting for frames")
        while not self._stop.is_set():
            line = stream.readline(4097)
            if not line:
                raise ValueError("Pi camera server closed the connection")
            if len(line) > 4096 or not line.endswith(b"\n"):
                raise ValueError("oversized_frame_header")
            header = json.loads(line)
            check_header(header, time.time(), self.max_age, self.allow_simulated)
            data = stream.read(header["bytes"])
            if len(data) != header["bytes"]:
                raise ValueError("frame_cut_short")
            identity = header["session"], header["seq"]
            if previous and identity[0] == previous[0] and identity[1] <= previous[1]:
                raise ValueError("repeated_or_out_of_order_frame")
            previous = identity
            now_wall, now_mono = time.time(), time.monotonic()
            age = now_wall - header["captured_at"]
            if not -0.05 <= age <= self.max_age:
                self.dropped_stale += 1
                self._set_status(f"dropping frames {age * 1000:.0f} ms old "
                                 "(slow link or Pi/Omen clocks out of sync)")
                continue
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("undecodable_jpeg")
            self._set_status("receiving frames")
            with self._condition:
                self._sequence += 1
                self._latest = (frame, now_mono - age, header["captured_at"], header["seq"])
                self._condition.notify_all()


def main() -> None:
    import sys

    stream = PiFrameStream(sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1:8879")
    shown, started = 0, time.monotonic()
    try:
        while True:
            ok, frame = stream.read()
            if not ok:
                break
            shown += 1
            age_ms = 1000 * (time.time() - stream.last_captured_at)
            cv2.putText(frame, f"{shown / (time.monotonic() - started):.1f} fps | age {age_ms:.0f} ms",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 255), 2)
            cv2.imshow("Arm camera - Q to quit", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        stream.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
