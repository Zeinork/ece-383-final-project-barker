"""Arm camera frames for the Omen: OV5647 ("P5V04A SUNNY") module on the sentinel Pi.

Runs on the Pi beside ultrasonic_pi.py. Captures with Picamera2, stamps every
frame with its sensor capture time on the Pi's clock (the same clock that
stamps the HC-SR04 pings, so the Omen matches frames to pings without the
network delay getting in the way), JPEG-encodes it, and serves only the newest
frame on 127.0.0.1:8769. The Omen reaches it through its SSH tunnel and reads
it with pi_frame_client.py.

Protocol, per frame: one JSON header line, then exactly header["bytes"] bytes
of JPEG:
    {"v": 1, "type": "pi_camera_frame", "session": "...", "seq": 17,
     "captured_at": <Pi time.time() of exposure>, "timestamp_source": "sensor",
     "width": 640, "height": 480, "bytes": 41234, "simulated": false}
A slow reader simply gets fewer frames; there is never a backlog.

First, check the camera on its own (the OV5647 had capture timeouts before):
    rpicam-hello --list-cameras
    python3 pi_camera_server.py --check      # ~5 s: prints fps, saves camera_check.jpg
Then serve continuously (leave running):
    python3 pi_camera_server.py --serve
Test the link without a camera (frames are marked simulated; the Omen refuses
them unless told they are allowed, which only the tests do):
    python3 pi_camera_server.py --serve --simulate

Needs: sudo apt install -y python3-picamera2 python3-simplejpeg
(python3-opencv also works for JPEG encoding if simplejpeg is missing).
"""

from __future__ import annotations

import argparse
import json
import socketserver
from collections import deque
import threading
import time
import uuid

PORT = 8769


def log(text: str) -> None:
    print(f"[arm camera {time.strftime('%H:%M:%S')}] {text}", flush=True)


# --------------------------------------------------------------- timestamps


def sensor_time_to_wall(sensor_ns: int | None, now_wall: float, now_boot_ns: int) -> tuple[float, str]:
    """Convert libcamera's SensorTimestamp (ns on the boot clock) to time.time().

    Falls back to the current wall time if the value is missing or implausible
    (more than 1 s old or in the future), and says so in the second value.
    """
    if isinstance(sensor_ns, int) and sensor_ns > 0:
        age = (now_boot_ns - sensor_ns) / 1e9
        if 0 <= age <= 1.0:
            return now_wall - age, "sensor"
    return now_wall, "capture_return"


# ------------------------------------------------------------------ encoders


def make_encoder(quality: int):
    """A function BGR array -> JPEG bytes, using simplejpeg or OpenCV."""
    try:
        import simplejpeg

        return lambda frame: simplejpeg.encode_jpeg(frame, quality=quality, colorspace="BGR")
    except ImportError:
        import cv2

        params = [int(cv2.IMWRITE_JPEG_QUALITY), quality]

        def encode(frame):
            ok, data = cv2.imencode(".jpg", frame, params)
            if not ok:
                raise RuntimeError("JPEG encoding failed")
            return data.tobytes()

        return encode


# ------------------------------------------------------------------- sources


class PiCameraSource:
    """Picamera2 capture. RGB888 in Picamera2 is B,G,R byte order, which is
    what OpenCV and Wynton's models expect (same as his --picamera option)."""

    def __init__(self, width: int, height: int, fps: float) -> None:
        from picamera2 import Picamera2

        self.camera = Picamera2()
        config = self.camera.create_video_configuration(
            main={"size": (width, height), "format": "RGB888"}, buffer_count=4,
            controls={"FrameRate": fps})
        self.camera.configure(config)
        self.camera.start()
        log(f"camera started at {width}x{height}, {fps:g} fps requested")

    def capture(self):
        request = self.camera.capture_request()
        try:
            frame = request.make_array("main")
            sensor_ns = request.get_metadata().get("SensorTimestamp")
        finally:
            request.release()
        captured_at, source = sensor_time_to_wall(
            sensor_ns, time.time(), time.clock_gettime_ns(time.CLOCK_BOOTTIME))
        return frame, captured_at, source

    def close(self) -> None:
        self.camera.stop()
        self.camera.close()


class SimulatedSource:
    """Grey frames with a moving bar, paced like a camera. For link tests only."""

    def __init__(self, width: int, height: int, fps: float) -> None:
        import numpy as np

        self.np, self.width, self.height, self.period = np, width, height, 1 / fps
        self.count = 0
        self.next_at = time.monotonic()

    def capture(self):
        self.next_at += self.period
        time.sleep(max(0.0, self.next_at - time.monotonic()))
        frame = self.np.full((self.height, self.width, 3), 75, self.np.uint8)
        x = (self.count * 8) % self.width
        frame[:, x:x + 8] = 255
        self.count += 1
        return frame, time.time(), "simulated"

    def close(self) -> None:
        pass


# -------------------------------------------------------------------- server


class FrameHandler(socketserver.BaseRequestHandler):
    def handle(self) -> None:
        server = self.server
        log(f"reader connected ({server.readers + 1} now)")
        with server.condition:
            server.readers += 1
        last = None
        try:
            while not server.stopping.is_set():
                with server.condition:
                    server.condition.wait_for(
                        lambda: server.latest is not last or server.stopping.is_set(), timeout=0.5)
                    latest = server.latest
                if latest is None or latest is last:
                    continue
                header, data = latest
                self.request.sendall(header + data)
                last = latest
        except OSError:
            pass
        finally:
            with server.condition:
                server.readers -= 1
            log(f"reader disconnected ({server.readers} left)")


class FrameServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, port: int = PORT) -> None:
        self.condition = threading.Condition()
        self.stopping = threading.Event()
        self.latest = None
        self.readers = 0
        super().__init__(("127.0.0.1", port), FrameHandler)
        self.thread = threading.Thread(target=self.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        self.thread.start()

    def publish(self, header: bytes, data: bytes) -> None:
        with self.condition:
            self.latest = (header, data)
            self.condition.notify_all()

    def close(self) -> None:
        self.stopping.set()
        with self.condition:
            self.condition.notify_all()
        self.shutdown()
        self.server_close()


def frame_header(session: str, seq: int, captured_at: float, source: str,
                 width: int, height: int, size: int, simulated: bool) -> bytes:
    header = {"v": 1, "type": "pi_camera_frame", "session": session, "seq": seq,
              "captured_at": captured_at, "timestamp_source": source,
              "width": width, "height": height, "bytes": size, "simulated": simulated}
    return (json.dumps(header, allow_nan=False) + "\n").encode()


# ---------------------------------------------------------------------- main


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="capture for a few seconds, report, save camera_check.jpg")
    mode.add_argument("--serve", action="store_true", help="serve frames to the Omen continuously")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=15)
    parser.add_argument("--quality", type=int, default=80, help="JPEG quality 1-100")
    parser.add_argument("--simulate", action="store_true", help="synthetic frames, marked simulated")
    parser.add_argument("--check-seconds", type=float, default=5)
    args = parser.parse_args()
    if not (160 <= args.width <= 2592 and 120 <= args.height <= 1944 and 1 <= args.fps <= 30
            and 1 <= args.quality <= 100 and 1 <= args.port <= 65535):
        parser.error("invalid size, fps, quality or port")

    source = (SimulatedSource if args.simulate else PiCameraSource)(args.width, args.height, args.fps)
    encode = make_encoder(args.quality)
    server = FrameServer(args.port) if args.serve else None
    if server:
        log(f"serving on 127.0.0.1:{args.port}" + (" (SIMULATED frames)" if args.simulate else ""))
    session, seq = uuid.uuid4().hex, 0

    # Capture runs in its own thread so a hung capture (the old OV5647 timeouts)
    # is reported instead of silently freezing the server.
    last_frame_at = [time.monotonic()]
    failure: list[BaseException] = []
    stop = threading.Event()
    sizes, sources = deque(maxlen=300), set()  # recent JPEG sizes, for the --check report

    def capture_loop() -> None:
        nonlocal seq
        try:
            while not stop.is_set():
                frame, captured_at, stamp_source = source.capture()
                data = encode(frame)
                seq += 1
                last_frame_at[0] = time.monotonic()
                sizes.append(len(data))
                sources.add(stamp_source)
                if server:
                    height, width = frame.shape[:2]
                    server.publish(frame_header(session, seq, captured_at, stamp_source, width,
                                                height, len(data), args.simulate), data)
                if args.check and seq == 1:
                    with open("camera_check.jpg", "wb") as out:
                        out.write(data)
        except BaseException as error:  # reported by the main thread
            failure.append(error)

    worker = threading.Thread(target=capture_loop, daemon=True)
    started = time.monotonic()
    worker.start()
    warned = False
    try:
        while worker.is_alive():
            time.sleep(0.5)
            gap = time.monotonic() - last_frame_at[0]
            if gap > 3 and not warned:
                log(f"no frame for {gap:.0f} s: check the ribbon (seating, length, orientation), "
                    "the power supply, and `dmesg | tail` for camera timeouts")
                warned = True
            elif gap <= 3:
                warned = False
            if args.check and time.monotonic() - started >= args.check_seconds:
                break
        if failure:
            raise failure[0]
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=2)
        if server:
            server.close()
        source.close()
    if args.check:
        elapsed = time.monotonic() - started
        if not seq:
            raise SystemExit("FAILED: no frames captured. See the hints above.")
        mean_kb = sum(sizes) / len(sizes) / 1024
        log(f"OK: {seq} frames in {elapsed:.1f} s = {seq / elapsed:.1f} fps, "
            f"{mean_kb:.0f} KB/frame (~{seq / elapsed * mean_kb * 8 / 1024:.1f} Mbit/s), "
            f"timestamps from {', '.join(sorted(sources))}; saved camera_check.jpg")


if __name__ == "__main__":
    main()
