"""Arm camera link: pi_camera_server.py -> pi_frame_client.py -> duke_vision_radar.py.

Runs Wynton's real vision program (models replaced, as in his test_radar_app.py)
on simulated Pi frames, after add_pi_stream.py has patched it.
    python -m pytest tests/test_arm_camera.py -v
"""

import contextlib
import io
import json
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

import duke_vision_radar as app
from fusion_receiver import FusionReader
from pi_camera_server import sensor_time_to_wall
from pi_frame_client import PiFrameStream
from ultrasonic_pi import RangePackets, RangeServer

HERE = Path(__file__).resolve().parents[1]


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def pi_camera():
    port = free_port()
    process = subprocess.Popen([sys.executable, str(HERE / "pi_camera_server.py"), "--serve",
                                "--simulate", "--port", str(port), "--fps", "15"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    yield f"127.0.0.1:{port}"
    process.terminate()
    process.wait(timeout=5)


class SimulatedOK(PiFrameStream):
    def __init__(self, address):
        super().__init__(address, allow_simulated=True)


# ------------------------------------------------------------------ pieces


def test_sensor_timestamp_conversion():
    assert sensor_time_to_wall(9_900_000_000, 1000.0, 10_000_000_000) == (pytest.approx(999.9), "sensor")
    assert sensor_time_to_wall(None, 1000.0, 10_000_000_000) == (1000.0, "capture_return")
    assert sensor_time_to_wall(1, 1000.0, 10_000_000_000)[1] == "capture_return"  # implausibly old


def test_simulated_frames_refused_by_default(pi_camera):
    stream = PiFrameStream(pi_camera, timeout=1.5)
    try:
        ok, _ = stream.read()
        assert not ok
        assert "simulated_frames_refused" in stream.status
    finally:
        stream.release()


def test_frames_carry_pi_capture_time(pi_camera):
    stream = SimulatedOK(pi_camera)
    try:
        for _ in range(5):
            ok, frame = stream.read()
            assert ok and frame.shape == (480, 640, 3)
            # duke_vision_radar.py's own formula must give back the Pi's capture time
            frame_stamp = time.time() - (time.monotonic() - stream.last_timestamp)
            assert abs(frame_stamp - stream.last_captured_at) < 0.005
            assert 0 <= time.time() - stream.last_captured_at < 0.5
    finally:
        stream.release()


def test_old_frames_are_dropped():
    """A frame stamped 2 s ago (slow link or clock skew) is never delivered."""
    port = free_port()
    server = socket.create_server(("127.0.0.1", port))

    def send_old_frame():
        connection, _ = server.accept()
        import cv2
        data = cv2.imencode(".jpg", np.zeros((48, 64, 3), np.uint8))[1].tobytes()
        header = {"v": 1, "type": "pi_camera_frame", "session": "s", "seq": 1,
                  "captured_at": time.time() - 2, "bytes": len(data), "simulated": False}
        connection.sendall((json.dumps(header) + "\n").encode() + data)
        time.sleep(2)
        connection.close()

    threading.Thread(target=send_old_frame, daemon=True).start()
    stream = PiFrameStream(f"127.0.0.1:{port}", timeout=1.0)
    try:
        ok, _ = stream.read()
        assert not ok and stream.dropped_stale == 1
    finally:
        stream.release()
        server.close()


# ------------------------------------------------------- whole program


def test_arm_camera_drives_wynton_program_to_linux_receiver(pi_camera):
    sensor_server = RangeServer(port=0)
    fusion_port = free_port()
    receiver = FusionReader(port=fusion_port)
    stop, observed = threading.Event(), []

    def fixtures():
        packets = RangePackets()
        while not stop.is_set():
            sensor_server.publish(packets.make(1.2))
            target = receiver.zone_target()
            if target["active"]:
                observed.append(target)
            stop.wait(.02)

    worker = threading.Thread(target=fixtures, daemon=True)
    worker.start()
    box = np.array([200, 60, 440, 470], np.float32)  # centred person in a 640x480 frame
    points = np.zeros((17, 3), np.float32)
    region = SimpleNamespace(kind="shirt", image=np.full((200, 150, 3), 75, np.uint8),
                             box=np.array([230, 160, 410, 380]), complete=True)
    detector = SimpleNamespace(detect=lambda frame: [(box.copy(), points.copy())])
    objects = SimpleNamespace(detect=lambda frame: [], people=[], scene_objects=[])
    runtime = SimpleNamespace(load=lambda model: object(), loaded={})
    args = ["duke_vision_radar.py", "--headless", "--no-ocr", "--max-frames", "25", "--aligned",
            "--hfov", "53.5", "--serve-fusion", "--fusion-port", str(fusion_port),
            "--range-port", str(sensor_server.server_address[1]), "--pi-stream", pi_camera]
    output = io.StringIO()
    try:
        with patch("sys.argv", args), patch.object(app, "InferenceRuntime", return_value=runtime), \
                patch.object(app, "PersonDetector", return_value=detector), \
                patch.object(app, "RadarObjects", return_value=objects), \
                patch.object(app.ApparelClassifier, "predict", return_value=.001), \
                patch.object(app, "clothing_regions", return_value=[region]), \
                patch.object(app, "PiFrameStream", SimulatedOK), \
                contextlib.redirect_stdout(output):
            app.main()
        frames = [json.loads(line) for line in output.getvalue().splitlines()
                  if line.startswith("{") and '"vision_range_fusion"' in line]
        assert len(frames) == 25
        assert all(f["camera_source"] == "live" for f in frames)
        assert observed, "no eligible measured distance reached the laptop receiver"
        assert all(row["distance_m"] == 1.2 and row["apparel"] == "no_duke_cue" for row in observed)
    finally:
        stop.set()
        worker.join(timeout=1)
        receiver.close()
        sensor_server.close()


def test_pi_stream_cannot_be_combined_with_webcam_options():
    with patch("sys.argv", ["duke_vision_radar.py", "--pi-stream", "127.0.0.1:1", "--picamera"]), \
            contextlib.redirect_stderr(io.StringIO()), pytest.raises(SystemExit):
        app.main()
