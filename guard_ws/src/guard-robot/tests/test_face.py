"""Tests for the face link: face_server.py (dry run) and FaceLink from face_bridge.py.

No Pi, servo, speaker or ROS needed. From the folder holding both files:

    python3 -m pytest test_face.py -v
"""

from __future__ import annotations

import socket
import subprocess
import sys
import textwrap
import threading
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
# In the team repo, face_server.py is in pi/ and face_bridge.py in robot_pc/.
for folder in (HERE, HERE.parent / "pi", HERE.parent / "robot_pc"):
    sys.path.insert(0, str(folder))
SERVER = next(p for p in (HERE / "face_server.py", HERE.parent / "pi" / "face_server.py") if p.exists())

from face_bridge import FaceLink  # noqa: E402
from face_server import load_schedules  # noqa: E402

# Same layout as Curran's say_insult.py (CRLF, lists inside the main block),
# with short schedules so the tests run quickly.
FAKE_SAY_INSULT = textwrap.dedent("""\
    import time\r
    if __name__ == "__main__":\r
        insult_1_wav_schedule= [(0.1, 'open'), (0.2, 'close')]\r
        final_statement_wav_schedule= [(0.1, 'open'), (0.2, 'close')]\r
        insult_0_wav_schedule= [(0.175, 'open'), (0.27, 'close'), (3.0, 'open'), (3.1, 'close')]\r
""")


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_for(condition, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def server(tmp_path):
    """A dry-run face_server on a free port; yields (port, log lines)."""
    (tmp_path / "say_insult.py").write_text(FAKE_SAY_INSULT, newline="")
    port = free_port()
    process = subprocess.Popen(
        [sys.executable, "-u", str(SERVER), "--dry-run",
         "--port", str(port), "--schedules", str(tmp_path / "say_insult.py")],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines: list[str] = []
    threading.Thread(target=lambda: lines.extend(process.stdout), daemon=True).start()
    assert wait_for(lambda: any("waiting for face_bridge" in l for l in lines), 5), lines
    yield port, lines
    process.terminate()
    process.wait(timeout=5)


def raw_client(port: int) -> tuple[socket.socket, list[str]]:
    """A plain socket to the server, collecting status lines in the background."""
    conn = socket.create_connection(("127.0.0.1", port))
    statuses: list[str] = []

    def read() -> None:
        buffered = b""
        try:
            while chunk := conn.recv(4096):
                buffered += chunk
                *done, buffered = buffered.split(b"\n")
                statuses.extend(d.decode() for d in done)
        except OSError:
            pass

    threading.Thread(target=read, daemon=True).start()
    return conn, statuses


# ----------------------------------------------------------------- schedules


def test_schedules_load_in_play_order(tmp_path):
    path = tmp_path / "say_insult.py"
    path.write_text(FAKE_SAY_INSULT, newline="")
    schedules = load_schedules(str(path))
    assert [wav for wav, _ in schedules] == ["insult_0.wav", "insult_1.wav", "final_statement.wav"]
    assert schedules[0][1][0] == (0.175, "open")


# ------------------------------------------------------------- face_server


def test_start_then_stop(server):
    port, lines = server
    conn, statuses = raw_client(port)
    assert wait_for(lambda: statuses and statuses[-1] == "idle", 2)
    conn.sendall(b"start\n")
    assert wait_for(lambda: statuses[-1] == "speaking", 1)
    assert wait_for(lambda: any("saying insult_0.wav" in l for l in lines), 1)
    conn.sendall(b"stop\n")
    assert wait_for(lambda: statuses[-1] == "idle", 1)
    conn.close()


def test_stop_interrupts_mid_insult(server):
    port, lines = server
    conn, statuses = raw_client(port)
    conn.sendall(b"start\n")
    assert wait_for(lambda: statuses and statuses[-1] == "speaking", 1)
    time.sleep(0.5)  # insult_0 runs to about 3.3 s
    started = time.monotonic()
    conn.sendall(b"stop\n")
    assert wait_for(lambda: statuses[-1] == "idle", 1)
    assert time.monotonic() - started < 0.5
    conn.close()


def test_silence_from_bridge_stops_the_face(server):
    port, lines = server
    conn, statuses = raw_client(port)
    conn.sendall(b"start\n")  # and then no heartbeat
    assert wait_for(lambda: statuses and statuses[-1] == "speaking", 1)
    assert wait_for(lambda: statuses[-1] == "idle", 3.5)
    assert any("no command for" in l for l in lines)
    conn.close()


def test_dropped_connection_stops_the_face(server):
    port, lines = server
    conn, statuses = raw_client(port)
    conn.sendall(b"start\n")
    assert wait_for(lambda: statuses and statuses[-1] == "speaking", 1)
    conn.close()
    assert wait_for(lambda: any("bridge disconnected" in l for l in lines), 2)
    # A fresh connection sees an idle face.
    conn2, statuses2 = raw_client(port)
    assert wait_for(lambda: statuses2 and statuses2[0] == "idle", 2)
    conn2.close()


# ------------------------------------------------------------- FaceLink


def test_bridge_link_end_to_end(server):
    port, lines = server
    seen: list[bool] = []
    link = FaceLink(seen.append, port=port, log=lambda _text: None)
    try:
        assert wait_for(lambda: link.connected, 3)
        assert wait_for(lambda: seen and seen[-1] is False, 2)
        link.set_command(True)
        assert wait_for(lambda: seen[-1] is True, 1)
        # Heartbeats keep it going well past the 2 s timeout.
        time.sleep(3)
        assert seen[-1] is True
        assert not any("no command for" in l for l in lines)
        link.set_command(False)
        assert wait_for(lambda: seen[-1] is False, 1)
    finally:
        link.close()


def test_bridge_reconnects_and_resends_command(tmp_path):
    (tmp_path / "say_insult.py").write_text(FAKE_SAY_INSULT, newline="")
    port = free_port()
    seen: list[bool] = []
    link = FaceLink(seen.append, port=port, log=lambda _text: None)
    link.set_command(True)  # the brain said "start" before the Pi was up
    try:
        time.sleep(1.5)
        assert not link.connected
        process = subprocess.Popen(
            [sys.executable, str(SERVER), "--dry-run", "--port", str(port),
             "--schedules", str(tmp_path / "say_insult.py")],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            assert wait_for(lambda: link.connected, 5)
            assert wait_for(lambda: seen and seen[-1] is True, 2)
        finally:
            process.terminate()
            process.wait(timeout=5)
        assert wait_for(lambda: not link.connected and seen[-1] is False, 3)
    finally:
        link.close()


def test_lgpio_pulses_match_curran_duty_cycle():
    from face_server import pulse_us
    # say_insult.py: duty 2 + angle/18 percent at 50 Hz (20 ms frame)
    assert pulse_us(125) == round((2 + 125 / 18) * 200)  # open, about 1789 us
    assert pulse_us(165) == round((2 + 165 / 18) * 200)  # closed, about 2233 us
    assert 500 <= pulse_us(125) < pulse_us(165) <= 2400  # inside the SG90's range
