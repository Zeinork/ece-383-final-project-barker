"""ROS 2 side of Curran's face: connects guard_brain to face_server.py on the Pi.

    /guard/insult_cmd    (Bool, latched)  -> "start"/"stop" to the Pi
    /guard/insult_status (Bool)           <- True while the Pi is insulting

Run on the machine that runs guard_brain, in a sourced ROS 2 terminal:

    python3 face_bridge.py

The Pi must be running face_server.py, and this machine's SSH tunnel to the
Pi (-L 8768:127.0.0.1:8768, see TEAM_STARTUP.md) must be open, so that
127.0.0.1:8768 here reaches the Pi. Run the tunnel in the same Linux
environment as ROS (inside WSL if ROS is in WSL). The bridge reconnects by
itself if the Pi or tunnel restarts, and resends the current command every
0.5 s so the Pi can tell it is alive.

FaceLink below has no ROS in it, so it can be tested on any computer
(see test_face.py).
"""

from __future__ import annotations

import socket
import threading
import time
from collections.abc import Callable

HOST, PORT = "127.0.0.1", 8768
HEARTBEAT = 0.5  # seconds between repeated commands (face_server stops after 2 s of silence)

# Must match guard_brain.py.
INSULT_CMD_TOPIC = "/guard/insult_cmd"
INSULT_STATUS_TOPIC = "/guard/insult_status"


class FaceLink:
    """Keeps a connection to face_server.py and relays commands and status."""

    def __init__(self, on_status: Callable[[bool], None], host: str = HOST,
                 port: int = PORT, log: Callable[[str], None] = print) -> None:
        self._on_status, self._host, self._port, self._log = on_status, host, port, log
        self._insult = False
        self._changed = threading.Event()
        self._stop = threading.Event()
        self.connected = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set_command(self, insult: bool) -> None:
        """What the face should be doing; sent at once and then every HEARTBEAT."""
        self._insult = insult
        self._changed.set()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                with socket.create_connection((self._host, self._port), timeout=1) as conn:
                    self._serve(conn)
            except OSError as error:
                if self.connected:
                    self._log(f"Lost the face Pi: {error}")
            if self.connected:
                self._log("Face Pi disconnected; retrying.")
            self.connected = False
            self._on_status(False)  # unknown counts as not speaking
            self._stop.wait(1.0)

    def _serve(self, conn: socket.socket) -> None:
        conn.settimeout(0.05)
        self.connected = True
        self._log(f"Connected to the face Pi on {self._host}:{self._port}.")
        buffered, sent_at = b"", 0.0
        self._changed.set()  # send the current command straight away
        while not self._stop.is_set():
            if self._changed.is_set() or time.monotonic() - sent_at >= HEARTBEAT:
                self._changed.clear()
                conn.sendall(b"start\n" if self._insult else b"stop\n")
                sent_at = time.monotonic()
            try:
                chunk = conn.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                return
            buffered += chunk
            *lines, buffered = buffered.split(b"\n")
            for line in lines:
                status = line.strip().decode(errors="replace")
                if status in ("speaking", "idle"):
                    self._on_status(status == "speaking")
        # Closing down: tell the face to stop before hanging up.
        try:
            conn.sendall(b"stop\n")
        except OSError:
            pass


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init()
    node = Node("face_bridge")
    status_pub = node.create_publisher(Bool, INSULT_STATUS_TOPIC, 10)
    last_status: list[bool | None] = [None]

    def on_status(speaking: bool) -> None:
        status_pub.publish(Bool(data=speaking))
        if speaking != last_status[0]:
            node.get_logger().info("Face is speaking." if speaking else "Face is idle.")
            last_status[0] = speaking

    link = FaceLink(on_status, log=node.get_logger().info)

    def on_command(msg: Bool) -> None:
        node.get_logger().info(f"Brain says: {'start' if msg.data else 'stop'}.")
        link.set_command(msg.data)

    node.create_subscription(Bool, INSULT_CMD_TOPIC, on_command, latched)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        link.set_command(False)
        time.sleep(0.2)
        link.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
