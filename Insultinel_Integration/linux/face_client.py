"""Persistent command connection to the Pi; no third-party dependencies.

set_active() is a renewable lease: even if this background thread survives a
stalled controller, it will stop requesting speech after timeout seconds.
"""

import json
import math
import socket
import threading
import time
import uuid


class FaceClient:
    def __init__(self, host="127.0.0.1", port=8768, hz=10, timeout=.5):
        if (not isinstance(hz, (int, float)) or not math.isfinite(hz) or hz <= 0
                or not isinstance(timeout, (int, float)) or not math.isfinite(timeout)
                or timeout <= 2 / hz):
            raise ValueError("face timeout must exceed two heartbeat periods")
        self.host, self.port, self.hz, self.timeout = host, port, hz, timeout
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closing = threading.Event()
        self._desired = False
        self._requested_at = 0.0
        self._ack_at = 0.0
        self._remote_ready = False
        self._reason = "not_connected"
        self._socket = None
        self._thread = threading.Thread(target=self._run, name="face-client", daemon=True)
        self._thread.start()

    @property
    def ready(self):
        with self._lock:
            return (not self._closing.is_set() and self._remote_ready
                    and time.monotonic() - self._ack_at <= self.timeout)

    @property
    def reason(self):
        with self._lock:
            if self._remote_ready and time.monotonic() - self._ack_at > self.timeout:
                return "status_timeout"
            return self._reason

    def set_active(self, active):
        if not isinstance(active, bool):
            raise TypeError("active must be a bool")
        with self._lock:
            changed = active != self._desired
            self._desired = active and not self._closing.is_set()
            self._requested_at = time.monotonic()
        if changed:
            self._wake.set()

    def _disconnected(self, reason):
        with self._lock:
            self._remote_ready = False
            self._ack_at = 0.0
            self._desired = False
            self._reason = reason

    def _run(self):
        while not self._closing.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=.25) as connection:
                    self._socket = connection
                    connection.settimeout(min(.25, self.timeout / 2))
                    session, seq, buffered = uuid.uuid4().hex, 0, b""
                    self._disconnected("waiting_for_status")
                    while True:
                        self._wake.clear()
                        with self._lock:
                            active = (seq > 0 and self._desired and not self._closing.is_set()
                                      and time.monotonic() - self._requested_at <= self.timeout)
                        seq += 1
                        command = {"v": 1, "type": "face_command", "session": session,
                                   "seq": seq, "sent_at": time.time(), "active": active}
                        connection.sendall((json.dumps(command, allow_nan=False) + "\n").encode())
                        while b"\n" not in buffered:
                            chunk = connection.recv(4096)
                            if not chunk:
                                raise ConnectionError("Pi disconnected")
                            buffered += chunk
                            if len(buffered) > 16384:
                                raise ValueError("oversized face status")
                        line, buffered = buffered.split(b"\n", 1)
                        status = json.loads(line)
                        if (not isinstance(status, dict) or status.get("v") != 1
                                or status.get("type") != "face_status"
                                or status.get("session") != session or status.get("seq") != seq
                                or type(status.get("ready")) is not bool
                                or type(status.get("active")) is not bool
                                or (not active and status["active"])):
                            raise ValueError("invalid face status")
                        with self._lock:
                            self._remote_ready = status["ready"]
                            self._ack_at = time.monotonic()
                            self._reason = str(status.get("reason", "ok"))
                            if not self._remote_ready:
                                self._desired = False
                        if self._closing.is_set() and not active:
                            return
                        self._wake.wait(1 / self.hz)
            except (OSError, ValueError, TypeError) as error:
                self._disconnected(str(error))
            finally:
                self._socket = None
            self._closing.wait(.3)

    def close(self):
        self._closing.set()
        self.set_active(False)
        self._wake.set()
        self._thread.join(timeout=1.0)
        connection = self._socket
        if self._thread.is_alive() and connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._thread.join(timeout=.5)
        self._disconnected("closed")
