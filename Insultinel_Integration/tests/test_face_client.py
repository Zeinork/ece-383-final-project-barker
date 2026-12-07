"""Exercise the actual TCP client against a small loopback Pi substitute."""
import json
from pathlib import Path
import socketserver
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "linux"))
from face_client import FaceClient


def eventually(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.01)
    return False


class Peer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self):
        self.messages = []
        self.acknowledge = True
        self.corrupt_ack = False
        super().__init__(("127.0.0.1", 0), Handler)
        self.thread = threading.Thread(target=self.serve_forever, kwargs={"poll_interval": .02}, daemon=True)
        self.thread.start()

    def close(self):
        self.shutdown()
        self.server_close()
        self.thread.join(timeout=1)


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            for line in self.rfile:
                command = json.loads(line)
                self.server.messages.append(command)
                if self.server.acknowledge:
                    status = {"v": 1, "type": "face_status", "session": command["session"],
                              "seq": command["seq"], "active": command["active"],
                              "ready": True, "reason": "ok"}
                    if self.server.corrupt_ack:
                        status["session"] = "wrong-connection"
                    self.wfile.write((json.dumps(status) + "\n").encode())
                    self.wfile.flush()
        except (OSError, ValueError):
            pass


class FaceClientTests(unittest.TestCase):
    def setUp(self):
        self.peer = Peer()
        self.client = FaceClient(port=self.peer.server_address[1], hz=20, timeout=.25)

    def tearDown(self):
        self.client.close()
        self.peer.close()

    def test_starts_false_and_controller_lease_expires_even_with_live_connection(self):
        self.assertTrue(eventually(lambda: self.client.ready))
        self.assertFalse(self.peer.messages[0]["active"])
        self.client.set_active(True)
        self.assertTrue(eventually(lambda: any(m["active"] for m in self.peer.messages)))
        self.assertTrue(eventually(lambda: not self.peer.messages[-1]["active"]))
        self.assertTrue(self.client.ready)

    def test_missing_ack_revokes_readiness(self):
        self.assertTrue(eventually(lambda: self.client.ready))
        self.peer.acknowledge = False
        self.assertTrue(eventually(lambda: not self.client.ready))

    def test_ack_for_another_connection_never_reports_ready(self):
        self.assertTrue(eventually(lambda: self.client.ready))
        self.peer.corrupt_ack = True
        self.assertTrue(eventually(lambda: not self.client.ready))

    def test_close_delivers_false(self):
        self.assertTrue(eventually(lambda: self.client.ready))
        self.client.set_active(True)
        self.assertTrue(eventually(lambda: any(m["active"] for m in self.peer.messages)))
        self.client.close()
        self.assertFalse(self.peer.messages[-1]["active"])
        self.assertFalse(self.client.ready)

    def test_rejects_non_boolean(self):
        with self.assertRaises(TypeError):
            self.client.set_active("False")


if __name__ == "__main__":
    unittest.main()
