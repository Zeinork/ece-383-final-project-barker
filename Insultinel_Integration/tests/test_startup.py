"""Exercise startup cleanup with real child processes; no SSH or ROS required."""

from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest import mock

LINUX = Path(__file__).resolve().parents[1] / 'linux'
sys.path.insert(0, str(LINUX))
import start_linux


@unittest.skipUnless(os.name == 'posix', 'Linux process groups are required')
class StartupTests(unittest.TestCase):
    def test_cleanup_stops_controller_before_dependencies(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'stopped.txt'
            supervisor = start_linux.Supervisor()
            try:
                for name in ('dependency', 'controller'):
                    ready = Path(directory) / f'{name}.ready'
                    source = (
                        'import signal,time,sys\n'
                        'from pathlib import Path\n'
                        f'output=Path({str(output)!r})\n'
                        'def stop(signum, frame):\n'
                        f'    with output.open("a") as file: file.write({name!r}+"\\n")\n'
                        '    sys.exit(0)\n'
                        'signal.signal(signal.SIGINT,stop)\n'
                        f'Path({str(ready)!r}).touch()\n'
                        'while True: time.sleep(.01)\n'
                    )
                    with redirect_stdout(io.StringIO()):
                        supervisor.start(name, [sys.executable, '-c', source])
                    deadline = time.monotonic() + 3
                    while not ready.exists() and time.monotonic() < deadline:
                        time.sleep(.01)
                    self.assertTrue(ready.exists(), f'{name} did not start')
                with redirect_stdout(io.StringIO()):
                    supervisor.close()
                self.assertEqual(output.read_text().splitlines(), ['controller', 'dependency'])
                self.assertTrue(all(process.poll() == 0 for _, process in supervisor.children))
            finally:
                with redirect_stdout(io.StringIO()):
                    supervisor.close()

    def test_failed_dependency_is_reported(self):
        supervisor = start_linux.Supervisor()
        try:
            with redirect_stdout(io.StringIO()):
                process = supervisor.start('test dependency', [sys.executable, '-c', 'raise SystemExit(7)'])
            process.wait(timeout=3)
            with self.assertRaisesRegex(RuntimeError, 'test dependency exited with code 7'):
                supervisor.check_dependencies()
        finally:
            with redirect_stdout(io.StringIO()):
                supervisor.close()

    def test_demo_cannot_enable_hardware(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as caught:
            start_linux.main(['--demo', '--arm', 'ros'])
        self.assertEqual(caught.exception.code, 2)

    def test_real_bringup_requires_explicit_arm_mode_and_robot_ip(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as caught:
            start_linux.main(['--bringup', 'real'])
        self.assertEqual(caught.exception.code, 2)

    def test_tcp_requires_ssh_target(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as caught:
            start_linux.main(['--face', 'tcp'])
        self.assertEqual(caught.exception.code, 2)

    def test_existing_face_tunnel_needs_no_pi_ssh_or_new_tunnel(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'config.json'
            config.write_text('{"arm": {"poses_verified": false}, "face": {"host": "127.0.0.1", "port": 8768}}')
            with mock.patch.object(start_linux, 'Supervisor') as supervisor_class:
                supervisor = supervisor_class.return_value
                supervisor.start.return_value.poll.return_value = 0
                result = start_linux.main(['--config', str(config), '--face', 'tcp', '--face-tunnel', 'existing'])
                self.assertEqual(result, 0)
                supervisor.start.assert_called_once()
                name, command = supervisor.start.call_args.args
                self.assertEqual(name, 'Insultinel controller')
                self.assertIn('tcp', command)
                self.assertNotIn('ssh', command)
                supervisor.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
