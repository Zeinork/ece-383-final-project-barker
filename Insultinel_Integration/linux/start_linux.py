#!/usr/bin/env python3
"""Own the Linux startup processes and stop the controller before its dependencies."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent


def stop_process(process, grace=5.0):
    """Stop only this launcher's process group, including ROS launch descendants."""
    if process.poll() is not None:
        # A launcher can exit while a descendant remains in its group.
        grace = 0
    for sig, timeout in ((signal.SIGINT, grace), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=max(timeout, .01))
        except subprocess.TimeoutExpired:
            continue
        # Check the group too: a reaped launch process can leave descendants.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            break


class Supervisor:
    def __init__(self):
        self.children = []

    def start(self, name, command):
        print(f"Starting {name}.", flush=True)
        process = subprocess.Popen(command, start_new_session=True)
        self.children.append((name, process))
        return process

    def check_dependencies(self, controller=None):
        for name, process in self.children:
            if process is not controller and process.poll() is not None:
                raise RuntimeError(f"{name} exited with code {process.returncode}")

    def close(self):
        # Added last: controller gets its cleanup while ROS and SSH still work.
        for name, process in reversed(self.children):
            print(f"Stopping {name}.", flush=True)
            stop_process(process)


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument('--config', type=Path, default=HERE.parent / 'config.json')
    result.add_argument('--pi-ssh', help='Pi SSH alias or USER@HOST, using existing keys')
    result.add_argument('--face-tunnel', choices=('ssh', 'existing'), default='ssh',
                        help='Create a direct Pi tunnel, or use an already forwarded face endpoint')
    result.add_argument('--ssh-key', type=Path)
    result.add_argument('--pi-face-port', type=int, default=8768)
    result.add_argument('--bringup', choices=('existing', 'real'), default='existing')
    result.add_argument('--robot-ip', help='Address posted at the physical arm station')
    result.add_argument('--arm', choices=('dry-run', 'ros'), default='dry-run')
    result.add_argument('--face', choices=('dry-run', 'tcp'), default='dry-run')
    result.add_argument('--demo', action='store_true')
    result.add_argument('--duration', type=float, default=20.0, help='Demo duration in seconds')
    return result


def main(argv=None):
    arguments = parser()
    args = arguments.parse_args(argv)
    if args.demo and (args.arm != 'dry-run' or args.face != 'dry-run' or args.bringup != 'existing'):
        arguments.error('--demo requires dry-run arm/face and --bringup existing')
    if not 1 <= args.pi_face_port <= 65535:
        arguments.error('--pi-face-port must be 1..65535')
    if not math.isfinite(args.duration) or args.duration <= 0:
        arguments.error('--duration must be positive')
    if args.bringup == 'real' and (args.arm != 'ros' or not args.robot_ip):
        arguments.error('--bringup real requires --arm ros and --robot-ip')
    if args.face == 'tcp' and args.face_tunnel == 'ssh' and (not args.pi_ssh or args.pi_ssh.startswith('-') or any(c.isspace() for c in args.pi_ssh)):
        arguments.error('--face tcp requires --pi-ssh USER@HOST or an SSH alias')
    if args.ssh_key and not args.ssh_key.is_file():
        arguments.error('--ssh-key file does not exist')
    if args.arm == 'ros' and not shutil.which('ros2'):
        arguments.error('ros2 is unavailable; source ROS and your workspace or use start_linux.sh')

    with args.config.open(encoding='utf-8') as file:
        config = json.load(file)
    if args.arm == 'ros' and config['arm'].get('poses_verified') is not True:
        arguments.error('Validate the configured poses and set arm.poses_verified=true before --arm ros')

    controller_command = [sys.executable, '-u', str(HERE / 'run_insultinel.py'),
                          '--config', str(args.config.resolve()), '--arm', args.arm, '--face', args.face]
    if args.demo:
        controller_command += ['--demo', '--duration', str(args.duration)]

    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    old_handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    supervisor = Supervisor()
    try:
        if args.face == 'tcp' and args.face_tunnel == 'ssh':
            if not shutil.which('ssh'):
                raise RuntimeError('ssh executable is unavailable')
            face = config['face']
            host, port = face.get('host', '127.0.0.1'), int(face.get('port', 8768))
            if host != '127.0.0.1' or not 1 <= port <= 65535:
                raise ValueError('The launcher tunnel requires face.host=127.0.0.1 and a valid face.port')
            # Detect an old launcher instead of connecting to a process we do not own.
            with socket.socket() as probe:
                probe.bind((host, port))
            command = ['ssh', '-N', '-T', '-o', 'BatchMode=yes', '-o', 'ExitOnForwardFailure=yes',
                       '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2',
                       '-L', f'127.0.0.1:{port}:127.0.0.1:{args.pi_face_port}']
            if args.ssh_key:
                command += ['-i', str(args.ssh_key.resolve())]
            command.append(args.pi_ssh)
            supervisor.start('Pi mouth SSH tunnel', command)
            for _ in range(10):
                if stopping:
                    return 130
                supervisor.check_dependencies()
                time.sleep(.1)

        if args.bringup == 'real':
            supervisor.start('Kinova driver', ['ros2', 'launch', 'kortex_bringup', 'gen3_lite.launch.py',
                                              f'robot_ip:={args.robot_ip}', 'gripper:=gen3_lite_2f', 'launch_rviz:=false'])
            supervisor.start('MoveIt', ['ros2', 'launch', 'kinova_gen3_lite_moveit_config', 'robot.launch.py',
                                        f'robot_ip:={args.robot_ip}', 'launch_driver:=false'])
        supervisor.check_dependencies()
        if stopping:
            return 130
        controller = supervisor.start('Insultinel controller', controller_command)
        while not stopping:
            supervisor.check_dependencies(controller)
            result = controller.poll()
            if result is not None:
                return result
            time.sleep(.1)
        return 130
    except (OSError, ValueError, RuntimeError) as error:
        print(f'Startup stopped: {error}', file=sys.stderr, flush=True)
        return 1
    finally:
        supervisor.close()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
