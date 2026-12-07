#!/usr/bin/env python3
"""Coordinate the Insultinel. Default adapters do not move physical hardware.

Run --demo for a finite local demonstration. For the physical system use the
sourced ROS environment, a verified configuration, --arm ros --face tcp.
"""

import argparse
import json
import math
from pathlib import Path
import signal
import threading
import time

from arm_control import DryArm, RosArm, checked_pose
from behavior import Behavior, Observation, observation_from_snapshot


class DryFace:
    ready = True
    reason = "dry_run"

    def __init__(self):
        self.active = False

    def set_active(self, active):
        if active != self.active:
            print(f"DRY MOUTH {'TRUE (speaking)' if active else 'FALSE (closed)'}", flush=True)
        self.active = active

    def close(self):
        self.set_active(False)


def validate_config(config):
    def positive(section, key, minimum=0, maximum=float("inf")):
        value = config[section][key]
        if (not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(value) or not minimum < value <= maximum):
            raise ValueError(f"{section}.{key} must be > {minimum} and <= {maximum}")

    for key in ("tick_hz", "confirm_s", "release_s", "source_timeout_s", "startup_timeout_s"):
        positive("controller", key)
    positive("controller", "insult_range_m", 0, 4)
    if config["controller"]["insult_range_m"] < .5:
        raise ValueError("controller.insult_range_m must be at least 0.5")
    positive("controller", "source_timeout_s", 0, .5)
    for section in ("fusion", "face"):
        if not isinstance(config[section]["host"], str) or not config[section]["host"]:
            raise ValueError(f"{section}.host must be nonempty")
        port = config[section]["port"]
        if not isinstance(port, int) or isinstance(port, bool) or not 1 <= port <= 65535:
            raise ValueError(f"{section}.port must be an integer between 1 and 65535")
    positive("face", "heartbeat_hz", 0, 100)
    positive("face", "timeout_s", 0, .5)
    if 1 / config["face"]["heartbeat_hz"] >= config["face"]["timeout_s"] / 2:
        raise ValueError("face heartbeat interval must be less than half the command timeout")
    names = config["arm"]["joint_names"]
    if len(names) != 6 or len(set(names)) != 6 or not all(isinstance(n, str) and n for n in names):
        raise ValueError("arm.joint_names must contain six unique names")
    for name in ("idle_deg", "lunge_deg"):
        checked_pose(config["arm"][name])
    for key in ("velocity_scale", "acceleration_scale"):
        positive("arm", key, 0, 1)
    for key in ("scan_step_deg", "motion_timeout_s", "joint_state_timeout_s"):
        positive("arm", key)
    low, high = config["arm"]["scan_min_deg"], config["arm"]["scan_max_deg"]
    if (not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                for v in (low, high)) or not low < high):
        raise ValueError("arm scan limits must be finite and increasing")
    if not low <= config["arm"]["idle_deg"][0] <= high:
        raise ValueError("initial idle joint_1 must lie inside the scan limits")
    return config


def demo_observation(elapsed, tick):
    # These synthetic observations enter only the dry controller. The live
    # FusionReader and original zone policy continue to reject simulated feeds.
    eligible = 1.5 <= elapsed < 7.0 or 11.0 <= elapsed < 17.5
    person = 1 if elapsed < 10 else 2
    return Observation(True, eligible, ("demo", person) if eligible else None,
                       ("demo", tick), "scripted_demo")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1] / "config.json")
    parser.add_argument("--arm", choices=("dry-run", "ros"), default="dry-run")
    parser.add_argument("--face", choices=("dry-run", "tcp"), default="dry-run")
    parser.add_argument("--demo", action="store_true", help="scripted targets; requires dry-run arm and face")
    parser.add_argument("--duration", type=float, default=0, help="stop after N seconds; demo defaults to 18 seconds")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("duration must be finite and nonnegative")
    if args.demo and (args.arm != "dry-run" or args.face != "dry-run"):
        parser.error("--demo requires --arm dry-run --face dry-run")
    try:
        config = validate_config(json.loads(args.config.read_text(encoding="utf-8")))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(f"configuration: {error}")
    if args.arm == "ros" and config["arm"].get("poses_verified") is not True:
        parser.error("arm.poses_verified is false; verify joint conventions, poses, and clearance before enabling ROS motion")
    duration = args.duration or (18.0 if args.demo else 0)
    stopped = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopped.set())
    arm = face = reader = behavior = None
    exit_code = 0
    try:
        print(f"Insultinel adapters: arm={args.arm}, face={args.face}, input={'scripted demo' if args.demo else 'live fusion'}", flush=True)
        arm = DryArm(config["arm"]) if args.arm == "dry-run" else RosArm(config["arm"])
        if args.face == "tcp":
            from face_client import FaceClient
            settings = config["face"]
            face = FaceClient(settings["host"], settings["port"],
                              hz=settings["heartbeat_hz"], timeout=settings["timeout_s"])
        else:
            face = DryFace()
        if not args.demo:
            from fusion_receiver import FusionReader
            reader = FusionReader(config["fusion"]["host"], config["fusion"]["port"])
        start = time.monotonic()
        behavior = Behavior(arm, face, config, log=lambda line: print(line, flush=True), now=start)
        tick, next_tick = 0, start
        while not stopped.is_set():
            now = time.monotonic()
            if duration and now - start >= duration:
                break
            observation = (demo_observation(now-start, tick) if args.demo else
                           observation_from_snapshot(reader.snapshot(), time.time(),
                                                     config["controller"]["source_timeout_s"],
                                                     config["controller"]["insult_range_m"]))
            behavior.tick(observation, face.ready, now)
            if behavior.state == "fault":
                exit_code = 2
                break
            tick += 1
            next_tick += 1 / config["controller"]["tick_hz"]
            if next_tick < now:
                next_tick = now
            stopped.wait(max(0, next_tick-time.monotonic()))
    except Exception as error:
        print(f"ERROR: {error}", flush=True)
        exit_code = 2
    finally:
        # Stop intent precedes cancellation and closing either connection.
        if face is not None:
            face.set_active(False)
        if behavior is not None:
            behavior.stop()
        if face is not None:
            face.close()
        if arm is not None:
            arm.close()
        if reader is not None:
            reader.close()
        print("STOPPED: speech disabled; arm cancellation requested.", flush=True)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
