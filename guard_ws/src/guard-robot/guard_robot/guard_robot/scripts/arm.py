"""The arm and its motion helpers, trimmed from the Lab 6 arm.py.

Removed from the Lab 6 version, because the face replaces the gripper:
  - GripperCommand, the finger helpers, and the gripper constants
  - TOUCH_LINKS (only needed for attaching a held block)
  - move_to_pose() and TOP_DOWN (they always point the end effector straight
    down, which suits a gripper but not a face that looks at a person)
  - the table.py import (only the gripper heights used MOUNT_OFFSET)
  - the grasp-watcher warning and the milestone-number parsing in run(),
    which now runs a single task

Added:
  - a speed factor on move_to_joints(), like the one move_to_pose() had
  - current_joint_positions() and robot_time() accessors for the brain
"""

from __future__ import annotations

import os
import signal
import threading
import time
from collections.abc import Callable

import rclpy
from moveit_msgs.srv import GetPositionFK
from pymoveit2 import MoveIt2
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

# MoveIt names for the planning group and the last link of the arm. If the
# face model renames the end link, change END_EFFECTOR_LINK to match.
PLANNING_GROUP = "arm"
BASE_LINK = "base_link"
END_EFFECTOR_LINK = "end_effector_link"

# Joint configurations from Lab 6, radians, joint_1 first.
# RETRACT is the Gen3 Lite's own folded pose. WORK is an elbow-up pose above
# the table. Both are kept as known-safe poses; the guard's own poses live in
# guard_brain.py.
RETRACT = [-0.0527, 0.3669, 2.59, -1.5359, -0.6988, -1.5189]
WORK = [0.40, 0.02, 2.27, -1.57, -0.84, 1.97]


class ArmNode(Node):
    """A ROS 2 node with MoveIt and measured joint positions."""

    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=ARM_JOINTS,
            base_link_name=BASE_LINK,
            end_effector_name=END_EFFECTOR_LINK,
            group_name=PLANNING_GROUP,
        )
        self._joint_positions: dict[str, float] = {}
        self._joint_stamp = 0.0
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)
        self._fk_client = self.create_client(GetPositionFK, "compute_fk")

    # ------------------------------------------------------------ measured state

    def _on_joint_state(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position):
            self._joint_positions[name] = position
        # The robot's own clock: simulated time in Gazebo, real time on the arm.
        self._joint_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def current_joint_positions(self) -> list[float] | None:
        """The latest measured arm joint angles, joint_1 first, in radians, or
        None before every arm joint has been reported on /joint_states."""
        if not all(name in self._joint_positions for name in ARM_JOINTS):
            return None
        return [self._joint_positions[name] for name in ARM_JOINTS]

    def robot_time(self) -> float:
        """Seconds on the robot's clock (simulated time in Gazebo), from the
        latest /joint_states message. Use this for timeouts, not time.time()."""
        return self._joint_stamp

    def wait_until_ready(self, timeout: float = 30.0) -> bool:
        """Wait for MoveIt to answer before sending it anything."""
        if not self._fk_client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(
                f"MoveIt did not start within {timeout:.0f} s. Is the sim.launch.py "
                "MoveIt launch still running in its own terminal?"
            )
            return False
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.moveit2.compute_fk() is not None:
                self.get_logger().info("MoveIt is ready.")
                return True
            time.sleep(1.0)
        self.get_logger().error(
            "MoveIt answered but could not compute the arm's current pose. Check "
            "the MoveIt terminal for errors."
        )
        return False

    # ------------------------------------------------------------------- motion

    def move_to_joints(
        self,
        joint_positions: list[float],
        speed: float = 1.0,
        attempts: int = 3,
    ) -> bool:
        """Plan and execute a joint-space motion, retrying a failed plan.

        speed scales velocity and acceleration, 0.01 to 1.0. Blocks until the
        motion finishes, so keep each motion short when the caller needs to
        react to new information between motions.
        """
        self.moveit2.max_velocity = speed
        self.moveit2.max_acceleration = speed
        try:
            for attempt in range(1, attempts + 1):
                trajectory = self.moveit2.plan(joint_positions=joint_positions)
                if trajectory is None:
                    self.get_logger().warn(f"Planning attempt {attempt} of {attempts} failed.")
                    continue
                self.moveit2.execute(trajectory)
                if self.moveit2.wait_until_executed():
                    return True
                self.get_logger().warn(f"Execution attempt {attempt} of {attempts} failed.")
        finally:
            self.moveit2.max_velocity = 0.0
            self.moveit2.max_acceleration = 0.0
        self.get_logger().error("Could not plan or execute this joint-space motion.")
        return False


def run(node: ArmNode, task: Callable[[], object], setup: Callable[[], object]) -> None:
    """Spin the node's callbacks in a background thread, wait for MoveIt, run
    setup, then run task on this thread."""
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        if node.wait_until_ready():
            setup()
            task()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def init_ros() -> None:
    """Start ROS with a Ctrl+C handler that exits at once.

    rclpy's own handler tears the context down under a motion that is still
    running, which leaves the node waiting for a result that can never arrive.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def stop(_signum: int, _frame: object) -> None:
        print("Interrupted. Stopping; the arm holds its position.", flush=True)
        os._exit(130)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
