"""The guard robot's brain: patrol, spot a person, lunge, insult, return.

The behavior is one loop:

    sweep joint_1 back and forth over 180 degrees, one step at a time
    before each step, check the detector; if a person is present:
        lunge toward where the camera was pointing when they were seen
        insult them, holding still, until they have been gone LOST_TIMEOUT
        pull back to the patrol pose and carry on sweeping

The detector (Wynton) publishes a Bool on PRESENT_TOPIC at a steady rate:
True while a person is within range, False otherwise. The face node (Curran)
listens on INSULT_CMD_TOPIC and reports on INSULT_STATUS_TOPIC.

Run it with Gazebo and MoveIt already running:

    ros2 run guard_robot guard_brain

With no detector running, the robot simply patrols. Fake a person from
another terminal (Ctrl+C, or publishing false, makes them leave):

    ros2 topic pub -r 5 /guard/person_present std_msgs/msg/Bool "{data: true}"
"""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from guard_robot.scripts.arm import RETRACT, WORK, ArmNode, init_ros, run

# ------------------------------------------------------------------- topics
# Agreed with Wynton and Curran. Change here if the agreement changes.
PRESENT_TOPIC = "/guard/person_present"       # Bool, steady 5-10 Hz (from Wynton)
INSULT_CMD_TOPIC = "/guard/insult_cmd"        # Bool, latched: True = start, False = stop (to Curran)
INSULT_STATUS_TOPIC = "/guard/insult_status"  # Bool, True while speaking (from Curran)

# Latched: the latest command is kept, so a face node that starts late still
# receives it. Curran's subscriber must use the same profile.
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# -------------------------------------------------------------------- timing
PRESENT_HOLD = 0.9   # robot seconds True must last before the robot reacts (filters noise)
LOST_TIMEOUT = 2.5   # robot seconds of False or silence before the person counts as gone
WAIT_PERIOD = 0.1    # wall seconds between checks while insulting

# -------------------------------------------------------------- joint layout
PAN_JOINT = 0        # index into ARM_JOINTS: joint_1 turns the whole arm

# -------------------------------------------------------------------- poses
# Radians, joint_1 first. The joint_1 value in both poses is replaced by the
# pan of the moment, so only the other five joints matter.
# TODO: replace with the upright, forward-looking pose measured in RViz
# (joint_4 near 0, end effector pointing outward above the table).
PATROL_POSE = list(WORK)
# TODO: replace with the extended pose measured in RViz. Until then it equals
# PATROL_POSE, so the "lunge" is a safe no-op.
LUNGE_POSE = list(PATROL_POSE)

# -------------------------------------------------------------- patrol range
PATROL_CENTER = PATROL_POSE[PAN_JOINT]    # "forward" in PATROL_POSE
PATROL_MIN = PATROL_CENTER - math.pi / 2  # 90 degrees to the right
PATROL_MAX = PATROL_CENTER + math.pi / 2  # 90 degrees to the left
# Both must stay inside joint_1's URDF limits (about +/-2.69 rad on the Gen3 Lite).

# ------------------------------------------------------------ motion tuning
PATROL_STEP = 0.2        # radians of joint_1 per patrol step (about 11 degrees)
PATROL_SPEED = 0.3       # speed factors, 0.01 to 1.0
LUNGE_SPEED = 0.8
RETURN_SPEED = 0.5
MAX_MOTION_FAILURES = 3  # consecutive failed motions before the brain gives up


# ------------------------------------------------------- plain math functions
# No ROS in here, so these can be tested with pytest on their own.


def clamp(value: float, low: float, high: float) -> float:
    """value limited to the range [low, high]."""
    return max(low, min(value, high))


def patrol_angles() -> list[float]:
    """joint_1 angles for one full sweep: center -> left limit -> right limit
    -> back toward center, evenly spaced no more than PATROL_STEP apart.

    Looping over this list forever gives a smooth back-and-forth sweep that
    starts from the center, where start() leaves the arm.
    """
    steps = math.ceil((PATROL_MAX - PATROL_MIN) / PATROL_STEP)
    spacing = (PATROL_MAX - PATROL_MIN) / steps
    # Right limit to left limit, then back without repeating either end.
    there = [PATROL_MIN + i * spacing for i in range(steps + 1)]
    sweep = there + there[-2:0:-1]
    # Rotate the list so the sweep begins at the angle nearest the center.
    first = min(range(len(sweep)), key=lambda i: abs(sweep[i] - PATROL_CENTER))
    return sweep[first:] + sweep[:first]


# ----------------------------------------------------------- presence monitor


class PresenceMonitor:
    """Tracks the detector's True/False signal and how long it has held."""

    def __init__(self, node: ArmNode) -> None:
        self._node = node
        self._present = False
        self._last_msg_at: float | None = None  # robot time of the latest message
        self._true_since: float | None = None   # robot time the signal turned True
        self._false_since: float | None = None  # robot time the signal turned False
        self._pan_when_seen: float | None = None
        node.create_subscription(Bool, PRESENT_TOPIC, self._on_present, 10)

    def _on_present(self, msg: Bool) -> None:
        """Store the signal, when it arrived, and when it last changed."""
        now = self._node.robot_time()
        self._last_msg_at = now
        # False -> True: a person just appeared. Remember where the arm pointed,
        # since the camera was looking at them from there.
        if msg.data and not self._present:
            self._true_since = now
            joints = self._node.current_joint_positions()
            self._pan_when_seen = joints[PAN_JOINT] if joints is not None else None
        # True -> False: the person just disappeared.
        elif not msg.data and self._present:
            self._false_since = now
        self._present = msg.data

    def _age(self, stamp: float | None) -> float:
        """Robot seconds since stamp; inf if never, or if the sim clock was reset."""
        if stamp is None:
            return math.inf
        elapsed = self._node.robot_time() - stamp
        # A negative age means the simulation restarted: treat the stamp as stale.
        return elapsed if elapsed >= 0 else math.inf

    def is_present(self) -> bool:
        """True if the detector has reported a person for at least PRESENT_HOLD."""
        # No person reported, or the detector has gone quiet.
        if not self._present or self._age(self._last_msg_at) >= LOST_TIMEOUT:
            return False
        return self._age(self._true_since) >= PRESENT_HOLD

    def absence_reason(self) -> str | None:
        """Why the person counts as gone, or None while they are still here."""
        silent = self._age(self._last_msg_at)
        # The detector stopped publishing (crashed, frozen, or never started).
        if silent >= LOST_TIMEOUT:
            return f"no detector message for {silent:.1f} s"
        absent = self._age(self._false_since)
        # The detector reports nobody, and has for long enough.
        if not self._present and absent >= LOST_TIMEOUT:
            return f"absent for {absent:.1f} s"
        return None

    def pan_when_seen(self) -> float | None:
        """joint_1 angle when the person was first reported, or None if unknown."""
        return self._pan_when_seen


# ------------------------------------------------------------- face interface


class FaceInterface:
    """Talks to Curran's face node: start/stop insults, and whether it speaks."""

    def __init__(self, node: ArmNode) -> None:
        self._node = node
        self._speaking = False
        self._cmd_pub = node.create_publisher(Bool, INSULT_CMD_TOPIC, LATCHED)
        node.create_subscription(Bool, INSULT_STATUS_TOPIC, self._on_status, 10)

    def _on_status(self, msg: Bool) -> None:
        """Remember whether the face is currently speaking."""
        self._speaking = msg.data

    def start_insults(self) -> None:
        """Tell the face node to start insulting."""
        self._cmd_pub.publish(Bool(data=True))
        self._node.get_logger().info("Face: start insults.")

    def stop_insults(self) -> None:
        """Tell the face node to stop insulting."""
        self._cmd_pub.publish(Bool(data=False))
        self._node.get_logger().info("Face: stop insults.")

    def is_speaking(self) -> bool:
        """True while the face node reports it is speaking."""
        return self._speaking


# ---------------------------------------------------------------- the brain


class GuardBrain(ArmNode):
    """Patrols, and lunges at and insults anyone the detector reports."""

    def __init__(self) -> None:
        super().__init__("guard_brain")
        self.presence = PresenceMonitor(self)
        self.face = FaceInterface(self)
        self.motion_failures = 0  # consecutive failed motions
        self.get_logger().info("Guard brain started.")

    def start(self) -> bool:
        """Clear any leftover insults and move to PATROL_POSE.

        Tries the patrol pose directly first; if that fails (for example from
        the folded RETRACT pose), goes RETRACT -> WORK -> PATROL_POSE as Lab 6
        did. Returns True if the arm reached the patrol pose.
        """
        # A previous run stopped with Ctrl+C never sent "stop", so send it now.
        self.face.stop_insults()
        # Direct route first; fall back to the known-safe route.
        if self.move_to_joints(list(PATROL_POSE), speed=PATROL_SPEED):
            return True
        self.get_logger().warn("Direct move to the patrol pose failed; trying RETRACT -> WORK first.")
        return (self.move_to_joints(RETRACT)
                and self.move_to_joints(WORK)
                and self.move_to_joints(list(PATROL_POSE), speed=PATROL_SPEED))

    def run_forever(self) -> None:
        """Patrol forever; whenever a person appears, lunge, insult, and return.

        Stops if ROS shuts down or MAX_MOTION_FAILURES motions fail in a row.
        """
        if not self.start():
            self.get_logger().error("Could not reach the patrol pose. Is MoveIt running? Stopping.")
            return
        sweep = patrol_angles()
        pan = PATROL_CENTER  # the last patrol angle the arm was sent to
        # One full back-and-forth sweep per pass, for as long as ROS is up.
        while rclpy.ok():
            for next_pan in sweep:
                # Someone is here: deal with them before the next patrol step.
                if self.presence.is_present():
                    self.lunge_and_insult(pan)
                # Move only if that worked; either way, check whether to give up.
                if self.move_to(PATROL_POSE, next_pan, PATROL_SPEED, "Patrol step"):
                    pan = next_pan
                if self.motion_failures >= MAX_MOTION_FAILURES:
                    self.give_up()
                    return

    def lunge_and_insult(self, patrol_pan: float) -> None:
        """Lunge where the person was seen, insult until they leave, pull back.

        patrol_pan is used if the detector's message arrived before any joint
        positions, so the pan at which the person was seen is unknown.
        """
        seen = self.presence.pan_when_seen()
        pan = seen if seen is not None else patrol_pan
        self.get_logger().info(f"Person present: lunging at pan {pan:.2f}.")
        # A failed lunge is logged by move_to; insult from where the arm is anyway.
        self.move_to(LUNGE_POSE, pan, LUNGE_SPEED, "Lunge")
        self.face.start_insults()
        # Hold still and insult until the person has been gone long enough.
        while rclpy.ok() and (reason := self.presence.absence_reason()) is None:
            time.sleep(WAIT_PERIOD)
        self.face.stop_insults()
        self.get_logger().info(f"Person gone ({reason}); returning to patrol.")
        # If this fails, the next patrol step moves back to PATROL_POSE anyway.
        self.move_to(PATROL_POSE, pan, RETURN_SPEED, "Return")

    def move_to(self, pose: list[float], pan: float, speed: float, what: str) -> bool:
        """Move to pose with joint_1 set to pan (kept inside the patrol range).

        Counts consecutive failures in self.motion_failures. True on success.
        """
        target = list(pose)
        target[PAN_JOINT] = clamp(pan, PATROL_MIN, PATROL_MAX)
        # Success resets the failure count.
        if self.move_to_joints(target, speed=speed):
            self.motion_failures = 0
            return True
        self.motion_failures += 1
        self.get_logger().error(f"{what} failed ({self.motion_failures} in a row).")
        return False

    def give_up(self) -> None:
        """Stop insulting and explain why the brain is stopping."""
        self.face.stop_insults()
        self.get_logger().error(
            f"{self.motion_failures} motions failed in a row. Check the MoveIt "
            "terminal for the reason. Stopping."
        )


def main() -> None:
    init_ros()
    node = GuardBrain()

    def setup() -> None:
        """Add the Lab 6 table to MoveIt's planning scene, if table.py was copied."""
        # Without this, MoveIt does not know the table exists and may plan through it.
        try:
            from guard_robot.scripts.table import add_table
        except ImportError:
            node.get_logger().warn("table.py not found: MoveIt will not avoid the table.")
            return
        add_table(node, node.moveit2)

    run(node, node.run_forever, setup)


if __name__ == "__main__":
    main()
