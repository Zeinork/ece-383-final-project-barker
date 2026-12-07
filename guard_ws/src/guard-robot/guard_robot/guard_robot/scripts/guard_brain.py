"""The guard robot's brain: patrol, spot a non-Duke fan, lunge, insult, return.

The behavior is one loop:

    sweep joint_1 back and forth over 180 degrees, one step at a time
    after each step, hold still PATROL_DWELL so the arm camera gets steady
    frames; if a non-Duke fan is confirmed meanwhile:
        lunge toward where the arm camera was pointing when they were seen
        insult them, holding still, until they have been gone LOST_TIMEOUT
        (counted from REACQUIRE_GRACE after the lunge, because the camera
        moved with the lunge and the detector must find them again)
        pull back to the patrol pose and carry on sweeping

The camera (OV5647) and the HC-SR04 ride on the end effector, aimed the same
way, so the green zone moves with the arm.

INPUT (Wynton): fusion_receiver.py --ros publishes sensor_msgs/Range on
PRESENT_TOPIC about 10 times a second. msg.range is the HC-SR04's measured
distance FROM THE SENSOR in meters while exactly one person with no Duke merch
is in the green zone (0.5-4.0 m, nominally +/-7.5 degrees), and NaN otherwise.
It is not a distance from the robot base and is never used as a position.

Valid/invalid target state (decided in PresenceMonitor):
  valid    a finite range inside [ZONE_MIN_M, ZONE_MAX_M] whose sensor
           timestamp is at most STAMP_MAX_AGE old, received within STALE_AFTER
  invalid  everything else: NaN (Duke cue, uncertain label, several people,
           obstacle, no echo, stale data upstream), +/-Inf, out-of-zone
           values, old timestamps, or no message for STALE_AFTER (receiver
           dead, tunnel down). Invalid never means "clear space".

Behavior on each case:
  new valid target     react after PRESENT_HOLD of continuous validity, checked
                       during each patrol dwell
  label flicker        insults continue unless invalid for LOST_TIMEOUT
  Duke cue / uncertain becomes invalid -> insults stop after LOST_TIMEOUT
  person leaves        same: stop after LOST_TIMEOUT, then return to patrol
  lunge moves camera   target may drop out while the detector re-finds the
                       person; they have REACQUIRE_GRACE + LOST_TIMEOUT
                       after the lunge to be seen again
  receiver dies        no messages -> invalid after STALE_AFTER, stop after LOST_TIMEOUT
  track/person change  ignored for behavior (any eligible person keeps the
                       encounter going); logged from TARGET_TOPIC
  receiver restarts    simply resumes; nothing is held from before

OUTPUT (Curran): latched Bool on INSULT_CMD_TOPIC; status on INSULT_STATUS_TOPIC
(through face_bridge.py to the face Pi).

Run it with Gazebo and MoveIt already running:

    ros2 run guard_robot guard_brain

Fake a non-Duke fan 1.5 m from the sensor (Ctrl+C makes them leave). The fake
has a zero timestamp, so allow that with FAKE_OK=1 for testing only:

    ros2 topic pub -r 10 /guard/non_duke_distance sensor_msgs/msg/Range "{range: 1.5}"
"""

from __future__ import annotations

import json
import math
import os
import time
from collections.abc import Callable

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String

from guard_robot.scripts.arm import RETRACT, WORK, ArmNode, init_ros, run

# ------------------------------------------------------------------- topics
# Agreed with Wynton and Curran. Change here if the agreement changes.
PRESENT_TOPIC = "/guard/non_duke_distance"    # Range, ~10 Hz, NaN when nobody eligible (from Wynton)
TARGET_TOPIC = "/guard/non_duke_target"       # String JSON (from Wynton); used only for logging
INSULT_CMD_TOPIC = "/guard/insult_cmd"        # Bool, latched: True = start, False = stop (to Curran)
INSULT_STATUS_TOPIC = "/guard/insult_status"  # Bool, True while speaking (from Curran)

# Latched: the latest command is kept, so a face node that starts late still
# receives it. Curran's subscriber must use the same profile.
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# ------------------------------------------------------------- target rules
# The green zone is decided by Wynton's receiver; these only re-check it.
# This replaces the old ENTER_RANGE 3.0 m / EXIT_RANGE 3.3 m distance
# hysteresis: the brain now uses the agreed 0.5-4.0 m zone and does its
# hysteresis in time (PRESENT_HOLD / LOST_TIMEOUT) instead of distance.
ZONE_MIN_M = 0.5
ZONE_MAX_M = 4.0
STAMP_MAX_AGE = 0.75  # s; sensor timestamp age allowed (receiver already enforces 0.5 s)
STAMP_MAX_AHEAD = 0.05  # s; clock skew tolerated for a timestamp "in the future"
# Testing only: accept the zero timestamp that `ros2 topic pub` sends.
ALLOW_UNSTAMPED = os.environ.get("FAKE_OK") == "1"

# -------------------------------------------------------------------- timing
# Wall-clock seconds (time.monotonic): the detector runs in real time even
# when the arm is simulated in Gazebo, so the robot's sim clock is not used.
STALE_AFTER = 0.5    # no message for this long -> target invalid (receiver/tunnel down)
PRESENT_HOLD = 0.9   # continuous validity needed before the robot reacts (filters noise)
LOST_TIMEOUT = 2.5   # continuous invalidity before the person counts as gone
WAIT_PERIOD = 0.1    # seconds between checks while watching or insulting
PATROL_DWELL = 2.5   # hold still this long after each patrol step so the arm camera
                     # sees steady frames (detector needs ~1 s of a person, then PRESENT_HOLD)
REACQUIRE_GRACE = 1.5  # extra seconds after the lunge before absence starts counting

# -------------------------------------------------------------- joint layout
PAN_JOINT = 0        # index into ARM_JOINTS: joint_1 turns the whole arm

# -------------------------------------------------------------------- poses
# Radians, joint_1 first. The joint_1 value in both poses is replaced by the
# pan of the moment, so only the other five joints matter.
# TODO: replace with the upright, forward-looking pose measured in RViz
# (joint_4 near 0, end effector and its camera pointing outward and level,
# high enough to see a standing person's shirt).
PATROL_POSE = [math.radians(a) for a in (0, 0, 0, -90, -90, -90)]
# TODO: replace with the extended pose measured in RViz. Until then it equals
# PATROL_POSE, so the "lunge" is a safe no-op. Because the camera and sensor
# ride on the end effector, the lunge pose must keep them level and pointing
# the same way as in PATROL_POSE (so the person stays in view), and must leave
# the sensor more than 0.5 m (better 1 m) from where people stand, or the
# detector loses them and the insults stop.
LUNGE_POSE = [math.radians(a) for a in (0, -35, 55, -90, 0, -90)]

# -------------------------------------------------------------- patrol range
PATROL_CENTER = PATROL_POSE[PAN_JOINT]    # "forward" in PATROL_POSE
PATROL_MIN = PATROL_CENTER - math.radians(70)  # 90 degrees to the right
PATROL_MAX = PATROL_CENTER + math.radians(70)  # 90 degrees to the left
# Both must stay inside joint_1's URDF limits (about +/-2.69 rad on the Gen3 Lite).

# ----------------------------------------------------------------- aiming
# The arm camera and HC-SR04 are on the end effector, so a person in the
# (+/-7.5 degree) green zone is straight ahead of the arm at the joint_1 angle
# it had when they were seen; the lunge goes there. Set CAMERA_ON_ARM = False
# only if the camera and sensor are moved off the arm to a fixed mount; then
# the lunge goes to SENSOR_PAN, the joint_1 angle facing that fixed zone.
CAMERA_ON_ARM = True
SENSOR_PAN = PATROL_CENTER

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


def range_problem(distance: float, stamp: float, now_wall: float,
                  allow_unstamped: bool = False) -> str | None:
    """Why a Range reading is not a valid target, or None if it is valid.

    distance is msg.range (meters from the sensor); stamp is the message's
    header stamp in seconds of system time (0.0 if unstamped); now_wall is
    time.time() on this machine.
    """
    if not math.isfinite(distance):
        return "no eligible target"  # NaN: the receiver's "inactive"
    if not ZONE_MIN_M <= distance <= ZONE_MAX_M:
        return f"range {distance:.2f} m outside the {ZONE_MIN_M}-{ZONE_MAX_M} m zone"
    if stamp == 0.0 and allow_unstamped:
        return None
    age = now_wall - stamp
    if age > STAMP_MAX_AGE:
        return f"sensor timestamp {age:.2f} s old (stale data or clocks out of sync)"
    if age < -STAMP_MAX_AHEAD:
        return f"sensor timestamp {-age:.2f} s in the future (clocks out of sync)"
    return None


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
    """Turns Wynton's Range messages into a valid/invalid target state and
    tracks how long that state has held."""

    def __init__(self, node: ArmNode,
                 clock: Callable[[], float] = time.monotonic,
                 wall: Callable[[], float] = time.time) -> None:
        self._node = node
        self._clock, self._wall = clock, wall
        self._valid = False
        self._distance: float | None = None     # latest valid range, meters from the sensor
        self._problem = "no detector message yet"
        self._last_msg_at: float | None = None  # clock time of the latest message
        self._valid_since: float | None = None  # clock time the state turned valid
        self._invalid_since: float | None = None  # clock time it turned invalid
        self._pan_when_seen: float | None = None
        node.create_subscription(Range, PRESENT_TOPIC, self.on_range, 10)

    def on_range(self, msg: Range) -> None:
        """Classify one message and record when the state changed."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        problem = range_problem(msg.range, stamp, self._wall(), ALLOW_UNSTAMPED)
        valid = problem is None
        now = self._clock()
        # A message after a silence: the target was already invalid meanwhile.
        if self._valid and self._age(self._last_msg_at) >= STALE_AFTER:
            self._valid, self._invalid_since = False, self._last_msg_at
        self._last_msg_at = now
        if valid and not self._valid:
            self._valid_since = now
            joints = self._node.current_joint_positions()
            self._pan_when_seen = joints[PAN_JOINT] if joints is not None else None
        elif not valid and self._valid:
            self._invalid_since = now
        if problem != self._problem and problem is not None and self._valid:
            self._node.get_logger().info(f"Target invalid: {problem}.")
        self._valid, self._problem = valid, problem or "valid"
        self._distance = msg.range if valid else None

    def _age(self, stamp: float | None) -> float:
        """Seconds since stamp on this monitor's clock; inf if never."""
        return math.inf if stamp is None else self._clock() - stamp

    def is_valid_now(self) -> bool:
        """A valid target, freshly received."""
        return self._valid and self._age(self._last_msg_at) < STALE_AFTER

    def is_present(self) -> bool:
        """True once the target has been continuously valid for PRESENT_HOLD."""
        return self.is_valid_now() and self._age(self._valid_since) >= PRESENT_HOLD

    def now(self) -> float:
        """The current time on this monitor's clock."""
        return self._clock()

    def absence_reason(self, counting_from: float | None = None) -> str | None:
        """Why the person counts as gone, or None while they are still here.

        Gone means continuously invalid for LOST_TIMEOUT. With counting_from
        (a time on this monitor's clock), invalidity before then is ignored,
        so the person gets LOST_TIMEOUT from that moment to reappear. Silence
        from the detector always counts: a dead receiver is never excused.
        """
        silent = self._age(self._last_msg_at)
        if silent >= LOST_TIMEOUT:
            return f"no detector message for {silent:.1f} s (receiver or tunnel down?)"
        if self._valid:
            return None  # still valid, or silent for less than LOST_TIMEOUT
        since = self._invalid_since
        if counting_from is not None and (since is None or since < counting_from):
            since = counting_from
        invalid = self._age(since)
        if invalid >= LOST_TIMEOUT:
            return f"{self._problem} for {invalid:.1f} s"
        return None

    def distance(self) -> float | None:
        """Latest valid measured range from the SENSOR in meters, or None."""
        return self._distance if self.is_valid_now() else None

    def pan_when_seen(self) -> float | None:
        """joint_1 angle when the target became valid, or None if unknown."""
        return self._pan_when_seen


class TargetLog:
    """Logs Wynton's reason codes and track changes. Never drives behavior."""

    def __init__(self, node: ArmNode) -> None:
        self._node = node
        self._reason: str | None = None
        self._person: int | None = None
        node.create_subscription(String, TARGET_TOPIC, self._on_target, 10)

    def _on_target(self, msg: String) -> None:
        try:
            target = json.loads(msg.data)
        except ValueError:
            self._node.get_logger().warn("Unreadable message on the target topic.")
            return
        reason, person = target.get("reason"), target.get("person_id")
        if reason != self._reason:
            self._node.get_logger().info(f"Detector: {reason}.")
            self._reason = reason
        if person is not None and self._person is not None and person != self._person:
            self._node.get_logger().info(
                f"Track changed from {self._person} to {person} (visual track, not identity).")
        if person is not None:
            self._person = person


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
    """Patrols, and lunges at and insults any non-Duke fan the detector reports."""

    def __init__(self) -> None:
        super().__init__("guard_brain")
        self.presence = PresenceMonitor(self)
        self.target_log = TargetLog(self)
        self.face = FaceInterface(self)
        self.motion_failures = 0  # consecutive failed motions
        if ALLOW_UNSTAMPED:
            self.get_logger().warn("FAKE_OK=1: accepting unstamped ranges. Testing only.")
        self.get_logger().info(f"Guard brain started; listening on {PRESENT_TOPIC}.")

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
                # Hold still so the arm camera can look; deal with anyone found.
                if self.watch_for_person(PATROL_DWELL):
                    self.lunge_and_insult(pan)
                # Move only if that worked; either way, check whether to give up.
                if self.move_to(PATROL_POSE, next_pan, PATROL_SPEED, "Patrol step"):
                    pan = next_pan
                if self.motion_failures >= MAX_MOTION_FAILURES:
                    self.give_up()
                    return

    def watch_for_person(self, seconds: float) -> bool:
        """Hold still for up to seconds; True as soon as a target is confirmed."""
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if self.presence.is_present():
                return True
            time.sleep(WAIT_PERIOD)
        return self.presence.is_present()

    def lunge_pan(self, patrol_pan: float) -> float:
        """joint_1 angle to lunge at.

        With the camera on the end effector, the person was straight ahead
        of the arm at the joint_1 angle when they were first seen. A fixed
        camera means the fixed SENSOR_PAN instead.
        """
        if not CAMERA_ON_ARM:
            return SENSOR_PAN
        seen = self.presence.pan_when_seen()
        return seen if seen is not None else patrol_pan

    def lunge_and_insult(self, patrol_pan: float) -> None:
        """Lunge toward the person, insult until they leave, pull back."""
        pan = self.lunge_pan(patrol_pan)
        distance = self.presence.distance()
        where = f"{distance:.2f} m from the sensor" if distance is not None else "range unknown"
        self.get_logger().info(f"Non-Duke-cue target ({where}): lunging at pan {pan:.2f}.")
        # A failed lunge is logged by move_to; insult from where the arm is anyway.
        self.move_to(LUNGE_POSE, pan, LUNGE_SPEED, "Lunge")
        self.face.start_insults()
        # The camera moved with the lunge, so the detector has to find the
        # person again: absence only starts counting REACQUIRE_GRACE from now.
        counting_from = self.presence.now() + REACQUIRE_GRACE
        # Hold still and insult until the person has been gone long enough.
        while rclpy.ok() and (reason := self.presence.absence_reason(counting_from)) is None:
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
