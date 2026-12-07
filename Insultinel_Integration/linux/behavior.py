"""The robot's behavior, independent of ROS, sockets, and GPIO.

Input freshness uses the synchronized hardware wall clock. Durations in this
state machine use the caller's monotonic clock, so clock corrections cannot
shorten a confirmation or extend a release delay.
"""

from dataclasses import dataclass
import math


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class Observation:
    live: bool
    eligible: bool = False
    target_key: tuple | None = None
    frame_key: tuple | None = None
    reason: str = "no_target"


def observation_from_snapshot(packet, now, timeout=.5, insult_range=4.0):
    """Consume a FusionReader snapshot; never manufacture robot coordinates.

    FusionReader recomputes zone_target using the original zone_policy. Its
    invalid/stale camera snapshots have valid=False. Missing/stale sonar is a
    stream fault; a fresh no_echo sample is simply an ineligible observation.
    """
    stamp = packet.get("captured_at")
    if (packet.get("valid") is not True or not finite(stamp)
            or not -.05 <= now - stamp <= timeout):
        return Observation(False, reason=packet.get("status", "camera_not_fresh"))
    if packet.get("simulated") is not False or packet.get("camera_source", "live") != "live":
        return Observation(False, reason="non_live_camera")
    sonar = packet.get("ultrasonic", {})
    sonar_stamp = sonar.get("captured_at")
    if not finite(sonar_stamp) or not -.05 <= now - sonar_stamp <= timeout:
        return Observation(False, reason="ultrasonic_stream_not_fresh")
    target = packet.get("zone_target", {})
    distance = target.get("distance_m")
    eligible = (target.get("active") is True and finite(distance)
                and .5 <= distance <= insult_range
                and target.get("apparel") == "no_duke_cue"
                and isinstance(target.get("person_id"), int))
    session = packet.get("session")
    return Observation(True, eligible,
                       (session, target.get("person_id")) if eligible else None,
                       (session, packet.get("seq")), target.get("reason", "no_target"))


class Behavior:
    """A single-owner controller. tick() never waits for motion completion.

    Arm interface: ready, busy, status, error, joint1_deg; move(degrees),
    cancel(). Status is idle/running/succeeded/cancelled/failed. A cancelled
    hardware operation becomes idle only after measured joints settle.
    Face interface: set_active(bool). The caller supplies acknowledged readiness.
    Faults latch until the program is restarted.
    """

    def __init__(self, arm, face, config, log=print, now=0.0):
        self.arm, self.face, self.config, self.log = arm, face, config, log
        self.settings = config["controller"]
        self.arm_settings = config["arm"]
        self.state, self.reason = "startup", "waiting_for_components"
        self.started_at, self.motion_since = now, None
        self.initial_move = self.return_move = False
        self.confirm_since = self.loss_since = None
        self.target_key = self.confirm_frame = None
        self.confirm_frames = 0
        self.facing = 0.0
        self.scan_direction = 1
        self.face.set_active(False)

    def transition(self, state, reason):
        self.state, self.reason = state, reason
        self.log(f"STATE {state}: {reason}")

    def fault(self, reason):
        self.face.set_active(False)
        self.arm.cancel()
        if self.state != "fault":
            self.transition("fault", reason)

    def stop(self):
        self.face.set_active(False)
        self.arm.cancel()

    def move(self, pose, now):
        if self.arm.busy:
            self.fault("attempted_overlapping_motion")
            return False
        try:
            self.arm.move(pose)
        except (RuntimeError, ValueError) as error:
            self.fault(f"motion_submission: {error}")
            return False
        self.motion_since = now
        return True

    def pose_at(self, name, angle):
        pose = list(self.arm_settings[name])
        pose[0] = angle
        return pose

    def normal_loss(self, observation, now):
        if observation.eligible and observation.target_key == self.target_key:
            self.loss_since = None
            return False
        if self.loss_since is None:
            self.loss_since = now
        return now - self.loss_since >= self.settings["release_s"]

    def begin_return(self):
        self.face.set_active(False)
        self.arm.cancel()
        self.return_move = False
        self.confirm_since = self.loss_since = None
        self.transition("returning", "target_lost")

    def tick(self, observation, face_ready, now):
        if self.state == "fault":
            self.face.set_active(False)
            return self.state
        active = self.state != "startup" or self.initial_move
        if active:
            if not face_ready:
                self.fault("mouth_service_not_ready")
            elif not observation.live:
                self.fault(f"input_fault: {observation.reason}")
            elif not self.arm.ready:
                self.fault("joint_states_not_fresh")
            elif self.arm.status == "failed":
                self.fault(f"arm_failed: {self.arm.error}")
            elif (self.arm.busy and self.motion_since is not None
                  and now - self.motion_since > self.arm_settings["motion_timeout_s"]):
                self.fault("motion_or_cancellation_timeout")
            if self.state == "fault":
                return self.state

        if self.state == "startup":
            self.face.set_active(False)
            if not self.initial_move:
                if now - self.started_at > self.settings["startup_timeout_s"]:
                    self.fault("startup_timeout: check vision, sonar, mouth, and arm readiness")
                elif face_ready and observation.live and self.arm.ready:
                    if self.move(self.arm_settings["idle_deg"], now):
                        self.initial_move = True
                        self.log("STARTUP moving to configured initial pose")
            elif not self.arm.busy and self.arm.status == "succeeded":
                self.transition("scanning", "initial_pose_reached")

        elif self.state == "scanning":
            self.face.set_active(False)
            if observation.eligible:
                self.target_key = observation.target_key
                self.confirm_since, self.loss_since = None, None
                self.arm.cancel()
                self.transition("confirming", "eligible_target_pause_scan")
            elif not self.arm.busy:
                angle = self.arm.joint1_deg
                step = self.arm_settings["scan_step_deg"] * self.scan_direction
                low, high = self.arm_settings["scan_min_deg"], self.arm_settings["scan_max_deg"]
                if angle >= high - .1:
                    self.scan_direction, step = -1, -abs(step)
                elif angle <= low + .1:
                    self.scan_direction, step = 1, abs(step)
                angle = min(high, max(low, angle + step))
                self.move(self.pose_at("idle_deg", angle), now)

        elif self.state == "confirming":
            self.face.set_active(False)
            if not observation.eligible:
                self.confirm_since = None
                if self.loss_since is None:
                    self.loss_since = now
                if now - self.loss_since >= self.settings["release_s"] and not self.arm.busy:
                    self.transition("scanning", "confirmation_lost")
            else:
                self.loss_since = None
                if observation.target_key != self.target_key:
                    self.target_key, self.confirm_since = observation.target_key, None
                if not self.arm.busy:
                    if self.confirm_since is None:
                        self.confirm_since, self.confirm_frame = now, observation.frame_key
                        self.confirm_frames = 1
                    elif observation.frame_key != self.confirm_frame:
                        self.confirm_frame = observation.frame_key
                        self.confirm_frames += 1
                    if (now - self.confirm_since >= self.settings["confirm_s"]
                            and self.confirm_frames >= 2):
                        self.facing = self.arm.joint1_deg
                        if self.move(self.pose_at("lunge_deg", self.facing), now):
                            self.transition("lunging", "target_confirmed")

        elif self.state == "lunging":
            self.face.set_active(False)
            if self.normal_loss(observation, now):
                self.begin_return()
            elif (not self.arm.busy and self.arm.status == "succeeded"
                  and observation.eligible and observation.target_key == self.target_key):
                self.transition("insulting", "forward_pose_reached")
                self.face.set_active(True)

        elif self.state == "insulting":
            if self.normal_loss(observation, now):
                self.begin_return()
            else:
                self.face.set_active(True)

        elif self.state == "returning":
            self.face.set_active(False)
            if not self.arm.busy:
                if not self.return_move:
                    if self.move(self.pose_at("idle_deg", self.facing), now):
                        self.return_move = True
                elif self.arm.status == "succeeded":
                    self.target_key = None
                    self.transition("scanning", "idle_pose_reached")
        return self.state
