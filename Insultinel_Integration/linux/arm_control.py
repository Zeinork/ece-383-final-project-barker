"""Joint motion adapters. ROS imports are only needed for RosArm.

Motion planning runs in one worker. A cancellation event also guards the gap
between planning and execution, preventing a late plan from executing after
the controller has withdrawn it. The gripper is deliberately never commanded.
"""

import math
import threading
import time


def checked_pose(pose):
    if len(pose) != 6 or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                 and math.isfinite(v) for v in pose):
        raise ValueError("joint pose must contain six finite degree values")
    return list(pose)


class DryArm:
    """Timed motion simulator for behavior and network tests; no ROS or GPIO."""

    def __init__(self, settings, duration=.2, clock=time.monotonic):
        self.settings, self.duration, self.clock = settings, duration, clock
        self._position = [0.0] * 6
        self._target = list(self._position)
        self._until, self._status, self.error = None, "idle", ""

    @property
    def ready(self):
        return True

    def _update(self):
        if self._until is not None and self.clock() >= self._until:
            self._position, self._until = list(self._target), None
            self._status = "succeeded"

    @property
    def busy(self):
        self._update()
        return self._until is not None

    @property
    def status(self):
        self._update()
        return self._status

    @property
    def joint1_deg(self):
        self._update()
        return self._position[0]

    def move(self, pose):
        if self.busy:
            raise RuntimeError("previous motion still active")
        self._target = checked_pose(pose)
        self._until, self._status = self.clock() + self.duration, "running"

    def cancel(self):
        self._update()
        if self._until is not None:
            self._until, self._status = None, "cancelled"

    def close(self):
        self.cancel()


class MotionWorker:
    """Execute one MoveIt plan at a time, with measured cancellation settling.

    joint_snapshot returns (positions_in_radians, receipt_monotonic_time).
    Public pymoveit2 APIs used match the supplied arm helper, plus
    cancel_execution(). Missing cancellation support is rejected at startup.
    """

    def __init__(self, moveit, joint_snapshot, settings):
        if not callable(getattr(moveit, "cancel_execution", None)):
            raise RuntimeError("installed pymoveit2 lacks cancel_execution(); use the course-supported version")
        self.moveit, self.joint_snapshot, self.settings = moveit, joint_snapshot, settings
        self._thread, self._cancel_thread = None, None
        self._cancel = threading.Event()
        self._execution_finished = threading.Event()
        self._cancel_done = threading.Event()
        self._cancel_normal_calls, self._cancel_errors = 0, []
        self._submission_lock = threading.Lock()
        self._status, self.error = "idle", ""

    @property
    def ready(self):
        positions, stamp = self.joint_snapshot()
        return (positions is not None and time.monotonic() - stamp
                <= self.settings["joint_state_timeout_s"])

    @property
    def busy(self):
        return ((self._thread is not None and self._thread.is_alive())
                or (self._cancel_thread is not None and self._cancel_thread.is_alive()))

    @property
    def status(self):
        return self._status

    @property
    def joint1_deg(self):
        position, _ = self.joint_snapshot()
        if not self.ready:
            raise RuntimeError("joint states are not fresh")
        return math.degrees(position[0])

    def move(self, pose):
        if self.busy:
            raise RuntimeError("previous motion or cancellation still active")
        if not self.ready:
            raise RuntimeError("joint states are not fresh")
        target = [math.radians(v) for v in checked_pose(pose)]
        self._cancel = threading.Event()
        self._execution_finished = threading.Event()
        self._cancel_done = threading.Event()
        self._cancel_normal_calls, self._cancel_errors = 0, []
        self._status, self.error = "running", ""
        self._thread = threading.Thread(target=self._run, args=(target, self._cancel), daemon=True)
        self._thread.start()

    def _settled(self):
        """Require advancing fresh joint samples and .25 s without movement."""
        deadline = time.monotonic() + self.settings["motion_timeout_s"]
        previous, still_since, first_stamp = None, None, None
        while time.monotonic() < deadline:
            position, stamp = self.joint_snapshot()
            now = time.monotonic()
            if position is None or now - stamp > self.settings["joint_state_timeout_s"]:
                previous, still_since, first_stamp = None, None, None
            elif previous is None or max(abs(a-b) for a, b in zip(previous, position)) > math.radians(.2):
                previous, still_since, first_stamp = tuple(position), now, stamp
            elif now - still_since >= .25 and stamp > first_stamp:
                return True
            time.sleep(.02)
        return False

    def _run(self, target, cancelled):
        try:
            trajectory = self.moveit.plan(joint_positions=target)
            if cancelled.is_set():
                self._status = "cancelled"  # no execution was submitted
                return
            if trajectory is None:
                raise RuntimeError("MoveIt could not plan the requested pose")
            with self._submission_lock:
                if cancelled.is_set():
                    self._status = "cancelled"
                    return
                self.moveit.execute(trajectory)
            succeeded = self.moveit.wait_until_executed()
            self._execution_finished.set()
            if cancelled.is_set():
                # Classify the cancellation only after its final API call has
                # returned. An action finishing naturally must not conceal a
                # consistently broken cancellation interface.
                if not self._cancel_done.wait(self.settings["motion_timeout_s"]):
                    raise RuntimeError("cancellation request did not return")
                if self._cancel_errors and not self._cancel_normal_calls:
                    raise RuntimeError(f"persistent cancellation error: {self._cancel_errors[-1]}")
                if not self._settled():
                    raise RuntimeError("cancellation ended without fresh settled joint samples")
                self.error, self._status = "", "cancelled"
            elif not succeeded:
                raise RuntimeError("MoveIt execution failed or was rejected")
            else:
                self._status = "succeeded"
        except Exception as error:
            self.error, self._status = str(error), "failed"
        finally:
            self._execution_finished.set()

    def cancel(self):
        if self.busy and not self._cancel.is_set():
            self._cancel.set()

            def request():
                # If execute() is in progress, cancel only after its submission.
                # During planning this may find no action; the event above still
                # prevents that plan from executing later.
                try:
                    while (not self._execution_finished.is_set()
                           and self._thread is not None and self._thread.is_alive()):
                        try:
                            with self._submission_lock:
                                self.moveit.cancel_execution()
                            self._cancel_normal_calls += 1
                        except Exception as error:
                            self._cancel_errors.append(str(error))
                            self._cancel_errors[:] = self._cancel_errors[-10:]
                            self.error = f"cancel request: {error}"
                        # A goal handle can arrive after execute() returns.
                        # False is allowed here: the handle may still be pending.
                        self._execution_finished.wait(.1)
                finally:
                    self._cancel_done.set()

            self._cancel_thread = threading.Thread(target=request, daemon=True)
            self._cancel_thread.start()

    def close(self):
        self.cancel()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


class RosArm(MotionWorker):
    def __init__(self, settings):
        if settings.get("poses_verified") is not True:
            raise ValueError("set arm.poses_verified=true only after verifying configured poses and joint conventions")
        import rclpy
        from pymoveit2 import MoveIt2
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import JointState
        from moveit_msgs.srv import GetPositionFK

        self.rclpy = rclpy
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("insultinel_controller", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, settings.get("use_sim_time", False))])
        self._joint_lock = threading.Lock()
        self._positions, self._received = None, 0.0
        names = settings["joint_names"]

        def joints(message):
            lookup = dict(zip(message.name, message.position))
            if all(name in lookup and math.isfinite(lookup[name]) for name in names):
                with self._joint_lock:
                    self._positions = tuple(lookup[name] for name in names)
                    # Receipt clock works with both Gazebo and hardware stamps.
                    self._received = time.monotonic()

        self.node.create_subscription(JointState, "/joint_states", joints, 10)
        self._fk_client = self.node.create_client(GetPositionFK, "compute_fk")
        moveit = MoveIt2(node=self.node, joint_names=names,
                         base_link_name=settings["base_link"],
                         end_effector_name=settings["end_effector_link"],
                         group_name=settings["group"])
        moveit.max_velocity = settings["velocity_scale"]
        moveit.max_acceleration = settings["acceleration_scale"]
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()
        super().__init__(moveit, self._snapshot, settings)

    def _snapshot(self):
        with self._joint_lock:
            return self._positions, self._received

    @property
    def ready(self):
        return super().ready and self._fk_client.service_is_ready()

    def close(self):
        super().close()
        self.executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        self.rclpy.try_shutdown()
        self._spin_thread.join(timeout=1.0)
