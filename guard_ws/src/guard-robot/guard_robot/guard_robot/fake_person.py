"""Simulated detector: plays a scripted visitor for Gazebo runs and demo videos.

Publishes exactly what Wynton's fusion_receiver.py --ros publishes, about 10
times a second, so guard_brain cannot tell the difference:
    /guard/non_duke_distance  sensor_msgs/Range   range in meters, NaN = nobody
    /guard/non_duke_target    std_msgs/String     JSON with a reason (logging only)

    ros2 run guard_robot fake_person                              # "demo" scenario
    ros2 run guard_robot fake_person --ros-args -p scenario:=flicker
    ros2 run guard_robot fake_person --ros-args -p scenario:=always -p distance:=2.5

Scenarios (each loops forever):
    demo     nobody 10 s, visitor 15 s, nobody 15 s
    flicker  visitor 6 s, label drops out 1 s, visitor 6 s, nobody 12 s
             (insults must continue through the 1 s gap)
    duke     a Duke fan stands there: always NaN, the robot must ignore them
    always   visitor never leaves
    never    nobody ever comes
"""

from __future__ import annotations

import json
import math
import time

SCENARIOS: dict[str, list[tuple[float, str]]] = {
    "demo": [(10.0, "nobody"), (15.0, "visitor"), (15.0, "nobody")],
    "flicker": [(6.0, "visitor"), (1.0, "uncertain"), (6.0, "visitor"), (12.0, "nobody")],
    "duke": [(30.0, "duke_fan")],
    "always": [(30.0, "visitor")],
    "never": [(30.0, "nobody")],
}

# Wynton's reason codes for each state.
REASONS = {
    "visitor": "no_duke_cue_in_green_zone",
    "nobody": "no_unique_matched_person",
    "uncertain": "apparel_uncertain",
    "duke_fan": "duke_cue_detected",
}


def state_at(scenario: str, elapsed: float) -> str:
    """Which state a looping scenario is in, elapsed seconds after it started."""
    steps = SCENARIOS[scenario]
    cycle = sum(duration for duration, _ in steps)
    t = elapsed % cycle
    for duration, state in steps:
        if t < duration:
            return state
        t -= duration
    return steps[-1][1]


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Range
    from std_msgs.msg import String

    rclpy.init()
    node = Node("fake_person")
    scenario = node.declare_parameter("scenario", "demo").value
    distance = float(node.declare_parameter("distance", 1.8).value)
    if scenario not in SCENARIOS:
        raise SystemExit(f"Unknown scenario {scenario!r}; choose from {', '.join(SCENARIOS)}")
    if not 0.5 <= distance <= 4.0:
        raise SystemExit("distance must be inside the 0.5-4.0 m green zone")
    range_pub = node.create_publisher(Range, "/guard/non_duke_distance", 1)
    target_pub = node.create_publisher(String, "/guard/non_duke_target", 1)
    started = time.monotonic()
    last_state = [None]
    node.get_logger().warn(f"SIMULATED detector: scenario '{scenario}', visitor at {distance} m.")

    def publish() -> None:
        state = state_at(scenario, time.monotonic() - started)
        if state != last_state[0]:
            node.get_logger().info(f"Simulated scene: {state}")
            last_state[0] = state
        active = state == "visitor"
        now = time.time()  # system time, like the real receiver's stamps
        msg = Range()
        msg.header.stamp.sec = int(now)
        msg.header.stamp.nanosec = int((now - int(now)) * 1e9)
        msg.header.frame_id = "ultrasonic_link"
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(15)
        msg.min_range, msg.max_range = 0.02, 4.0
        msg.range = distance if active else float("nan")
        range_pub.publish(msg)
        target = {"v": 1, "type": "non_duke_zone_range", "active": active,
                  "distance_m": distance if active else None, "person_id": 1 if state != "nobody" else None,
                  "reason": REASONS[state], "simulated": True}
        target_pub.publish(String(data=json.dumps(target)))

    node.create_timer(0.1, publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
