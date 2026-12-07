"""Simulated face: stands in for Curran's face (face_bridge.py + the Pi) in Gazebo runs.

Listens to guard_brain's latched /guard/insult_cmd and reports on
/guard/insult_status, exactly like face_bridge.py. Instead of a speaker and a
servo it prints Curran's insults to the terminal, one every LINE_SECONDS,
so they show up in a screen recording next to Gazebo.

    ros2 run guard_robot fake_face
"""

from __future__ import annotations

# Curran's insult text (audio_generation.py), in the order the face plays them.
TEAM = "UNC"
INSULTS = [
    "The only thing worse than your coding skills is your taste in sports teams.",
    "Either you don't understand basketball or you don't understand fashion, "
    "because you really should not wear that color.",
    "I would rather have only 3 degrees of freedom than cheer for your trash basketball team.",
]
FINAL_INSULT = "Ha. Ha. Ha. Now leave puny {team} fan."
FINAL_STATEMENT = "Oh. You are still here? I have run out of insults. Time to say them again."
LINE_SECONDS = 6.0  # roughly the length of each recorded insult, sped up for the video


def insult_lines(team: str = TEAM) -> list[str]:
    """The cycle the real face plays: each insult with its tag, then the final statement."""
    return [f"{text} {FINAL_INSULT.format(team=team)}" for text in INSULTS] + [FINAL_STATEMENT]


def main() -> None:
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init()
    node = Node("fake_face")
    status_pub = node.create_publisher(Bool, "/guard/insult_status", 10)
    lines = insult_lines()
    state = {"on": False, "index": 0, "next_at": 0.0}

    def on_command(msg: Bool) -> None:
        if msg.data and not state["on"]:
            node.get_logger().info("Face: insulting (simulated).")
            state.update(on=True, index=0, next_at=time.monotonic())
        elif not msg.data and state["on"]:
            node.get_logger().info("Face: quiet.")
            state["on"] = False

    def tick() -> None:
        if state["on"] and time.monotonic() >= state["next_at"]:
            print(f"\n  FACE SAYS: {lines[state['index'] % len(lines)]}\n", flush=True)
            state["index"] += 1
            state["next_at"] = time.monotonic() + LINE_SECONDS
        status_pub.publish(Bool(data=state["on"]))

    node.create_subscription(Bool, "/guard/insult_cmd", on_command, latched)
    node.create_timer(0.5, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
