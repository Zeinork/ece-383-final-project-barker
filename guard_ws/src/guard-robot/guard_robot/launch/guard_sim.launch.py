"""Guard robot in simulation: brain + simulated detector + simulated face.

Start Lab 6's Gazebo + MoveIt launch in its own terminal first, then:

    ros2 launch guard_robot guard_sim.launch.py
    ros2 launch guard_robot guard_sim.launch.py scenario:=flicker
    ros2 launch guard_robot guard_sim.launch.py fake_person:=false   # real detector (fusion_receiver.py --ros)
    ros2 launch guard_robot guard_sim.launch.py fake_face:=false     # real face (face_bridge.py + Pi)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    scenario = LaunchConfiguration("scenario")
    distance = LaunchConfiguration("distance")
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="demo",
                              description="fake_person scenario: demo, flicker, duke, always, never"),
        DeclareLaunchArgument("distance", default_value="1.8",
                              description="simulated visitor's distance from the sensor, 0.5-4.0 m"),
        DeclareLaunchArgument("fake_person", default_value="true",
                              description="false = use the real detector (fusion_receiver.py --ros)"),
        DeclareLaunchArgument("fake_face", default_value="true",
                              description="false = use the real face (face_bridge.py + Pi)"),
        Node(package="guard_robot", executable="guard_brain", name="guard_brain", output="screen"),
        Node(package="guard_robot", executable="fake_person", name="fake_person", output="screen",
             parameters=[{"scenario": scenario, "distance": distance}],
             condition=IfCondition(LaunchConfiguration("fake_person"))),
        Node(package="guard_robot", executable="fake_face", name="fake_face", output="screen",
             condition=IfCondition(LaunchConfiguration("fake_face"))),
    ])
