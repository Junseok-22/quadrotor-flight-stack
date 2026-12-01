"""Ground station: the telemetry node, foxglove_bridge for Foxglove (ws://localhost:8765),
and optionally a recording.

  ros2 launch qr_ground ground_station.launch.py [udp_port:=14560] [record:=true] [bag:=qr_flight]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Recorded: everything but the paths, which are a live-view convenience (the poses are
# the same data, and a path re-sent at every update grows a bag quadratically).
TOPICS = [
    "/qr/estimate/odom", "/qr/estimate/pose", "/qr/setpoint", "/qr/sigma", "/qr/bias/gyro",
    "/qr/bias/accel", "/qr/motors", "/qr/truth/pose", "/qr/reference", "/qr/error", "/qr/markers",
    "/diagnostics", "/tf",
]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("udp_port", default_value="14560"),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("bag", default_value="qr_flight"),
        Node(package="qr_ground", executable="telemetry", name="qr_ground", output="screen",
             parameters=[{"udp_port": LaunchConfiguration("udp_port")}]),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
             parameters=[{"port": 8765}]),
        ExecuteProcess(cmd=["ros2", "bag", "record", "-s", "mcap", "-o", LaunchConfiguration("bag"), "--topics"] + TOPICS,
                       output="screen", condition=IfCondition(LaunchConfiguration("record"))),
    ])
