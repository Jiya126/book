#!/usr/bin/env python3
"""Chapter 4 — bring up the demo talker and listener together.

Starts the ROS 2 `demo_nodes_cpp` talker and listener with a single command so
the two-node system can be inspected as one running graph. Both nodes ship with
ROS 2 in the `demo_nodes_cpp` package, so no colcon build is required here.

Usage:
    ros2 launch talker_listener.launch.py
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description() -> LaunchDescription:
    talker = ExecuteProcess(
        cmd=["ros2", "run", "demo_nodes_cpp", "talker"],
        output="screen",
    )
    listener = ExecuteProcess(
        cmd=["ros2", "run", "demo_nodes_cpp", "listener"],
        output="screen",
    )
    return LaunchDescription([talker, listener])
