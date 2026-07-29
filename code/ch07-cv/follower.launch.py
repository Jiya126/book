#!/usr/bin/env python3
"""Chapter 7 — launch the two-node color/line follower pipeline.

Starts perception_node.py and behavior_node.py together as one running graph.
The nodes are standalone scripts launched via ExecuteProcess, so no colcon build
is required. For a line follower, pass a crop_fraction below 1.0 to the
perception node (see the README).

Usage:
    ros2 launch follower.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description() -> LaunchDescription:
    perception = ExecuteProcess(
        cmd=["python3", os.path.join(HERE, "perception_node.py")],
        output="screen",
    )
    behavior = ExecuteProcess(
        cmd=["python3", os.path.join(HERE, "behavior_node.py")],
        output="screen",
    )
    return LaunchDescription([perception, behavior])
