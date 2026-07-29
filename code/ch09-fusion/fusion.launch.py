#!/usr/bin/env python3
"""Chapter 9 — launch the robot_localization EKF with ekf.yaml.

Starts robot_localization's ekf_node loaded with the configuration in ekf.yaml.
The EKF ships with ROS 2 as an installed package, so no colcon build is required.

Usage:
    ros2 launch fusion.launch.py
"""

import os

from launch import LaunchDescription
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
EKF_CONFIG = os.path.join(HERE, "ekf.yaml")


def generate_launch_description() -> LaunchDescription:
    # A launch_ros Node action is the robust choice here: it resolves the
    # installed ekf_node executable and loads the YAML as node parameters. The
    # node name must match the top-level key in ekf.yaml (ekf_filter_node).
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[EKF_CONFIG],
    )
    return LaunchDescription([ekf])
