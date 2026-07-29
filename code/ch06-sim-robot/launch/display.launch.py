#!/usr/bin/env python3
"""Chapter 6 - visualize the robot description in RViz.

Processes diffbot.urdf.xacro into a robot_description, publishes it with
robot_state_publisher, and opens joint_state_publisher_gui so the wheel joints
can be moved by hand while RViz renders the robot and its transform tree. This
is the "describe -> visualize" path with no simulator running.

Usage:
    ros2 launch display.launch.py
"""

from pathlib import Path

from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = Path(__file__).resolve().parent.parent
XACRO = PKG / "urdf" / "diffbot.urdf.xacro"


def generate_launch_description() -> LaunchDescription:
    # Run xacro at launch time to expand the description to plain URDF XML.
    robot_description = ParameterValue(
        Command(["xacro ", str(XACRO)]), value_type=str
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    # GUI sliders stand in for a real joint-state source when no simulator runs.
    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
    )

    return LaunchDescription(
        [robot_state_publisher, joint_state_publisher_gui, rviz]
    )
