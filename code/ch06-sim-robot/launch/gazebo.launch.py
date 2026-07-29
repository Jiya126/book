#!/usr/bin/env python3
"""Chapter 6 - spawn the robot in Gazebo and start its controllers.

Publishes the robot_description (from diffbot.urdf.xacro), launches Gazebo with
an empty world, spawns the robot into it, and activates the
joint_state_broadcaster and diff_drive_controller so cmd_vel drives the wheels.
This is the "describe -> spawn -> drive" path; pair it with RViz (see
display.launch.py) for the "visualize" step.

IMPORTANT - version caveats:
Gazebo and its ROS integration are released on their own cadence, and the launch
entrypoints differ across versions. This file targets modern Gazebo (formerly
"Ignition") with `ros_gz_sim` and the `gz_ros2_control` plugin, matching a
current ROS 2 LTS. On older setups using classic Gazebo (`gazebo_ros`) the
simulator is launched with `gazebo.launch.py` from `gazebo_ros` and the robot is
spawned with `spawn_entity.py`, and the plugin in the xacro becomes
`gazebo_ros2_control`. Check your distro's docs (linked in the README) and
adjust the package/executable names below accordingly.

Usage:
    ros2 launch gazebo.launch.py
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PKG = Path(__file__).resolve().parent.parent
XACRO = PKG / "urdf" / "diffbot.urdf.xacro"
CONTROLLER_CONFIG = PKG / "config" / "diff_drive_controller.yaml"


def generate_launch_description() -> LaunchDescription:
    # Expand xacro, passing the absolute controller-config path through so the
    # gz_ros2_control plugin can find it without an installed package.
    robot_description = ParameterValue(
        Command(
            ["xacro ", str(XACRO), " controller_config:=", str(CONTROLLER_CONFIG)]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True}
        ],
    )

    # Launch modern Gazebo with an empty world. The `gz_args` here are
    # version-specific; see the README for the ROS 2 distro <-> Gazebo mapping.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    # Spawn the robot into Gazebo from the /robot_description topic.
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "diffbot", "-z", "0.1"],
    )

    # Controllers are started only after the robot has spawned (and with it the
    # gz_ros2_control-managed controller_manager). `ros2 control load_controller`
    # via the spawner is the standard, version-stable way to activate them.
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=[
            "ros2", "run", "controller_manager", "spawner",
            "joint_state_broadcaster",
        ],
        output="screen",
    )
    load_diff_drive_controller = ExecuteProcess(
        cmd=[
            "ros2", "run", "controller_manager", "spawner",
            "diff_drive_controller",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            robot_state_publisher,
            gz_sim,
            spawn_robot,
            # Chain the controller activation off the spawn completing.
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_robot,
                    on_exit=[load_joint_state_broadcaster],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=load_joint_state_broadcaster,
                    on_exit=[load_diff_drive_controller],
                )
            ),
        ]
    )
