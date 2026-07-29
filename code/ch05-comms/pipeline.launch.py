#!/usr/bin/env python3
"""Chapter 5 — start the full sense-think-act pipeline.

Launches the sensor, processor, and command nodes together as one system and
sets the processor's `stop_distance_m` parameter from here, demonstrating that
the pipeline's behaviour can be retuned from the launch file with no change to
the source. The three standalone scripts are started with `ExecuteProcess` so
no colcon build is required.

Usage:
    ros2 launch pipeline.launch.py
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess

HERE = Path(__file__).parent

# Retune the pipeline here rather than in the node source.
STOP_DISTANCE_M = 0.5


def generate_launch_description() -> LaunchDescription:
    sensor = ExecuteProcess(
        cmd=["python3", str(HERE / "sensor_node.py")],
        output="screen",
    )
    processor = ExecuteProcess(
        cmd=[
            "python3",
            str(HERE / "processor_node.py"),
            "--ros-args",
            "-p",
            f"stop_distance_m:={STOP_DISTANCE_M}",
        ],
        output="screen",
    )
    command = ExecuteProcess(
        cmd=["python3", str(HERE / "command_node.py")],
        output="screen",
    )
    return LaunchDescription([sensor, processor, command])
