#!/usr/bin/env python3
"""Chapter 17 — bring up the full capstone stack in loop order.

Starts the intelligent assistant on top of the layered stack built through the
book, in the incremental loop order the chapter recommends:

    simulation (Ch06) -> localization (Ch10) -> Nav2 (Ch11)
        -> perception (Ch07/Ch08) -> the assistant (Ch16/Ch17)

The heavy stack layers are shown as commented `IncludeLaunchDescription` blocks
with the exact bringup commands, so this file documents the whole system while
still running the assistant standalone in mock mode. Bring the layers up one at a
time (uncommenting as you go) and verify each before adding the next, exactly as
the chapter's five-step procedure prescribes.

Usage:
    ros2 launch capstone.launch.py
    ros2 launch capstone.launch.py mock:=false
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess

# from launch.actions import IncludeLaunchDescription
# from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE = Path(__file__).parent
CH16 = HERE.parent / "ch16-llm"

# Set to your saved Chapter 10 map and ROS 2 distro when wiring the real stack.
MAP_YAML = "$HOME/maps/my_world.yaml"


def generate_launch_description() -> LaunchDescription:
    mock_arg = DeclareLaunchArgument(
        "mock",
        default_value="true",
        description="run the assistant in simulation (true) or against the real stack (false)",
    )

    # --- Step 1: simulation (Chapter 6) -------------------------------------
    # Bring up the simulated world and robot, then confirm teleoperation.
    #   ros2 launch ch06_sim_robot world.launch.py
    # sim = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource("<ch06 path>/world.launch.py"),
    # )

    # --- Step 2: localization against the Chapter 10 map --------------------
    #   ros2 launch nav2_bringup localization_launch.py \
    #     map:=$HOME/maps/my_world.yaml use_sim_time:=true
    # Set the initial pose with RViz's 2D Pose Estimate tool once it is up.
    # localization = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource("<nav2_bringup>/localization_launch.py"),
    #     launch_arguments={"map": MAP_YAML, "use_sim_time": "true"}.items(),
    # )

    # --- Step 3: Nav2 navigation servers (Chapter 11) ----------------------
    #   ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true
    # navigation = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource("<nav2_bringup>/navigation_launch.py"),
    #     launch_arguments={"use_sim_time": "true"}.items(),
    # )

    # --- Step 4: perception (Chapters 7 and 8) -----------------------------
    # The detector publishes into the world model so plans stay grounded.
    #   python3 ../ch07-cv/perception_node.py
    #   python3 ../ch08-detection/detector_node.py   # (Chapter 8 detector)
    # perception = ExecuteProcess(
    #     cmd=["python3", str(HERE.parent / "ch07-cv" / "perception_node.py")],
    #     output="screen",
    # )

    # --- Step 5: the assistant (Chapters 16 and 17) ------------------------
    # The world model and the assistant orchestrator run in every mode; in mock
    # mode they exercise the full plan -> guardrail -> execute loop with no
    # hardware. Feed detections/pose into the world model from Ch08/Ch10 when wired.
    world_model = ExecuteProcess(
        cmd=["python3", str(CH16 / "world_model.py")],
        output="screen",
    )
    assistant = ExecuteProcess(
        cmd=["python3", str(HERE / "assistant_robot.py")],
        output="screen",
    )

    return LaunchDescription(
        [
            mock_arg,
            # Uncomment these in order as each layer is verified:
            # sim,
            # localization,
            # navigation,
            # perception,
            world_model,
            assistant,
        ]
    )
