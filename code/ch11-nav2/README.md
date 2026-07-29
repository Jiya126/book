# Chapter 11 — Autonomous Navigation with Nav2

Companion code for Chapter 11. Send navigation goals programmatically, avoid dynamic
obstacles, and run a multi-waypoint patrol on top of the map built in Chapter 10.

## Contents

| File | Purpose |
| --- | --- |
| `go_to_goal.py` | Sends a single `NavigateToPose` goal via `nav2_simple_commander` and prints feedback |
| `patrol.py` | Drives an ordered waypoint loop indefinitely using `followWaypoints` |

## Prerequisites

- ROS 2 (current LTS) with `navigation2`, `nav2_bringup`, and `nav2_simple_commander`.
- A map saved in Chapter 10 at `~/maps/my_world.yaml`.
- The simulated world and robot from Chapter 6.

## Bring up the stack

```bash
# Terminal 1: simulation
ros2 launch ch06_sim_robot world.launch.py

# Terminal 2: localization against the Chapter 10 map
ros2 launch nav2_bringup localization_launch.py \
  map:=$HOME/maps/my_world.yaml use_sim_time:=true

# Terminal 3: the Nav2 navigation servers
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true
```

Set the robot's initial pose in RViz with the **2D Pose Estimate** tool before sending
goals from code.

## Run the behaviors

```bash
# Single goal
python3 go_to_goal.py --ros-args -p use_sim_time:=true

# Continuous multi-waypoint patrol
python3 patrol.py --ros-args -p use_sim_time:=true
```

To exercise dynamic obstacle avoidance, spawn a box in Gazebo on the planned path while a
goal or patrol lap is in progress and watch the controller (and, if needed, a replanned
global path) route around it.
