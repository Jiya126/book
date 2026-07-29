# Chapter 10 — Localization and Mapping (SLAM)

Companion code for Chapter 10. Build a map with `slam_toolbox`, save it, then localize
within it using AMCL.

## Contents

| File | Purpose |
| --- | --- |
| `pose_monitor.py` | Subscribes to `/amcl_pose` and reports positional uncertainty as AMCL converges |
| `mapper_params_online_async.yaml` | Tuned `slam_toolbox` parameters for the laptop simulation |

## Prerequisites

- ROS 2 (current LTS) with `slam_toolbox`, `nav2_map_server`, and `nav2_amcl` installed.
- The simulated world and robot from Chapter 6 (`ch06-sim-robot/`).

## Part 1 — Build and save a map

```bash
# Terminal 1: simulation
ros2 launch ch06_sim_robot world.launch.py

# Terminal 2: SLAM (online, asynchronous), using simulation time
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$PWD/mapper_params_online_async.yaml \
  use_sim_time:=true

# Terminal 3: drive the robot to explore; close at least one loop
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# When the map looks complete, save it (from any terminal)
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_world
```

This writes `~/maps/my_world.pgm` and `~/maps/my_world.yaml`.

## Part 2 — Localize within the saved map

```bash
# Terminal 1: simulation (restart)
ros2 launch ch06_sim_robot world.launch.py

# Terminal 2: AMCL localization against the saved map
ros2 launch nav2_bringup localization_launch.py \
  map:=$HOME/maps/my_world.yaml use_sim_time:=true

# Terminal 3: monitor convergence (set an initial pose in RViz first)
python3 pose_monitor.py --ros-args -p use_sim_time:=true
```

In RViz, use the **2D Pose Estimate** tool to seed AMCL, add a *PoseArray* display on
`/particlecloud`, and drive the robot a short distance to watch the estimate converge.
