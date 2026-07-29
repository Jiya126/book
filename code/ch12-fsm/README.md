# Chapter 12 — Reflexes and State Machines

Companion code for Chapter 12. A patrol-and-react behavior built as a four-state finite
state machine: the robot patrols a waypoint loop until its detector reports an object,
then approaches it, reports it, and resumes the interrupted patrol leg.

## Contents

| File | Purpose |
| --- | --- |
| `patrol_react_fsm.py` | Single rclpy node running a timer-driven FSM (`PATROL`/`APPROACH`/`REPORT`/`RESUME`) over a non-blocking Nav2 `NavigateToPose` action client |

The machine sends each patrol waypoint to Nav2, polls the action status every cycle, and
never blocks the loop. A confident detection on `/detections` triggers `APPROACH`
(cancelling the current goal and navigating to the object), `REPORT` pauses to log the
find, and `RESUME` drives back to the interrupted waypoint before patrol continues. Every
state transition is logged.

## Prerequisites

- ROS 2 (current LTS) with `navigation2`, `nav2_bringup`, and `nav2_msgs`.
- `vision_msgs` for the `Detection2DArray` detection interface.
- A map saved in Chapter 10 at `~/maps/my_world.yaml` and the Chapter 11 Nav2 bringup.
- A detection source publishing `vision_msgs/Detection2DArray` on `/detections`, whose
  result poses are in (or transformable to) the `map` frame. This is the object detector
  from Part III; in simulation you can substitute a stub publisher.

pip dependencies: none beyond the ROS 2 distribution (all message and action packages
listed above ship with the desktop install). Install missing ones with
`sudo apt install ros-<distro>-navigation2 ros-<distro>-nav2-bringup ros-<distro>-vision-msgs`.

## Bring up the stack

This project builds directly on the Chapter 10 map and the Chapter 11 Nav2 bringup.

```bash
# Terminal 1: simulation
ros2 launch ch06_sim_robot world.launch.py

# Terminal 2: localization against the Chapter 10 map
ros2 launch nav2_bringup localization_launch.py \
  map:=$HOME/maps/my_world.yaml use_sim_time:=true

# Terminal 3: the Nav2 navigation servers
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true

# Terminal 4: your object detector publishing on /detections
```

Set the robot's initial pose in RViz with the **2D Pose Estimate** tool before starting
the FSM.

## Run the behavior

```bash
python3 patrol_react_fsm.py --ros-args -p use_sim_time:=true
```

Watch the terminal for the logged transitions and, in RViz, confirm that the robot
diverts to an object placed in its path, reports, and returns to its patrol. The `RESUME`
state is deliberately explicit: remembering the interrupted activity is exactly the
awkwardness that motivates the behavior trees of Chapter 13.
