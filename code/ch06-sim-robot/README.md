# Chapter 6 — Describing and Simulating Robots

Companion code for Chapter 6. Assemble the book's running example — a
differential-drive mobile robot — by describing it in URDF/Xacro, spawning it in
Gazebo, visualizing it in RViz, and driving it with keyboard teleoperation.

## Contents

| File | Purpose |
| --- | --- |
| `urdf/diffbot.urdf.xacro` | Robot description: box chassis, two driven wheels, one passive caster, with a `ros2_control` block and the Gazebo control plugin |
| `config/diff_drive_controller.yaml` | `ros2_control` config for the `joint_state_broadcaster` and `diff_drive_controller` |
| `launch/display.launch.py` | `robot_state_publisher` + `joint_state_publisher_gui` + RViz (describe → visualize) |
| `launch/gazebo.launch.py` | Gazebo bringup, robot spawn, and controller activation (describe → spawn → drive) |

## Prerequisites

- ROS 2 (current LTS) with:
  - `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`
  - `xacro`
  - `ros2_control`, `ros2_controllers` (provides `diff_drive_controller` and
    `joint_state_broadcaster`)
  - `ros_gz_sim` and `gz_ros2_control` (modern Gazebo integration)
  - `teleop_twist_keyboard`
- No pip dependencies (everything here is ROS 2 packages and Xacro).

::: version caveat
Gazebo and its ROS integration are versioned independently of ROS 2, and the
launch entrypoints and plugin names differ across releases. This package targets
**modern Gazebo** (formerly "Ignition") via `ros_gz_sim` and the
`gz_ros2_control/GazeboSimSystem` hardware plugin. On setups using **classic
Gazebo**, use `gazebo_ros` (`gazebo.launch.py`, `spawn_entity.py`) and the
`gazebo_ros2_control` plugin instead. Match the versions to your distro using
the docs linked below.
:::

## Bringup steps

Source ROS 2 in every terminal first:

```bash
source /opt/ros/<distro>/setup.bash
```

### Step 1 — Describe and visualize

Publish the description and inspect it in RViz with movable joints:

```bash
ros2 launch display.launch.py
```

In RViz, set the **Fixed Frame** to `base_link` and add a **RobotModel** display
(topic `/robot_description`) and a **TF** display. The robot should appear with
both wheels and the caster; the GUI sliders spin the `continuous` wheel joints.
Confirm the transform tree is connected:

```bash
ros2 run tf2_tools view_frames
```

### Step 2 — Spawn in Gazebo

Bring up Gazebo, spawn the robot, and activate the controllers:

```bash
ros2 launch gazebo.launch.py
```

Confirm the control interface topics are present:

```bash
ros2 topic list          # expect /cmd_vel and /odom
ros2 control list_controllers
```

### Step 3 — Visualize while simulating

With Gazebo running, start RViz separately and add **RobotModel**, **TF**, and
**Odometry** (topic `/odom`) displays. The robot's frames should track its
motion — this confirms the description, the transforms, and the simulator agree.

### Step 4 — Drive

Teleoperate the robot by publishing `geometry_msgs/Twist` on `cmd_vel`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Drive with the keyboard and watch the robot move in Gazebo and its `odom` frame
follow in RViz.

## Exercise: add a sensor

The description leaves a sensor mount as an exercise. Attach a laser scanner or
a camera to `base_link` with a `fixed` joint, add the matching Gazebo sensor
plugin so it publishes to a topic, and confirm the data with `ros2 topic echo`
and an RViz display. Keep the wheel geometry in the URDF consistent with
`config/diff_drive_controller.yaml` if you retune the robot.

## Documentation

- URDF / Xacro: https://docs.ros.org/en/rolling/Tutorials/Intermediate/URDF/URDF-Main.html
- `ros2_control`: https://control.ros.org
- `diff_drive_controller`: https://control.ros.org/rolling/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html
- Gazebo + ROS 2 (`ros_gz`): https://gazebosim.org/docs
- `gz_ros2_control`: https://control.ros.org/rolling/doc/gz_ros2_control/doc/index.html
