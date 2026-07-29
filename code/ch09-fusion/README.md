# Chapter 9 — Sensor Fusion and State Estimation

Companion code for Chapter 9. Fuse wheel odometry and IMU into a smooth, drift-reduced
pose with `robot_localization`'s EKF, then compare the raw and fused traces.

## Contents

| File | Purpose |
| --- | --- |
| `ekf.yaml` | `robot_localization` `ekf_node` config: fuses `/odom` + `/imu`, publishes `odometry/filtered` and the `odom`→`base_link` transform |
| `fusion.launch.py` | Launches `robot_localization`'s `ekf_node` with `ekf.yaml` |
| `trace_poses.py` | Logs raw `/odom` and fused `/odometry/filtered` positions side by side for evaluation |

## Prerequisites

- ROS 2 (current LTS) with `robot_localization` installed
  (`sudo apt install ros-<distro>-robot-localization`).
- The simulated world and robot from Chapter 6, publishing wheel odometry (an `Odometry`
  message with a sensible covariance) and IMU data (an `Imu` message).
- Python packages: none beyond the ROS 2 Python client library.

## How the fusion works

The EKF is configured, not programmed. Each sensor is declared as an input, and a
boolean mask selects which components of its message the filter trusts:

- **Wheel odometry** contributes the planar linear velocities and the yaw rate; its
  absolute pose is ignored because it drifts with wheel slip.
- **IMU** contributes yaw (absolute heading), the yaw rate, and the planar linear
  accelerations; its integrated position is ignored as too noisy.

With `world_frame: odom` the filter produces a smooth, continuous estimate suitable for
control and as the input to the localization of Chapter 10. See `ekf.yaml` for the full
component ordering of the `*_config` vectors.

## Remapping topics

`ekf.yaml` reads `/odom` and `/imu`. If your robot publishes different names, either edit
`odom0` / `imu0` in the YAML directly, or remap on the command line when launching the
node standalone:

```bash
ros2 run robot_localization ekf_node --ros-args \
  --params-file ekf.yaml \
  -r /odom:=/wheel/odometry \
  -r /imu:=/imu/data
```

## Run it

```bash
# Terminal 1: simulation (must publish odometry and IMU)
ros2 launch ch06_sim_robot world.launch.py

# Terminal 2: the EKF
ros2 launch fusion.launch.py

# Terminal 3: drive a loop that returns to the start
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Terminal 4: compare raw vs fused positions
python3 trace_poses.py --ros-args -p use_sim_time:=true
```

## Evaluation in RViz

Add two *Odometry* displays: one on `/odom` (raw wheel odometry) and one on
`/odometry/filtered` (fused). Drive a path that returns to its start. The fused trace
should be visibly smoother than the raw IMU-integrated pose, drift less than raw
odometry, and return closer to the true starting pose than either. `trace_poses.py`
prints the same comparison numerically for a quick side-by-side readout.
