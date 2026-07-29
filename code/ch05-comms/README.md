# Chapter 5 — Nodes, Topics, Services, and Actions

Companion code for Chapter 5. A complete three-node pipeline that exercises the
topic pattern end to end and mirrors the sense-think-act loop: a simulated range
sensor feeds a processor that decides STOP or GO, which in turn drives a
stand-in motor node.

## Contents

| File | Purpose |
| --- | --- |
| `sensor_node.py` | *Sense*: publishes an oscillating `Float64` distance on `range` at a fixed rate |
| `processor_node.py` | *Think*: turns `range` into a `String` `cmd` ("STOP"/"GO") using `stop_distance_m` |
| `command_node.py` | *Act*: subscribes to `cmd` and logs the motor action it would take |
| `pipeline.launch.py` | Starts all three nodes and sets `stop_distance_m` on the processor |

## Prerequisites

- ROS 2 (current LTS) with `rclpy` and the standard `std_msgs` package.
- No pip dependencies (the nodes use only the Python standard library and ROS 2).

## Run the pipeline

Source ROS 2 in every terminal first:

```bash
source /opt/ros/<distro>/setup.bash
```

Start all three nodes at once:

```bash
ros2 launch pipeline.launch.py
```

The processor logs a decision for each reading, and the command node logs the
action it would take. To retune the stop threshold, edit `STOP_DISTANCE_M` in
`pipeline.launch.py` — no node source changes are needed.

## Run the nodes individually

Each node is a standalone script and can be run on its own in a sourced
terminal:

```bash
# Terminal 1 — sense (optionally set the rate)
python3 sensor_node.py --ros-args -p publish_rate_hz:=5.0

# Terminal 2 — think (optionally set the threshold)
python3 processor_node.py --ros-args -p stop_distance_m:=0.75

# Terminal 3 — act
python3 command_node.py
```

## Inspect the topics

Observe the data flowing between the nodes:

```bash
ros2 topic echo /range
ros2 topic echo /cmd
ros2 topic hz /range
```
