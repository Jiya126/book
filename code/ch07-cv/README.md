# Chapter 7 — Computer Vision for Robots

Companion code for Chapter 7. A two-node perception pipeline that makes the simulated
robot follow a target using only its camera: one node turns images into a horizontal
error, the other turns that error into motion.

## Contents

| File | Purpose |
| --- | --- |
| `perception_node.py` | Segments a target by HSV color, publishes the normalized horizontal error on `/target/x_error` and an annotated image on `/target/debug_image` |
| `behavior_node.py` | Proportional steering: converts the error into a `Twist` on `/cmd_vel`, searches when the target is lost |
| `follower.launch.py` | Launches both nodes together |

## Prerequisites

- ROS 2 (current LTS) with `cv_bridge` and `vision_opencv`.
- The simulated world and robot from Chapter 6, publishing a camera feed on
  `/camera/image_raw` and accepting velocity commands on `/cmd_vel`.
- Python packages: `opencv-python`, `numpy`.

## Color follower vs. line follower

Both use the *same* `perception_node.py`. The only difference is where it looks and what
color it thresholds for:

- **Color follower** looks at the whole frame (`crop_fraction:=1.0`, the default) and
  tracks a colored object such as a ball.
- **Line follower** looks only at the lower portion of the frame, where the line nearest
  the robot appears (`crop_fraction:=0.4`), and thresholds for the line's color. The
  centroid of the line pixels gives the same horizontal error, so the identical behavior
  node steers along it.

## Run it

```bash
# Both nodes at once (color follower, default HSV bounds)
ros2 launch follower.launch.py

# Or run the nodes separately to tune parameters live
python3 perception_node.py --ros-args -p use_sim_time:=true
python3 behavior_node.py   --ros-args -p use_sim_time:=true -p gain:=1.8
```

Line-follower example (crop to the lower 40% and threshold for a bright line):

```bash
python3 perception_node.py --ros-args \
  -p crop_fraction:=0.4 \
  -p hue_lower:=20 -p sat_lower:=80  -p val_lower:=120 \
  -p hue_upper:=35 -p sat_upper:=255 -p val_upper:=255
```

## Tuning the HSV bounds

The mask is built with `cv2.inRange` between a lower and upper HSV bound. In OpenCV, hue
runs 0–179 and saturation and value 0–255. To find bounds for your target:

1. View the debug image live: `ros2 run rqt_image_view rqt_image_view` on
   `/target/debug_image`. When the target is masked cleanly, its contour and centroid are
   drawn and the printed error `e` sits near `0.0` when the target is centered.
2. Widen `hue_*` until the whole target is included, then tighten `sat_lower` and
   `val_lower` to reject washed-out background. HSV bounds tolerate lighting changes far
   better than RGB because hue is largely independent of brightness.
3. Red wraps around the hue circle (near both 0 and 179). The defaults cover the low end;
   for the high end use a second range or shift the target's color.

`behavior_node.py` gains: raise `gain` for a snappier turn toward the target, lower it if
the robot oscillates. `forward_speed` sets the constant cruise speed, and `search_speed`
sets how fast the robot spins to reacquire a lost target (`0.0` to just stop and wait).
