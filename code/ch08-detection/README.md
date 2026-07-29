# Chapter 8 — Deep Learning for Perception

Companion code for Chapter 8. A ROS 2 node that gives the simulated robot semantic
perception: it runs a pretrained YOLO detector on the camera feed and publishes labeled
bounding boxes for downstream behaviors.

## Contents

| File | Purpose |
| --- | --- |
| `detector_node.py` | Runs a pretrained YOLO model on `/camera/image_raw`, publishes `vision_msgs/Detection2DArray` on `/detections` and an annotated image on `/detections/image` |

## Prerequisites

- ROS 2 (current LTS) with `cv_bridge` (`vision_opencv`) and `vision_msgs` installed.
- The simulated world and robot from Chapter 6, publishing a camera feed on
  `/camera/image_raw`.
- Python packages: `ultralytics`, `opencv-python`, `numpy`.

The system ROS 2 packages install with apt, for example:

```bash
sudo apt install ros-<distro>-vision-opencv ros-<distro>-vision-msgs
```

## Model download

The `model` parameter names an ultralytics model (default `yolov8n.pt`, the smallest and
fastest). On first use ultralytics downloads the weights automatically to its cache, so
the first run needs network access; later runs are offline. Swap in a larger variant
(`yolov8s.pt`, `yolov8m.pt`, ...) for higher accuracy at the cost of latency.

## Run it

```bash
# Detector with the default nano model
python3 detector_node.py --ros-args -p use_sim_time:=true

# Larger model and a stricter confidence threshold
python3 detector_node.py --ros-args \
  -p model:=yolov8s.pt -p confidence:=0.6
```

Inspect the results live:

```bash
# Annotated image
ros2 run rqt_image_view rqt_image_view   # select /detections/image

# Raw detection messages
ros2 topic echo /detections
```

Each `Detection2DArray` copies the image header, so every box carries the correct
timestamp and frame_id — the link that lets the TF tree place detections in the world.

## Optional: depth back-projection

If the simulation provides a depth camera, you can turn each 2D box into a 3D target.
Read the depth `Z` at the box center `(u, v)` and use the camera intrinsics `K` from
`/camera/camera_info`:

```
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
```

Transformed through the TF tree into the robot's base frame, this converts a semantic
detection into a geometric target for the navigation and control layers of later chapters.
