# Chapter 14 — Machine Learning Foundations

Companion code for Chapter 14. Build a complete supervised-learning component from
scratch — a terrain classifier that infers *smooth*, *rough*, or *slippery* ground from
the vibration signature of the robot's IMU — and subject it to an honest evaluation.

## Contents

| File | Purpose |
| --- | --- |
| `features.py` | `extract_features(accel_window, dt)` (mean, std, dominant FFT frequency) plus a helper to build a feature matrix |
| `collect_data.py` | rclpy node that buffers IMU windows and appends labelled feature rows to a CSV |
| `train_terrain.py` | Stratified train/test split, `RandomForestClassifier`, accuracy + confusion matrix, saves the model with joblib |
| `terrain_classifier_node.py` | rclpy node that predicts terrain from a sliding IMU window and publishes it on `/terrain` |

## Prerequisites

- `pip install numpy scikit-learn joblib`
- ROS 2 (current LTS) for the two nodes, with a source of `sensor_msgs/Imu` on `/imu`
  (the simulated robot from Chapter 6, or real hardware). The nodes are not needed for
  training: `train_terrain.py` runs standalone on a synthetic dataset when no CSV exists.

## Workflow: collect, train, deploy

### 1. Collect labelled data

Drive the robot over one terrain type at a time, passing the matching label
(`0=smooth`, `1=rough`, `2=slippery`). Every window recorded during a run is appended
to the same CSV.

```bash
# Drive continuously over smooth ground, then Ctrl-C when you have enough windows.
python3 collect_data.py --label 0
python3 collect_data.py --label 1   # rough
python3 collect_data.py --label 2   # slippery
```

### 2. Train with an honest split

```bash
# Uses terrain_data.csv if present, otherwise a synthetic 3-class demo dataset.
python3 train_terrain.py
```

This prints the held-out test accuracy and a confusion matrix, then writes
`terrain_rf.joblib`.

### 3. Deploy and observe failure

```bash
python3 terrain_classifier_node.py --ros-args -p model:=terrain_rf.joblib
# In another terminal:
ros2 topic echo /terrain
```

Run it on a surface the model was *not* trained on, or the same surface at a different
speed, and watch the confident but wrong predictions — the sim-to-real gap and
distributional shift, first-hand.
