#!/usr/bin/env python3
"""Deploy the terrain classifier as a ROS 2 node — Chapter 14.

Subscribes to the IMU topic (sensor_msgs/Imu on /imu), maintains a sliding
window of vertical acceleration, extracts the same features used in training,
predicts the terrain with the joblib-saved random forest, and publishes the
predicted class name on /terrain (std_msgs/String). The instructive exercise is
to run it on terrain the model was not trained on and watch the confident,
incorrect predictions that expose the sim-to-real gap.

Usage:
    python3 terrain_classifier_node.py --ros-args -p model:=terrain_rf.joblib

Deps: rclpy, sensor_msgs, std_msgs, numpy, joblib  (ROS 2 installed separately)
"""

from collections import deque
from typing import Deque

import numpy as np
import joblib

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from features import extract_features, TERRAIN_NAMES

# Must match the windowing used in collect_data.py and training.
WINDOW_SIZE = 128
SAMPLE_DT = 0.01  # 100 Hz IMU, seconds per sample


class TerrainClassifierNode(Node):
    """Classifies terrain from a sliding IMU window and publishes the label."""

    def __init__(self) -> None:
        super().__init__("terrain_classifier")
        model_path = self.declare_parameter("model", "terrain_rf.joblib").value
        self.clf = joblib.load(model_path)
        self.buffer: Deque[float] = deque(maxlen=WINDOW_SIZE)

        self.pub = self.create_publisher(String, "/terrain", 10)
        self.create_subscription(Imu, "/imu", self.on_imu, 50)
        self.get_logger().info(f"terrain_classifier started with model {model_path}")

    def on_imu(self, msg: Imu) -> None:
        self.buffer.append(msg.linear_acceleration.z)
        # A sliding window: predict on every new sample once the buffer is full.
        if len(self.buffer) < WINDOW_SIZE:
            return
        feats = extract_features(np.array(self.buffer), SAMPLE_DT)
        label = int(self.clf.predict(feats.reshape(1, -1))[0])
        name = TERRAIN_NAMES[label] if label < len(TERRAIN_NAMES) else str(label)
        self.pub.publish(String(data=name))


def main() -> None:
    rclpy.init()
    node = TerrainClassifierNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
