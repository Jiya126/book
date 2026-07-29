#!/usr/bin/env python3
"""Collect labelled IMU windows for the terrain classifier — Chapter 14.

Subscribes to an IMU topic (sensor_msgs/Imu on /imu), buffers fixed-length
windows of vertical acceleration (linear_acceleration.z), reduces each full
window to a feature vector, and appends a labelled row to a CSV. Drive the robot
over one terrain type at a time, passing the matching --label, so every window
recorded during that run is known to belong to that class.

Workflow:
    1. Start the simulation (or real robot) publishing /imu.
    2. Drive continuously over *smooth* terrain and run:
           python3 collect_data.py --label 0
       Repeat over *rough* (--label 1) and *slippery* (--label 2), appending to
       the same CSV each time. Stop each run with Ctrl-C once you have enough
       windows for that surface.

Usage:
    python3 collect_data.py --ros-args -p label:=0
    python3 collect_data.py --label 1 --csv terrain_data.csv

Deps: rclpy, sensor_msgs, numpy  (ROS 2 installed separately; see README)
"""

import argparse
import csv
import os
from collections import deque
from typing import Deque

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from features import extract_features, TERRAIN_NAMES

# Windowing must match training and deployment: same sample count and rate.
WINDOW_SIZE = 128
SAMPLE_DT = 0.01  # 100 Hz IMU, seconds per sample


class TerrainDataCollector(Node):
    """Buffers IMU windows and appends labelled feature rows to a CSV."""

    def __init__(self, label: int, csv_path: str) -> None:
        super().__init__("terrain_data_collector")
        # A ROS param mirrors the CLI flag so the node also works under ros2 run.
        self.label = int(self.declare_parameter("label", label).value)
        self.csv_path = csv_path
        self.buffer: Deque[float] = deque(maxlen=WINDOW_SIZE)
        self.rows_written = 0

        # Write a header only when starting a fresh file.
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, "w", newline="") as f:
                csv.writer(f).writerow(["mean", "std", "dominant_freq", "label"])

        self.create_subscription(Imu, "/imu", self.on_imu, 50)
        name = TERRAIN_NAMES[self.label] if self.label < len(TERRAIN_NAMES) else "?"
        self.get_logger().info(
            f"collecting label={self.label} ({name}); drive over this terrain now"
        )

    def on_imu(self, msg: Imu) -> None:
        self.buffer.append(msg.linear_acceleration.z)
        # Emit one feature row per full, non-overlapping window.
        if len(self.buffer) == WINDOW_SIZE:
            feats = extract_features(np.array(self.buffer), SAMPLE_DT)
            with open(self.csv_path, "a", newline="") as f:
                csv.writer(f).writerow([*feats, self.label])
            self.buffer.clear()
            self.rows_written += 1
            if self.rows_written % 10 == 0:
                self.get_logger().info(f"{self.rows_written} windows written")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Collect labelled IMU terrain data.")
    parser.add_argument("--label", type=int, default=0,
                        help="terrain class: 0=smooth, 1=rough, 2=slippery")
    parser.add_argument("--csv", default="terrain_data.csv",
                        help="CSV to append labelled feature rows to")
    # Ignore ROS-specific flags such as --ros-args so both launch styles work.
    args, _ = parser.parse_known_args()
    return args


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = TerrainDataCollector(args.label, args.csv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f"done: {node.rows_written} windows -> {node.csv_path}"
        )
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
