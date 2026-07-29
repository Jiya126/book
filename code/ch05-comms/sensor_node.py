#!/usr/bin/env python3
"""Chapter 5 — the *sense* stage of a sense-think-act pipeline.

Simulates a forward-facing range sensor by publishing a std_msgs/Float64
distance-to-obstacle reading (metres) on the `range` topic at a fixed rate. The
reading oscillates smoothly toward and away from an obstacle, with a little
noise, so the downstream processor alternates between GO and STOP without any
real hardware. The publish rate is exposed as the `publish_rate_hz` parameter.

Usage:
    python3 sensor_node.py
    python3 sensor_node.py --ros-args -p publish_rate_hz:=5.0
"""

import math
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

# Bounds of the simulated sweep, in metres.
NEAR_M = 0.2
FAR_M = 1.5
PERIOD_S = 8.0  # time for one full near->far->near cycle


class SensorNode(Node):
    """Publishes a smoothly oscillating distance-to-obstacle reading."""

    def __init__(self) -> None:
        super().__init__("sensor_node")
        self.declare_parameter("publish_rate_hz", 2.0)
        rate = self.get_parameter("publish_rate_hz").value

        self.pub = self.create_publisher(Float64, "range", 10)
        self.timer = self.create_timer(1.0 / rate, self.publish_range)
        self.start = self.get_clock().now()
        self.get_logger().info(f"sensor_node publishing 'range' at {rate:.1f} Hz")

    def publish_range(self) -> None:
        elapsed = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        # Cosine sweep between NEAR_M and FAR_M, plus small sensor noise.
        midpoint = (FAR_M + NEAR_M) / 2.0
        amplitude = (FAR_M - NEAR_M) / 2.0
        distance = midpoint - amplitude * math.cos(2.0 * math.pi * elapsed / PERIOD_S)
        distance += random.gauss(0.0, 0.02)
        self.pub.publish(Float64(data=max(0.0, distance)))


def main() -> None:
    rclpy.init()
    node = SensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
