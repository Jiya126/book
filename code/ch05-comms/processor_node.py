#!/usr/bin/env python3
"""Chapter 5 — the *think* stage of a sense-think-act pipeline.

Subscribes to std_msgs/Float64 readings on `range`, applies a single decision
rule (stop when an obstacle is closer than a threshold, otherwise proceed), and
publishes the resulting command as a std_msgs/String ("STOP"/"GO") on `cmd`.
This is the common shape of an intermediate node: subscriber and publisher at
once. The threshold is exposed as the `stop_distance_m` parameter (default 0.5).

Usage:
    python3 processor_node.py
    python3 processor_node.py --ros-args -p stop_distance_m:=0.75
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String


class Processor(Node):
    """Turns a distance stream into STOP/GO commands."""

    def __init__(self) -> None:
        super().__init__("processor")
        self.declare_parameter("stop_distance_m", 0.5)
        self.stop_distance = self.get_parameter("stop_distance_m").value
        self.sub = self.create_subscription(Float64, "range", self.on_range, 10)
        self.pub = self.create_publisher(String, "cmd", 10)
        self.get_logger().info(
            f"processor started; stop_distance_m={self.stop_distance:.2f}"
        )

    def on_range(self, msg: Float64) -> None:
        command = "STOP" if msg.data < self.stop_distance else "GO"
        self.pub.publish(String(data=command))
        self.get_logger().info(f"range={msg.data:.2f} m -> {command}")


def main() -> None:
    rclpy.init()
    node = Processor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
