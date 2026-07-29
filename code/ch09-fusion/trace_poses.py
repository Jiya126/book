#!/usr/bin/env python3
"""Chapter 9 — compare raw and fused pose traces side by side.

Subscribes to the raw wheel odometry on /odom and the EKF output on
/odometry/filtered, and logs the two (x, y) positions together on every fused
update. Watching the columns while driving a loop shows how the fused estimate
smooths the raw odometry and reduces heading drift, which is the evaluation step
of the chapter project.

Usage:
    python3 trace_poses.py --ros-args -p use_sim_time:=true

Dependencies: rclpy.
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class PoseTracer(Node):
    """Logs raw /odom and fused /odometry/filtered positions together."""

    def __init__(self) -> None:
        super().__init__("trace_poses")
        self.declare_parameter("raw_topic", "/odom")
        self.declare_parameter("fused_topic", "/odometry/filtered")

        raw_topic = self.get_parameter("raw_topic").value
        fused_topic = self.get_parameter("fused_topic").value

        self.last_raw: tuple[float, float] | None = None
        self.create_subscription(Odometry, raw_topic, self.on_raw, 10)
        self.create_subscription(Odometry, fused_topic, self.on_fused, 10)
        self.get_logger().info(
            f"trace_poses started; comparing {raw_topic} vs {fused_topic}"
        )

    def on_raw(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.last_raw = (p.x, p.y)

    def on_fused(self, msg: Odometry) -> None:
        # Fused updates drive the log so the two traces are sampled in step.
        p = msg.pose.pose.position
        if self.last_raw is None:
            return
        rx, ry = self.last_raw
        self.get_logger().info(
            f"raw=({rx:+.2f}, {ry:+.2f}) m   fused=({p.x:+.2f}, {p.y:+.2f}) m"
        )


def main() -> None:
    rclpy.init()
    node = PoseTracer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
