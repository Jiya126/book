#!/usr/bin/env python3
"""Report AMCL's positional uncertainty as it converges.

Subscribes to /amcl_pose (a PoseWithCovarianceStamped) and logs the robot's
estimated position together with a single scalar summarizing the localizer's
uncertainty: the standard deviation of position, sqrt(var_x + var_y).

Usage:
    python3 pose_monitor.py --ros-args -p use_sim_time:=true
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class PoseMonitor(Node):
    """Logs AMCL position and uncertainty on every /amcl_pose update."""

    def __init__(self) -> None:
        super().__init__("pose_monitor")
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, 10
        )
        self.get_logger().info("pose_monitor started; waiting for /amcl_pose ...")

    def on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        cov = msg.pose.covariance          # row-major 6x6 (x, y, z, roll, pitch, yaw)
        var_x, var_y = cov[0], cov[7]      # variances of x and y
        spread = math.sqrt(var_x + var_y)  # position standard deviation (m)
        p = msg.pose.pose.position
        self.get_logger().info(
            f"pose=({p.x:+.2f}, {p.y:+.2f}) m  uncertainty={spread:.3f} m"
        )


def main() -> None:
    rclpy.init()
    node = PoseMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
