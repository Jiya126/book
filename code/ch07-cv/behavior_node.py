#!/usr/bin/env python3
"""Chapter 7 — behavior node that steers the robot toward a perceived target.

Subscribes to the normalized horizontal error on /target/x_error and publishes a
geometry_msgs/Twist on /cmd_vel. It drives forward at a constant modest speed
while applying proportional steering, omega = -k * e, to reduce the error. When
the perception node reports the target is lost (sentinel 2.0), the robot stops or
rotates in place to search, depending on the search_speed parameter.

Parameters:
    gain : proportional steering gain k (default 1.5)
    forward_speed : constant forward speed in m/s (default 0.15)
    search_speed : yaw rate in rad/s used to search when the target is lost
                   (0.0 = stop and wait; default 0.4)

Usage:
    python3 behavior_node.py --ros-args -p use_sim_time:=true

Dependencies: rclpy.
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32

TARGET_LOST = 2.0  # must match the sentinel published by perception_node.py


class BehaviorNode(Node):
    """Turns a horizontal error into forward-and-steer velocity commands."""

    def __init__(self) -> None:
        super().__init__("behavior_node")
        self.declare_parameter("gain", 1.5)
        self.declare_parameter("forward_speed", 0.15)
        self.declare_parameter("search_speed", 0.4)

        self.create_subscription(Float32, "/target/x_error", self.on_error, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.get_logger().info("behavior_node started; waiting for /target/x_error ...")

    def on_error(self, msg: Float32) -> None:
        cmd = Twist()
        if msg.data == TARGET_LOST:
            # Target not visible: rotate in place to reacquire, or stop if search
            # is disabled. Forward speed stays zero so we do not drive blind.
            cmd.angular.z = float(self.get_parameter("search_speed").value)
        else:
            gain = float(self.get_parameter("gain").value)
            cmd.linear.x = float(self.get_parameter("forward_speed").value)
            cmd.angular.z = -gain * msg.data  # steer to drive the error to zero
        self.cmd_pub.publish(cmd)


def main() -> None:
    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
