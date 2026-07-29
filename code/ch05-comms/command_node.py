#!/usr/bin/env python3
"""Chapter 5 — the *act* stage of a sense-think-act pipeline.

Subscribes to std_msgs/String commands on `cmd` and logs the action it would
take, standing in for a real motor driver. Keeping the actuation stage in its
own single-responsibility node mirrors how a real robot's software is
decomposed: the processor decides, this node acts.

Usage:
    python3 command_node.py
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CommandNode(Node):
    """Reports the motor action implied by each STOP/GO command."""

    def __init__(self) -> None:
        super().__init__("command_node")
        self.sub = self.create_subscription(String, "cmd", self.on_cmd, 10)
        self.get_logger().info("command_node started; waiting for 'cmd' ...")

    def on_cmd(self, msg: String) -> None:
        if msg.data == "STOP":
            self.get_logger().info("STOP -> holding wheels (zero velocity)")
        else:
            self.get_logger().info("GO -> driving forward")


def main() -> None:
    rclpy.init()
    node = CommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
