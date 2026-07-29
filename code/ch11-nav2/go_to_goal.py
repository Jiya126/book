#!/usr/bin/env python3
"""Send a single navigation goal to Nav2 and report progress.

Uses nav2_simple_commander's BasicNavigator to send a NavigateToPose goal in the
`map` frame, then polls action feedback until the task completes.

Usage:
    python3 go_to_goal.py --ros-args -p use_sim_time:=true
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(
    navigator: BasicNavigator, x: float, y: float, yaw_z: float = 0.0, yaw_w: float = 1.0
) -> PoseStamped:
    """Build a PoseStamped in the map frame, stamped with the current time.

    Orientation is given directly as the z and w components of a yaw-only
    quaternion (see Chapter 3 for the orientation representation).
    """
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = yaw_z
    pose.pose.orientation.w = yaw_w
    return pose


def main() -> None:
    rclpy.init()
    navigator = BasicNavigator()

    # Block until every Nav2 server is up and localization is active.
    navigator.waitUntilNav2Active()

    goal = make_pose(navigator, x=2.0, y=1.0)
    navigator.get_logger().info(f"navigating to ({goal.pose.position.x}, {goal.pose.position.y})")
    navigator.goToPose(goal)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            navigator.get_logger().info(
                f"distance remaining: {feedback.distance_remaining:.2f} m"
            )

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info("goal reached")
    elif result == TaskResult.CANCELED:
        navigator.get_logger().info("navigation canceled")
    else:
        navigator.get_logger().info("navigation failed")

    rclpy.shutdown()


if __name__ == "__main__":
    main()
