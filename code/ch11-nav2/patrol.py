#!/usr/bin/env python3
"""Continuous multi-waypoint patrol using Nav2.

Drives an ordered list of waypoints forming a loop through the environment, using
nav2_simple_commander's followWaypoints, and repeats the loop indefinitely. Edit
WAYPOINTS to match your saved map.

Usage:
    python3 patrol.py --ros-args -p use_sim_time:=true
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# (x, y) waypoints in the map frame; adjust to your environment.
WAYPOINTS = [
    (2.0, 1.0),
    (2.0, -1.5),
    (-1.0, -1.5),
    (-1.0, 1.0),
]


def make_pose(navigator: BasicNavigator, x: float, y: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose


def patrol(navigator: BasicNavigator, waypoints: list[PoseStamped]) -> None:
    """Drive the waypoint loop repeatedly until interrupted."""
    lap = 0
    while rclpy.ok():
        lap += 1
        navigator.get_logger().info(f"starting patrol lap {lap}")
        navigator.followWaypoints(waypoints)
        while not navigator.isTaskComplete():
            feedback = navigator.getFeedback()
            if feedback:
                navigator.get_logger().info(
                    f"heading to waypoint {feedback.current_waypoint}"
                )
        if navigator.getResult() != TaskResult.SUCCEEDED:
            navigator.get_logger().warn("lap did not complete cleanly; retrying")


def main() -> None:
    rclpy.init()
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active()

    waypoints = [make_pose(navigator, x, y) for x, y in WAYPOINTS]
    try:
        patrol(navigator, waypoints)
    except KeyboardInterrupt:
        navigator.get_logger().info("patrol stopped")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
