#!/usr/bin/env python3
"""Chapter 13 "fetch" behavior tree built with py_trees and ticked from rclpy.

The tree encodes "accomplish the fetch, or recover": a top-level fallback whose
main branch is the sequence Search -> Detect -> Navigate -> PickUp -> Return, and
whose recovery branch is itself a fallback of a wider search followed by a return
to base. Every leaf is non-blocking: an action returns RUNNING until its work is
done and lets the next tick resume it, exactly as a robot behavior should.

The Nav2 and perception hooks live behind the small `RobotHooks` helper so the
tree structure stays legible. The spin/stop and NavigateToPose calls are real;
the gripper pick and place are clearly marked stubs that the reader wires up to
a real gripper action.

Usage:
    python3 fetch_bt.py --ros-args -p use_sim_time:=true
"""

from typing import Optional

import py_trees
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

# Only detections at or above this score count as the target object.
CONFIDENCE_THRESHOLD = 0.6

# Time budgets (seconds) for the search leaves and the stubbed gripper action.
SEARCH_BUDGET = 15.0
WIDER_SEARCH_BUDGET = 30.0
PICK_SECONDS = 3.0

SEARCH_ANGULAR_SPEED = 0.5   # rad/s, in-place rotation while scanning
WIDER_ANGULAR_SPEED = 0.8

TICK_PERIOD = 0.1  # tree tick period; the whole tree re-ticks from the root at 10 Hz


class RobotHooks:
    """Thin adapter between the behavior tree and the robot's ROS 2 interfaces.

    Keeping every robot side effect here means the leaf classes read as pure
    behavior-tree logic. Methods return `py_trees.common.Status` where a leaf
    simply forwards the result.
    """

    def __init__(self, node: Node) -> None:
        self.node = node
        self._cmd_pub = node.create_publisher(Twist, "cmd_vel", 10)

        # Non-blocking NavigateToPose client (see the Chapter 12 FSM for the same
        # send-once / poll-each-cycle pattern). The generation counter lets a
        # cancelled goal's callbacks be ignored.
        self._nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._nav_status = py_trees.common.Status.SUCCESS
        self._nav_gen = 0
        self._goal_handle = None

        self._pick_deadline = None

    # --- base motion (real) ----------------------------------------------

    def spin(self, angular_speed: float) -> None:
        """Rotate in place; call each RUNNING tick to keep the command fresh."""
        cmd = Twist()
        cmd.angular.z = angular_speed
        self._cmd_pub.publish(cmd)

    def stop(self) -> None:
        self._cmd_pub.publish(Twist())

    # --- navigation (real, non-blocking) ---------------------------------

    def start_navigation(self, pose: PoseStamped) -> None:
        self._nav_gen += 1
        gen = self._nav_gen
        self._nav_status = py_trees.common.Status.RUNNING
        self._goal_handle = None

        goal = NavigateToPose.Goal()
        goal.pose = pose
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, gen))

    def navigation_status(self) -> py_trees.common.Status:
        return self._nav_status

    def cancel_navigation(self) -> None:
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._nav_gen += 1
        self._goal_handle = None

    def _on_goal_response(self, future, gen: int) -> None:
        if gen != self._nav_gen:
            return
        handle = future.result()
        if not handle.accepted:
            self._nav_status = py_trees.common.Status.FAILURE
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self._on_nav_result(f, gen)
        )

    def _on_nav_result(self, future, gen: int) -> None:
        if gen != self._nav_gen:
            return
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self._nav_status = py_trees.common.Status.SUCCESS
        else:
            self._nav_status = py_trees.common.Status.FAILURE

    def home_pose(self) -> PoseStamped:
        """Map-frame pose of the home/base location the robot returns to."""
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.orientation.w = 1.0
        return pose

    # --- gripper (STUB) ---------------------------------------------------

    def start_pick(self) -> None:
        # STUB: replace with a real gripper action goal (e.g. control_msgs
        # GripperCommand). Here the pick is simulated as taking PICK_SECONDS.
        self._pick_deadline = self.node.get_clock().now() + Duration(seconds=PICK_SECONDS)

    def pick_status(self) -> py_trees.common.Status:
        # STUB: poll the real gripper action result instead of a timer.
        if self._pick_deadline is None:
            return py_trees.common.Status.FAILURE
        if self.node.get_clock().now() >= self._pick_deadline:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class Search(py_trees.behaviour.Behaviour):
    """Rotate and scan: RUNNING until a detection appears or the budget expires."""

    def __init__(
        self,
        name: str,
        hooks: RobotHooks,
        time_budget: float,
        angular_speed: float,
    ) -> None:
        super().__init__(name)
        self.hooks = hooks
        self.time_budget = time_budget
        self.angular_speed = angular_speed
        self._deadline = None
        self.blackboard = self.attach_blackboard_client(name=name)
        self.blackboard.register_key("target_available", access=py_trees.common.Access.READ)

    def initialise(self) -> None:
        self._deadline = self.hooks.node.get_clock().now() + Duration(seconds=self.time_budget)

    def update(self) -> py_trees.common.Status:
        if self.blackboard.target_available:
            self.hooks.stop()
            return py_trees.common.Status.SUCCESS
        if self.hooks.node.get_clock().now() >= self._deadline:
            self.hooks.stop()
            return py_trees.common.Status.FAILURE
        self.hooks.spin(self.angular_speed)
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status: py_trees.common.Status) -> None:
        # Stop rotating if we are pre-empted while still RUNNING.
        if new_status != py_trees.common.Status.SUCCESS:
            self.hooks.stop()


class Detect(py_trees.behaviour.Behaviour):
    """Condition: SUCCESS when a confident detection is on the blackboard."""

    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client(name=name)
        self.blackboard.register_key("target_available", access=py_trees.common.Access.READ)

    def update(self) -> py_trees.common.Status:
        if self.blackboard.target_available:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE


class Navigate(py_trees.behaviour.Behaviour):
    """Action: send the detection's pose to Nav2, RUNNING until it completes."""

    def __init__(self, name: str, hooks: RobotHooks) -> None:
        super().__init__(name)
        self.hooks = hooks
        self.blackboard = self.attach_blackboard_client(name=name)
        self.blackboard.register_key("target_pose", access=py_trees.common.Access.READ)

    def initialise(self) -> None:
        self.hooks.start_navigation(self.blackboard.target_pose)

    def update(self) -> py_trees.common.Status:
        return self.hooks.navigation_status()

    def terminate(self, new_status: py_trees.common.Status) -> None:
        if new_status == py_trees.common.Status.INVALID:
            # Pre-empted by a higher-priority branch: abandon the goal.
            self.hooks.cancel_navigation()


class PickUp(py_trees.behaviour.Behaviour):
    """Action: close the gripper on the object, RUNNING until done (stubbed)."""

    def __init__(self, name: str, hooks: RobotHooks) -> None:
        super().__init__(name)
        self.hooks = hooks

    def initialise(self) -> None:
        self.hooks.start_pick()

    def update(self) -> py_trees.common.Status:
        return self.hooks.pick_status()


class Return(py_trees.behaviour.Behaviour):
    """Action: navigate back to the home location, RUNNING until arrival."""

    def __init__(self, name: str, hooks: RobotHooks) -> None:
        super().__init__(name)
        self.hooks = hooks

    def initialise(self) -> None:
        self.hooks.start_navigation(self.hooks.home_pose())

    def update(self) -> py_trees.common.Status:
        return self.hooks.navigation_status()

    def terminate(self, new_status: py_trees.common.Status) -> None:
        if new_status == py_trees.common.Status.INVALID:
            self.hooks.cancel_navigation()


class ReturnToBase(Return):
    """Recovery action: return home, then report the failure to the operator."""

    def update(self) -> py_trees.common.Status:
        status = super().update()
        if status == py_trees.common.Status.SUCCESS:
            self.hooks.node.get_logger().warn(
                "fetch failed: object not found; returned to base"
            )
        return status


def build_tree(hooks: RobotHooks) -> py_trees.behaviour.Behaviour:
    """Assemble the fetch tree. `Search` is reused verbatim in the recovery branch."""
    main = py_trees.composites.Sequence(
        name="Fetch",
        memory=False,
        children=[
            Search("Search", hooks, SEARCH_BUDGET, SEARCH_ANGULAR_SPEED),
            Detect("Detect"),
            Navigate("Navigate", hooks),
            PickUp("PickUp", hooks),
            Return("Return", hooks),
        ],
    )
    recovery = py_trees.composites.Selector(
        name="Recovery",
        memory=False,
        children=[
            Search("WiderSearch", hooks, WIDER_SEARCH_BUDGET, WIDER_ANGULAR_SPEED),
            ReturnToBase("ReturnToBase", hooks),
        ],
    )
    # memory=False keeps the whole tree reactive: it re-ticks from the root each
    # cycle, so recovery can pre-empt the main branch the instant it fails.
    return py_trees.composites.Selector(name="FetchOrRecover", memory=False, children=[main, recovery])


class FetchTreeNode(Node):
    def __init__(self) -> None:
        super().__init__("fetch_bt")

        self.hooks = RobotHooks(self)

        # Shared detection state, written here from perception and read by the leaves.
        self.perception = py_trees.blackboard.Client(name="Perception")
        self.perception.register_key("target_available", access=py_trees.common.Access.WRITE)
        self.perception.register_key("target_pose", access=py_trees.common.Access.WRITE)
        self.perception.target_available = False
        self.perception.target_pose = PoseStamped()

        self.tree = build_tree(self.hooks)
        self.tree.setup_with_descendants()

        self.create_subscription(Detection2DArray, "detections", self._on_detections, 10)

        self.get_logger().info("waiting for navigate_to_pose action server")
        self.hooks._nav_client.wait_for_server()
        self.get_logger().info("Nav2 action server available; ticking fetch tree")

        self._last_status: Optional[py_trees.common.Status] = None
        self.create_timer(TICK_PERIOD, self._tick)

    def _on_detections(self, msg: Detection2DArray) -> None:
        """Publish the most confident detection to the blackboard for the leaves."""
        for detection in msg.detections:
            score = detection.results[0].hypothesis.score if detection.results else 0.0
            if score >= CONFIDENCE_THRESHOLD:
                pose = PoseStamped()
                pose.header.frame_id = "map"  # STUB: transform detection into map frame
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose = detection.results[0].pose.pose
                self.perception.target_pose = pose
                self.perception.target_available = True
                return

    def _tick(self) -> None:
        self.tree.tick_once()
        if self.tree.status != self._last_status:
            self.get_logger().info(f"tree status: {self.tree.status.name}")
            self._last_status = self.tree.status


def main() -> None:
    rclpy.init()
    node = FetchTreeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("fetch tree stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
