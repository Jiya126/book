#!/usr/bin/env python3
"""Chapter 12 patrol-and-react behavior as a four-state finite state machine.

A single rclpy node runs a timer-driven decision loop over the states PATROL,
APPROACH, REPORT, and RESUME. The robot patrols a fixed waypoint loop via Nav2
until the object detector reports a confident detection, then approaches the
object, reports it, and resumes the interrupted patrol leg. The Nav2
`NavigateToPose` action client is driven non-blockingly: a goal is sent once on
entry to a navigating state and its status is polled each cycle, so the loop
never freezes and can cancel in-flight goals on a transition.

Usage:
    python3 patrol_react_fsm.py --ros-args -p use_sim_time:=true
"""

from enum import Enum, auto
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from vision_msgs.msg import Detection2D, Detection2DArray

# (x, y) waypoints in the map frame; adjust to your environment (see patrol.py).
WAYPOINTS = [
    (2.0, 1.0),
    (2.0, -1.5),
    (-1.0, -1.5),
    (-1.0, 1.0),
]

# Only detections at or above this score are treated as an "object of interest".
CONFIDENCE_THRESHOLD = 0.6

# How long the robot pauses in REPORT before resuming its patrol.
REPORT_SECONDS = 3.0

# Decision-loop period; the machine re-evaluates its situation at 10 Hz.
LOOP_PERIOD = 0.1


class State(Enum):
    PATROL = auto()
    APPROACH = auto()
    REPORT = auto()
    RESUME = auto()


class NavState(Enum):
    """Lifecycle of the current NavigateToPose goal, updated by action callbacks."""

    IDLE = auto()      # no goal outstanding
    PENDING = auto()   # goal sent, awaiting acceptance
    ACTIVE = auto()    # accepted and executing
    SUCCEEDED = auto()
    FAILED = auto()
    CANCELED = auto()


class PatrolReactFSM(Node):
    def __init__(self) -> None:
        super().__init__("patrol_react_fsm")

        self.state = State.PATROL
        self.wp_index = 0
        # Waypoint we were travelling to when interrupted, restored in RESUME.
        self.interrupted_wp_index = 0
        self.report_deadline = self.get_clock().now()

        self.waypoints = [self._make_pose(x, y) for x, y in WAYPOINTS]

        # Latest confident detection, set by the subscription and cleared on use.
        self.latest_detection: Optional[Detection2D] = None

        # Non-blocking Nav2 goal tracking. The generation counter lets stale
        # callbacks from a cancelled goal be ignored (see _send_nav_goal).
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._nav_state = NavState.IDLE
        self._nav_gen = 0
        self._goal_handle = None

        self.create_subscription(Detection2DArray, "detections", self._on_detections, 10)
        self.create_timer(LOOP_PERIOD, self.step)

        self.get_logger().info("waiting for navigate_to_pose action server")
        self._nav_client.wait_for_server()
        self.get_logger().info("Nav2 action server available; starting in PATROL")

    # --- perception -------------------------------------------------------

    def _on_detections(self, msg: Detection2DArray) -> None:
        """Keep the single most confident detection above the guard threshold."""
        best: Optional[Detection2D] = None
        best_score = CONFIDENCE_THRESHOLD
        for detection in msg.detections:
            score = self._detection_score(detection)
            if score >= best_score:
                best, best_score = detection, score
        if best is not None:
            self.latest_detection = best

    @staticmethod
    def _detection_score(detection: Detection2D) -> float:
        return detection.results[0].hypothesis.score if detection.results else 0.0

    def _detection_goal_pose(self, detection: Detection2D) -> PoseStamped:
        """Map-frame goal pose for an approach, derived from a detection.

        The perception pipeline of Part III is assumed to publish the object's
        pose in the detection result; here we take it directly as the goal. A
        real deployment would transform the detection into the map frame and add
        a standoff offset so the robot stops in front of the object rather than
        on top of it.
        """
        object_pose = detection.results[0].pose.pose
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = object_pose.position.x
        goal.pose.position.y = object_pose.position.y
        goal.pose.orientation = object_pose.orientation
        return goal

    # --- Nav2 action (non-blocking) --------------------------------------

    def _send_nav_goal(self, pose: PoseStamped) -> None:
        """Send a NavigateToPose goal and return immediately.

        Acceptance and the final result are handled in callbacks that update
        `_nav_state`. Bumping `_nav_gen` on every send (and cancel) invalidates
        callbacks belonging to a goal we have already abandoned.
        """
        self._nav_gen += 1
        gen = self._nav_gen
        self._nav_state = NavState.PENDING
        self._goal_handle = None

        goal = NavigateToPose.Goal()
        goal.pose = pose
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, gen))

    def _on_goal_response(self, future, gen: int) -> None:
        if gen != self._nav_gen:
            return
        handle = future.result()
        if not handle.accepted:
            self._nav_state = NavState.FAILED
            return
        self._goal_handle = handle
        self._nav_state = NavState.ACTIVE
        handle.get_result_async().add_done_callback(
            lambda f: self._on_nav_result(f, gen)
        )

    def _on_nav_result(self, future, gen: int) -> None:
        if gen != self._nav_gen:
            return
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._nav_state = NavState.SUCCEEDED
        elif status == GoalStatus.STATUS_CANCELED:
            self._nav_state = NavState.CANCELED
        else:
            self._nav_state = NavState.FAILED

    def _cancel_nav(self) -> None:
        """Cancel any outstanding goal and drop its callbacks."""
        if self._goal_handle is not None and self._nav_state in (
            NavState.PENDING,
            NavState.ACTIVE,
        ):
            self._goal_handle.cancel_goal_async()
        self._nav_gen += 1
        self._nav_state = NavState.IDLE
        self._goal_handle = None

    def _go_to_waypoint(self, index: int) -> None:
        self._send_nav_goal(self.waypoints[index])

    # --- decision loop ----------------------------------------------------

    def step(self) -> None:
        if self.state is State.PATROL:
            self._step_patrol()
        elif self.state is State.APPROACH:
            self._step_approach()
        elif self.state is State.REPORT:
            self._step_report()
        elif self.state is State.RESUME:
            self._step_resume()

    def _step_patrol(self) -> None:
        # Keep the waypoint loop turning: send the current leg, advance on
        # arrival, retry on failure.
        if self._nav_state in (NavState.IDLE, NavState.FAILED, NavState.CANCELED):
            self._go_to_waypoint(self.wp_index)
        elif self._nav_state is NavState.SUCCEEDED:
            self.wp_index = (self.wp_index + 1) % len(self.waypoints)
            self._go_to_waypoint(self.wp_index)

        # Event: a confident detection interrupts the patrol.
        if self.latest_detection is not None:
            self.interrupted_wp_index = self.wp_index
            self._enter_approach(self.latest_detection)

    def _step_approach(self) -> None:
        if self._nav_state is NavState.SUCCEEDED:
            self._enter_report()
        elif self._nav_state in (NavState.FAILED, NavState.CANCELED, NavState.IDLE):
            # Target lost or unreachable: fall back to patrolling.
            self._transition_to(State.PATROL)

    def _step_report(self) -> None:
        if self.get_clock().now() >= self.report_deadline:
            self._enter_resume()

    def _step_resume(self) -> None:
        if self._nav_state is NavState.SUCCEEDED:
            # Back at the interrupted leg; hand control to PATROL, which will
            # advance to the next waypoint on this same (SUCCEEDED) status.
            self.wp_index = self.interrupted_wp_index
            self._transition_to(State.PATROL)
        elif self._nav_state in (NavState.FAILED, NavState.CANCELED, NavState.IDLE):
            self._transition_to(State.PATROL)

    # --- transitions ------------------------------------------------------

    def _transition_to(self, new_state: State) -> None:
        self.get_logger().info(f"{self.state.name} -> {new_state.name}")
        self.state = new_state

    def _enter_approach(self, detection: Detection2D) -> None:
        goal = self._detection_goal_pose(detection)
        self.latest_detection = None
        self._cancel_nav()  # drop the patrol goal before sending the approach goal
        self._transition_to(State.APPROACH)
        self.get_logger().info(
            f"approaching detection at ({goal.pose.position.x:.2f}, "
            f"{goal.pose.position.y:.2f})"
        )
        self._send_nav_goal(goal)

    def _enter_report(self) -> None:
        self._transition_to(State.REPORT)
        self.report_deadline = self.get_clock().now() + Duration(seconds=REPORT_SECONDS)
        self.get_logger().info("reached object; reporting detection")

    def _enter_resume(self) -> None:
        self._transition_to(State.RESUME)
        self.get_logger().info(f"resuming patrol toward waypoint {self.interrupted_wp_index}")
        self._go_to_waypoint(self.interrupted_wp_index)

    # --- helpers ----------------------------------------------------------

    def _make_pose(self, x: float, y: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0
        return pose


def main() -> None:
    rclpy.init()
    node = PatrolReactFSM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("patrol-react stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
