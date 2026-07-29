#!/usr/bin/env python3
"""Chapter 7 — color/line perception node for the follower pipeline.

Subscribes to a camera feed, segments a target by HSV color, and publishes the
horizontal offset of the target's centroid from the image center, normalized to
[-1, 1], on /target/x_error. A sentinel of 2.0 means the target was not found.
An annotated debug image is published on /target/debug_image for inspection in
RViz. Set crop_fraction < 1.0 to look only at the lower portion of the frame,
which turns the same node into a line follower.

Parameters:
    hue_lower, sat_lower, val_lower : lower HSV mask bound (default a red-ish target)
    hue_upper, sat_upper, val_upper : upper HSV mask bound
    crop_fraction : fraction of the frame height to keep, measured from the bottom
                    (1.0 = whole frame; 0.4 = lower 40%, for line following)
    image_topic : input camera topic (default /camera/image_raw)

Usage:
    python3 perception_node.py --ros-args -p use_sim_time:=true

Dependencies: rclpy, cv_bridge, opencv-python, numpy.
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

TARGET_LOST = 2.0  # sentinel published on /target/x_error when no target is found


class PerceptionNode(Node):
    """Segments a colored target and publishes its normalized horizontal error."""

    def __init__(self) -> None:
        super().__init__("perception_node")

        # HSV mask bounds; defaults pick out a saturated red target. In OpenCV
        # hue runs 0-179, saturation and value 0-255.
        self.declare_parameter("hue_lower", 0)
        self.declare_parameter("sat_lower", 120)
        self.declare_parameter("val_lower", 70)
        self.declare_parameter("hue_upper", 10)
        self.declare_parameter("sat_upper", 255)
        self.declare_parameter("val_upper", 255)
        self.declare_parameter("crop_fraction", 1.0)
        self.declare_parameter("image_topic", "/camera/image_raw")

        self.bridge = CvBridge()
        image_topic = self.get_parameter("image_topic").value
        self.create_subscription(Image, image_topic, self.on_image, 10)
        self.error_pub = self.create_publisher(Float32, "/target/x_error", 10)
        self.debug_pub = self.create_publisher(Image, "/target/debug_image", 10)
        self.get_logger().info(f"perception_node started; subscribing to {image_topic}")

    def hsv_bounds(self) -> tuple[np.ndarray, np.ndarray]:
        lower = np.array(
            [
                self.get_parameter("hue_lower").value,
                self.get_parameter("sat_lower").value,
                self.get_parameter("val_lower").value,
            ]
        )
        upper = np.array(
            [
                self.get_parameter("hue_upper").value,
                self.get_parameter("sat_upper").value,
                self.get_parameter("val_upper").value,
            ]
        )
        return lower, upper

    def on_image(self, msg: Image) -> None:
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        error, debug = self.process(frame)

        out = Float32()
        out.data = error
        self.error_pub.publish(out)

        debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)

    def process(self, frame: np.ndarray) -> tuple[float, np.ndarray]:
        """Return the normalized horizontal error and an annotated debug frame."""
        height, width = frame.shape[:2]
        crop = float(self.get_parameter("crop_fraction").value)
        crop = min(max(crop, 0.05), 1.0)
        row0 = int(height * (1.0 - crop))  # top row of the region we analyze
        roi = frame[row0:, :]

        lower, upper = self.hsv_bounds()
        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, lower, upper)
        # Morphological opening removes speckle that survives thresholding.
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        debug = frame.copy()
        if row0 > 0:
            cv2.line(debug, (0, row0), (width, row0), (255, 255, 0), 1)

        if contours:
            largest = max(contours, key=cv2.contourArea)
            moments = cv2.moments(largest)
            if moments["m00"] > 0:
                cx = moments["m10"] / moments["m00"]
                cy = moments["m01"] / moments["m00"] + row0  # back to full-frame coords
                error = float((cx - width / 2) / (width / 2))  # error in [-1, 1]
                self.annotate(debug, largest, row0, int(cx), int(cy), error)
                return error, debug

        cv2.putText(
            debug, "target lost", (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2,
        )
        return TARGET_LOST, debug

    def annotate(
        self, debug: np.ndarray, contour: np.ndarray, row0: int,
        cx: int, cy: int, error: float,
    ) -> None:
        shifted = contour + np.array([0, row0])  # ROI contour into full-frame coords
        cv2.drawContours(debug, [shifted], -1, (0, 255, 0), 2)
        cv2.circle(debug, (cx, cy), 6, (0, 0, 255), -1)
        cv2.putText(
            debug, f"e={error:+.2f}", (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2,
        )


def main() -> None:
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
