#!/usr/bin/env python3
"""Chapter 8 — YOLO object detector node.

Subscribes to a camera feed, runs a pretrained YOLO model (via ultralytics) on
each frame, filters detections by a confidence threshold, and publishes a
vision_msgs/Detection2DArray on /detections. The output copies the incoming
image header so every detection carries the correct timestamp and frame_id. An
annotated debug image (boxes, labels, confidences) is published on
/detections/image for live viewing in RViz or rqt_image_view.

Parameters:
    model : ultralytics model name or path (default yolov8n.pt; downloaded on
            first use if not present locally)
    confidence : minimum detection confidence to keep, in [0, 1] (default 0.5)
    image_topic : input camera topic (default /camera/image_raw)

Usage:
    python3 detector_node.py --ros-args -p use_sim_time:=true -p model:=yolov8n.pt

Dependencies: rclpy, cv_bridge, opencv-python, numpy, ultralytics, vision_msgs.
"""

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from ultralytics import YOLO
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)


class DetectorNode(Node):
    """Runs a pretrained YOLO model on each frame and publishes detections."""

    def __init__(self) -> None:
        super().__init__("detector_node")
        self.declare_parameter("model", "yolov8n.pt")
        self.declare_parameter("confidence", 0.5)
        self.declare_parameter("image_topic", "/camera/image_raw")

        model_name = self.get_parameter("model").value
        self.model = YOLO(model_name)  # downloads weights on first use if needed
        self.bridge = CvBridge()

        image_topic = self.get_parameter("image_topic").value
        self.create_subscription(Image, image_topic, self.on_image, 10)
        self.det_pub = self.create_publisher(Detection2DArray, "/detections", 10)
        self.debug_pub = self.create_publisher(Image, "/detections/image", 10)
        self.get_logger().info(
            f"detector_node started with {model_name}; subscribing to {image_topic}"
        )

    def on_image(self, msg: Image) -> None:
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        conf = float(self.get_parameter("confidence").value)
        result = self.model.predict(frame, conf=conf, verbose=False)[0]

        detections = Detection2DArray()
        detections.header = msg.header  # correct stamp + frame for every detection
        for box in result.boxes:
            detections.detections.append(self.to_detection(box, result.names, msg.header))
        self.det_pub.publish(detections)

        annotated = result.plot()  # BGR image with boxes, labels, confidences drawn
        debug_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)

    def to_detection(self, box, names: dict, header) -> Detection2D:
        det = Detection2D()
        det.header = header

        cx, cy, w, h = box.xywh[0].tolist()  # center x/y, width, height in pixels
        det.bbox = BoundingBox2D()
        det.bbox.center.position.x = cx
        det.bbox.center.position.y = cy
        det.bbox.size_x = w
        det.bbox.size_y = h

        hypothesis = ObjectHypothesisWithPose()
        class_id = int(box.cls[0])
        hypothesis.hypothesis.class_id = names.get(class_id, str(class_id))
        hypothesis.hypothesis.score = float(box.conf[0])
        det.results.append(hypothesis)
        return det


def main() -> None:
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
