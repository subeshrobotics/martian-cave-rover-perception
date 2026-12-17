#!/usr/bin/env python3
"""ROS 2 Humble HSV colour-based cave artefact detector (Perception 2).

Subscribes to /camera/image_raw, segments cave artefacts in HSV colour space
(blue, green, white, and red), filters contours by minimum pixel area (> 500),
draws labelled bounding boxes, and publishes annotated frames to
/artifact_detections for RViz / image_view visual inspection.
"""

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


# HSV threshold ranges: (label, lower_hsv, upper_hsv)
COLOUR_THRESHOLDS = [
    ("blue",  (100, 150, 50), (130, 255, 255)),
    ("green", (40,  70,  70), (80,  255, 255)),
    ("white", (0,   0,  200), (180,  40, 255)),
    ("red",   (0,  120,  70), (10,  255, 255)),
]
MIN_CONTOUR_AREA = 500


class Perception2Detector(Node):
    """Detects colour-coded Martian cave artefacts from RGB camera frames."""

    def __init__(self):
        super().__init__("perception2_detector")
        self.bridge = CvBridge()

        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self.sub = self.create_subscription(
            Image, "/camera/image_raw", self.image_callback, sensor_qos
        )
        self.pub = self.create_publisher(Image, "/artifact_detections", 10)
        self.get_logger().info("Perception 2: HSV artefact detector started.")

    def image_callback(self, msg: Image):
        """Segment artefacts in HSV space and publish annotated debug frame."""
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Image conversion failed: {exc}")
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        for label, low, high in COLOUR_THRESHOLDS:
            mask = cv2.inRange(hsv, np.array(low), np.array(high))
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            for cnt in contours:
                if cv2.contourArea(cnt) > MIN_CONTOUR_AREA:
                    x, y, w, h = cv2.boundingRect(cnt)
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.putText(
                        frame,
                        label,
                        (x, max(y - 5, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0),
                        2,
                    )

        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out_msg.header = msg.header
        self.pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Perception2Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
