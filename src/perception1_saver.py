#!/usr/bin/env python3
"""ROS 2 Humble RGB dataset collection node (Perception 1).

Subscribes to the rover's onboard camera stream (/camera/image_raw or
/camera/image) using Best-Effort sensor QoS and saves every 10th frame as a
timestamped PNG into ~/datasets/cave_artifacts/rgb for offline dataset
curation and detector development.
"""

from pathlib import Path
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


class Perception1Saver(Node):
    """Saves periodic RGB frames from the simulated Martian cave rover."""

    def __init__(self):
        super().__init__("perception1_saver")
        self.bridge = CvBridge()

        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        # Subscribe to both common Gazebo camera topics
        self.sub_raw = self.create_subscription(
            Image, "/camera/image_raw", self.image_callback, sensor_qos
        )
        self.sub_img = self.create_subscription(
            Image, "/camera/image", self.image_callback, sensor_qos
        )

        self.out_dir = Path.home() / "datasets" / "cave_artifacts" / "rgb"
        self.out_dir.mkdir(parents=True, exist_ok=True)

        self.frame_count = 0
        self.save_every = 10  # Save every 10th incoming frame
        self.get_logger().info(f"Perception 1: saving RGB frames to {self.out_dir}")

    def image_callback(self, msg: Image):
        """Convert incoming ROS Image to OpenCV BGR and write every Nth frame."""
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            img = self.bridge.imgmsg_to_cv2(msg)

        self.frame_count += 1
        if self.frame_count % self.save_every == 0:
            fname = f"{self.get_clock().now().nanoseconds}.png"
            cv2.imwrite(str(self.out_dir / fname), img)
            self.get_logger().info(f"Saved {fname}")


def main(args=None):
    rclpy.init(args=args)
    node = Perception1Saver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
