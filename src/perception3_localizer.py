#!/usr/bin/env python3
"""ROS 2 Humble RGB-D 3D artefact localisation node (Perception 3).

Combines HSV colour segmentation on /camera/image_raw with aligned 32FC1 metric
depth maps on /camera/depth/image and pinhole intrinsics from /camera/camera_info
to project detected artefacts into 3D Cartesian coordinates (X, Y, Z) relative to
the rover. Publishes:
  - /artifact_poses         (geometry_msgs/PoseArray)
  - /artifact_detections_p3 (sensor_msgs/Image with distance overlays)
  - /artifact_markers       (visualization_msgs/MarkerArray for RViz)
"""

from typing import List, Optional, Tuple
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray


MIN_CONTOUR_AREA = 500
MIN_VALID_DEPTH_M = 0.25
MAX_VALID_DEPTH_M = 15.0


class Perception3Localizer(Node):
    """Performs HSV artefact detection and RGB-D 3D pinhole localisation."""

    def __init__(self):
        super().__init__("perception3_localizer")
        self.bridge = CvBridge()

        self.depth_img: Optional[np.ndarray] = None
        # Default pinhole intrinsics (overwritten automatically by /camera/camera_info)
        self.fx = 554.25
        self.fy = 554.25
        self.cx = 320.0
        self.cy = 240.0

        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self.sub_rgb = self.create_subscription(
            Image, "/camera/image_raw", self.rgb_callback, sensor_qos
        )
        self.sub_depth = self.create_subscription(
            Image, "/camera/depth/image", self.depth_callback, sensor_qos
        )
        self.sub_info = self.create_subscription(
            CameraInfo, "/camera/camera_info", self.camera_info_callback, sensor_qos
        )

        self.pose_pub = self.create_publisher(PoseArray, "/artifact_poses", 10)
        self.img_pub = self.create_publisher(Image, "/artifact_detections_p3", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/artifact_markers", 10)

        self.get_logger().info("Perception 3: RGB-D 3D artefact localiser started.")

    def camera_info_callback(self, msg: CameraInfo):
        """Update pinhole focal lengths and optical centre from CameraInfo."""
        if len(msg.k) >= 6 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])
            self.fy = float(msg.k[4])
            self.cy = float(msg.k[5])

    def depth_callback(self, msg: Image):
        """Cache latest 32FC1 metric depth frame."""
        try:
            self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")
        except Exception as exc:
            self.get_logger().warn(f"Depth conversion failed: {exc}")

    def rgb_callback(self, msg: Image):
        """Detect artefacts, estimate metric depth, and publish 3D poses & markers."""
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"RGB conversion failed: {exc}")
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Dual-range red mask + blue, green, white masks
        blue_mask = cv2.inRange(hsv, (100, 150, 50), (140, 255, 255))
        green_mask = cv2.inRange(hsv, (40, 70, 80), (80, 255, 255))
        white_mask = cv2.inRange(hsv, (0, 0, 180), (180, 50, 255))
        red1 = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
        red2 = cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
        red_mask = cv2.bitwise_or(red1, red2)

        classes: List[Tuple[str, np.ndarray, Tuple[int, int, int]]] = [
            ("blue",  blue_mask,  (255, 0,   0)),
            ("green", green_mask, (0,   255, 0)),
            ("white", white_mask, (255, 255, 255)),
            ("red",   red_mask,   (0,   0,   255)),
        ]

        pose_array = PoseArray()
        pose_array.header.stamp = msg.header.stamp
        pose_array.header.frame_id = "base_link"

        marker_array = MarkerArray()
        marker_id = 0

        for label, mask, bgr in classes:
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            for cnt in contours:
                if cv2.contourArea(cnt) <= MIN_CONTOUR_AREA:
                    continue

                x, y, w, h = cv2.boundingRect(cnt)
                u = x + w / 2.0
                v = y + h / 2.0

                depth_m = self._estimate_region_depth(mask, x, y, w, h)
                if depth_m is None:
                    cv2.rectangle(frame, (x, y), (x + w, y + h), bgr, 2)
                    cv2.putText(
                        frame, label, (x, max(y - 5, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2,
                    )
                    continue

                # Pinhole projection (camera optical -> robot base_link convention: X forward, Y left, Z up)
                x_cam = (u - self.cx) * depth_m / self.fx
                y_cam = (v - self.cy) * depth_m / self.fy
                x_robot = depth_m
                y_robot = -x_cam
                z_robot = -y_cam

                pose = Pose()
                pose.position.x = float(x_robot)
                pose.position.y = float(y_robot)
                pose.position.z = float(z_robot)
                pose.orientation.w = 1.0
                pose_array.poses.append(pose)

                marker = self._make_marker(
                    marker_id, msg.header.stamp, pose, label, bgr
                )
                marker_array.markers.append(marker)
                marker_id += 1

                overlay = f"{label} {depth_m:.2f}m"
                cv2.rectangle(frame, (x, y), (x + w, y + h), bgr, 2)
                cv2.putText(
                    frame, overlay, (x, max(y - 5, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2,
                )

        if pose_array.poses:
            self.pose_pub.publish(pose_array)
        if marker_array.markers:
            self.marker_pub.publish(marker_array)

        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out_msg.header = msg.header
        self.img_pub.publish(out_msg)

    def _estimate_region_depth(
        self, mask: np.ndarray, x: int, y: int, w: int, h: int
    ) -> Optional[float]:
        """Compute mean valid metric depth inside the segmented artefact mask."""
        if self.depth_img is None:
            return None

        dh, dw = self.depth_img.shape[:2]
        x1, y1 = max(0, x), max(0, y)
        x2, y2 = min(dw, x + w), min(dh, y + h)
        if x2 <= x1 or y2 <= y1:
            return None

        depth_roi = self.depth_img[y1:y2, x1:x2]
        mask_roi = mask[y1:y2, x1:x2] > 0
        vals = depth_roi[mask_roi]
        valid = vals[
            np.isfinite(vals) & (vals >= MIN_VALID_DEPTH_M) & (vals <= MAX_VALID_DEPTH_M)
        ]
        if valid.size == 0:
            return None
        return float(np.mean(valid))

    @staticmethod
    def _make_marker(
        marker_id: int, stamp, pose: Pose, label: str, bgr: Tuple[int, int, int]
    ) -> Marker:
        """Build an RViz sphere marker coloured by detected artefact class."""
        m = Marker()
        m.header.frame_id = "base_link"
        m.header.stamp = stamp
        m.ns = f"artifact_{label}"
        m.id = marker_id
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose = pose
        m.scale.x = 0.4
        m.scale.y = 0.4
        m.scale.z = 0.4
        m.color.r = bgr[2] / 255.0
        m.color.g = bgr[1] / 255.0
        m.color.b = bgr[0] / 255.0
        m.color.a = 0.9
        return m


def main(args=None):
    rclpy.init(args=args)
    node = Perception3Localizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
