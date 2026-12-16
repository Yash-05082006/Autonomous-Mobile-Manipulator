#!/usr/bin/env python3
"""OpenCV HSV + RGB-D depth node for 3D teal cargo box detection."""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
import tf2_ros
from tf2_geometry_msgs import do_transform_pose_stamped


class BoxDetectorNode(Node):
    def __init__(self):
        super().__init__('box_detector')
        self.declare_parameter('hsv_lower', [78, 90, 60])
        self.declare_parameter('hsv_upper', [102, 255, 255])
        self.declare_parameter('min_contour_area', 150.0)
        self.declare_parameter('min_depth_m', 0.15)
        self.declare_parameter('max_depth_m', 3.00)
        self.declare_parameter('box_depth_offset_m', 0.025)
        self.declare_parameter('target_frame', 'base_footprint')

        self.bridge = CvBridge()
        self.latest_rgb = None
        self.latest_depth = None
        self.cam_info = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Image, '/camera/image_raw', self._rgb_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self._depth_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data)

        self.pose_pub = self.create_publisher(PoseStamped, '/detected_box_pose', 10)
        self.det_pub = self.create_publisher(Bool, '/box_detected', 10)
        self.kernel = np.ones((3, 3), np.uint8)

    def _info_cb(self, msg: CameraInfo):
        self.cam_info = msg

    def _depth_cb(self, msg: Image):
        self.latest_depth = msg

    def _rgb_cb(self, msg: Image):
        self.latest_rgb = msg
        self._process()

    def _publish_status(self, detected: bool):
        b = Bool()
        b.data = detected
        self.det_pub.publish(b)

    def _process(self):
        if self.latest_rgb is None or self.latest_depth is None or self.cam_info is None:
            return

        bgr = self.bridge.imgmsg_to_cv2(self.latest_rgb, desired_encoding='bgr8')
        depth = self.bridge.imgmsg_to_cv2(self.latest_depth, desired_encoding='passthrough')

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        lower = np.array(self.get_parameter('hsv_lower').value, dtype=np.uint8)
        upper = np.array(self.get_parameter('hsv_upper').value, dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = float(self.get_parameter('min_contour_area').value)
        valid_contours = [c for c in contours if cv2.contourArea(c) >= min_area]
        if not valid_contours:
            self._publish_status(False)
            return

        best = max(valid_contours, key=cv2.contourArea)
        m = cv2.moments(best)
        if m['m00'] <= 0.0:
            self._publish_status(False)
            return
        u = m['m10'] / m['m00']
        v = m['m01'] / m['m00']

        # Sample median valid depth inside the contour mask to reject edge noise
        contour_mask = np.zeros(mask.shape, dtype=np.uint8)
        cv2.drawContours(contour_mask, [best], -1, 255, thickness=-1)
        depths = depth[contour_mask > 0]
        min_d = float(self.get_parameter('min_depth_m').value)
        max_d = float(self.get_parameter('max_depth_m').value)
        valid_d = depths[np.isfinite(depths) & (depths >= min_d) & (depths <= max_d)]
        if len(valid_d) < 10:
            self._publish_status(False)
            return

        z_cam = float(np.median(valid_d)) + float(self.get_parameter('box_depth_offset_m').value)
        fx = self.cam_info.k[0]
        fy = self.cam_info.k[4]
        cx = self.cam_info.k[2]
        cy = self.cam_info.k[5]
        if fx <= 0.0 or fy <= 0.0:
            self._publish_status(False)
            return

        x_cam = (u - cx) * z_cam / fx
        y_cam = (v - cy) * z_cam / fy

        cam_pose = PoseStamped()
        cam_pose.header = self.latest_rgb.header
        cam_pose.pose.position.x = x_cam
        cam_pose.pose.position.y = y_cam
        cam_pose.pose.position.z = z_cam
        cam_pose.pose.orientation.w = 1.0

        target_frame = self.get_parameter('target_frame').value
        try:
            tf = self.tf_buffer.lookup_transform(
                target_frame,
                cam_pose.header.frame_id,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2),
            )
            base_pose = do_transform_pose_stamped(cam_pose, tf)
            self.pose_pub.publish(base_pose)
            self._publish_status(True)
        except Exception as exc:
            self.get_logger().warn(f'TF transform failed: {exc}', throttle_duration_sec=2.0)
            self._publish_status(False)


def main():
    rclpy.init()
    node = BoxDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
