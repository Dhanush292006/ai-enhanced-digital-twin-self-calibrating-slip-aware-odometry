"""Metric RGB-D visual odometry using ORB matches and depth-backed PnP."""
import json
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64MultiArray, String

from .common import set_yaw
from .visual_odometry_core import VisualOdometryCore, estimate_pnp


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class VisualOdometry(Node):
    def __init__(self):
        super().__init__('visual_odometry')
        self.declare_parameter('max_depth_m', 15.0)
        self.declare_parameter('min_inliers', 12)
        self.declare_parameter('sync_tolerance_sec', 0.06)
        self.declare_parameter('max_motion_speed_mps', 1.0)
        self.declare_parameter('max_rotation_rate_radps', 2.5)
        self.declare_parameter('translation_deadband_m', 0.002)
        self.declare_parameter('rotation_deadband_rad', 0.001)
        self.max_depth = float(self.get_parameter('max_depth_m').value)
        self.min_inliers = int(self.get_parameter('min_inliers').value)
        self.sync_tolerance = float(self.get_parameter('sync_tolerance_sec').value)
        self.max_motion_speed = float(self.get_parameter('max_motion_speed_mps').value)
        self.max_rotation_rate = float(self.get_parameter('max_rotation_rate_radps').value)
        self.translation_deadband = float(self.get_parameter('translation_deadband_m').value)
        self.rotation_deadband = float(self.get_parameter('rotation_deadband_rad').value)
        self.bridge = CvBridge()
        self.core = VisualOdometryCore()
        self.camera_matrix = None
        self.dist_coeffs = None
        self.depth_messages = deque(maxlen=10)
        self.last_depth_stamp = None
        self.previous_gray = None
        self.previous_depth = None
        self.previous_stamp = None
        self.orb = cv2.ORB_create(nfeatures=1200, scaleFactor=1.2, nlevels=8,
                                   edgeThreshold=19, fastThreshold=10)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        self.odom_pub = self.create_publisher(Odometry, '/odom/visual', 20)
        self.relative_pub = self.create_publisher(Float64MultiArray, '/visual/relative_motion', 20)
        self.status_pub = self.create_publisher(String, '/visual/status', 20)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 10)
        self.create_subscription(Image, '/camera/image', self.on_image, 10)

    def on_info(self, msg):
        self.camera_matrix = np.asarray(msg.k, dtype=float).reshape(3, 3)
        self.dist_coeffs = np.asarray(msg.d, dtype=float)

    def on_depth(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        if self.last_depth_stamp is None or stamp > self.last_depth_stamp:
            self.depth_messages.append((stamp, msg))
            self.last_depth_stamp = stamp

    def publish_status(self, **status):
        msg = String()
        msg.data = json.dumps(status, sort_keys=True, allow_nan=False)
        self.status_pub.publish(msg)

    def on_image(self, msg):
        if self.camera_matrix is None or not self.depth_messages:
            self.publish_status(success=False, reason='waiting_for_camera_info_or_depth')
            return
        rgb_stamp = stamp_seconds(msg.header.stamp)
        depth_stamp, depth_msg = min(
            self.depth_messages, key=lambda pair: (abs(rgb_stamp - pair[0]), pair[0]))
        if abs(rgb_stamp - depth_stamp) > self.sync_tolerance:
            self.publish_status(success=False, reason='rgb_depth_not_synchronized',
                                time_offset_sec=rgb_stamp-depth_stamp)
            return
        # Consume this depth frame and discard older ones so successive RGB
        # frames cannot silently reuse one depth image.
        while self.depth_messages and self.depth_messages[0][0] <= depth_stamp:
            self.depth_messages.popleft()
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except Exception as exc:
            self.publish_status(success=False, reason='image_decode_failed', detail=str(exc))
            return
        if depth.dtype == np.uint16:
            depth = depth.astype(np.float32) * 0.001
        else:
            depth = depth.astype(np.float32, copy=False)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        keypoints, descriptors = self.orb.detectAndCompute(gray, None)
        if descriptors is None or len(keypoints) < self.min_inliers:
            self.previous_gray, self.previous_depth = gray, depth.copy()
            self.previous_stamp = rgb_stamp
            self.publish_status(success=False, reason='insufficient_rgb_features',
                                keypoints=len(keypoints))
            return
        if self.previous_gray is None:
            self.previous_gray, self.previous_depth = gray, depth.copy()
            self.previous_stamp = rgb_stamp
            self.publish_status(success=False, reason='initialized', keypoints=len(keypoints))
            return
        prev_kp, prev_desc = self.orb.detectAndCompute(self.previous_gray, None)
        matches = self.matcher.knnMatch(prev_desc, descriptors, k=2) if prev_desc is not None else []
        good = [pair[0] for pair in matches if len(pair) == 2 and pair[0].distance < 0.75*pair[1].distance]
        previous_points = [prev_kp[m.queryIdx].pt for m in good]
        current_points = [keypoints[m.trainIdx].pt for m in good]
        motion = estimate_pnp(previous_points, current_points, self.previous_depth,
                              self.camera_matrix, min_correspondences=self.min_inliers,
                              max_depth=self.max_depth)
        if motion is None or motion['inliers'] < self.min_inliers:
            self.previous_gray, self.previous_depth = gray, depth.copy()
            self.previous_stamp = rgb_stamp
            self.publish_status(success=False, reason='insufficient_depth_pnp_inliers',
                                matches=len(good), min_inliers=self.min_inliers)
            return
        dt = rgb_stamp - self.previous_stamp
        rotation = motion['rotation_prev_to_current']
        cos_angle = max(-1.0, min(1.0, (float(np.trace(rotation)) - 1.0) / 2.0))
        rotation_angle = math.acos(cos_angle)
        translation_norm = float(np.linalg.norm(motion['translation_prev_to_current_m']))
        translation_rate = translation_norm / dt if dt > 0.0 else None
        rotation_rate = rotation_angle / dt if dt > 0.0 else None
        if (dt <= 0.0 or translation_rate > self.max_motion_speed
                or rotation_rate > self.max_rotation_rate):
            self.previous_gray, self.previous_depth = gray, depth.copy()
            self.previous_stamp = rgb_stamp
            self.publish_status(success=False, reason='motion_out_of_bounds',
                                matches=len(good), inliers=motion['inliers'],
                                translation_rate_mps=translation_rate,
                                rotation_rate_radps=rotation_rate)
            return
        if translation_norm < self.translation_deadband:
            motion['translation_prev_to_current_m'] = np.zeros(3, dtype=float)
        if rotation_angle < self.rotation_deadband:
            motion['rotation_prev_to_current'] = np.eye(3, dtype=float)
        pose = self.core.update(motion, rgb_stamp)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'visual_odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = pose['x']
        out.pose.pose.position.y = pose['y']
        set_yaw(out, pose['yaw'])
        out.twist.twist.linear.x = pose['linear_speed']
        out.twist.twist.angular.z = pose['yaw_rate']
        pose_cov = [0.0] * 36
        variance = min(0.25, max(1e-4, motion['reprojection_rmse_px']**2 / motion['inliers'] * 0.002))
        pose_cov[0] = pose_cov[7] = pose_cov[35] = variance
        pose_cov[14] = pose_cov[21] = pose_cov[28] = 1e6
        out.pose.covariance = pose_cov
        twist_cov = [0.0] * 36
        twist_cov[0] = twist_cov[35] = variance / max((pose['dt'] or 0.05)**2, 1e-4)
        twist_cov[7] = twist_cov[14] = twist_cov[21] = twist_cov[28] = 1e6
        out.twist.covariance = twist_cov
        self.odom_pub.publish(out)
        relative = Float64MultiArray()
        relative.data = [float(v) for v in motion['translation_prev_to_current_m']] + [
            float(math.atan2(motion['rotation_prev_to_current'][1, 0],
                             motion['rotation_prev_to_current'][0, 0])),
            float(len(good)), float(motion['inliers']), float(motion['reprojection_rmse_px'])]
        self.relative_pub.publish(relative)
        self.publish_status(success=True, reason='ok', metric_translation=True,
                            matches=len(good), depth_correspondences=motion['depth_correspondences'],
                            inliers=motion['inliers'],
                            reprojection_rmse_px=motion['reprojection_rmse_px'])
        self.previous_gray, self.previous_depth = gray, depth.copy()
        self.previous_stamp = rgb_stamp


def main(args=None):
    rclpy.init(args=args)
    node = VisualOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
