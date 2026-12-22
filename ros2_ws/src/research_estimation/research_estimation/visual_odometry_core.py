"""Metric RGB-D visual motion estimation and rigid-pose integration."""
import math

import cv2
import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def transform_from_pnp(rotation_vector, translation_vector):
    rotation, _ = cv2.Rodrigues(np.asarray(rotation_vector, dtype=float))
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation
    transform[:3, 3] = np.asarray(translation_vector, dtype=float).reshape(3)
    return transform


def base_camera_transform():
    """T_base_camera for the camera extrinsics defined in the rover Xacro."""
    roll = -math.pi / 2.0
    yaw = -math.pi / 2.0
    rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)],
                   [0, math.sin(roll), math.cos(roll)]], dtype=float)
    rz = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                   [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]], dtype=float)
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rz @ rx
    transform[:3, 3] = [0.11, 0.0, 0.07]
    return transform


def estimate_pnp(previous_points, current_points, previous_depth, camera_matrix,
                 min_correspondences=8, min_depth=0.15, max_depth=15.0):
    """Estimate metric camera motion from tracked RGB pixels and prior depth.

    Returns R,t mapping previous-camera 3D points into current-camera
    coordinates, plus inlier and reprojection diagnostics.
    """
    depth = np.asarray(previous_depth)
    k = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
    object_points, image_points = [], []
    height, width = depth.shape[:2]
    for (u0, v0), (u1, v1) in zip(previous_points, current_points):
        x, y = int(round(u0)), int(round(v0))
        if x < 0 or y < 0 or x >= width or y >= height:
            continue
        z = float(depth[y, x])
        if not math.isfinite(z) or z < min_depth or z > max_depth:
            continue
        object_points.append([(u0 - k[0, 2]) * z / k[0, 0],
                              (v0 - k[1, 2]) * z / k[1, 1], z])
        image_points.append([u1, v1])
    if len(object_points) < min_correspondences:
        return None
    obj = np.asarray(object_points, dtype=np.float32)
    img = np.asarray(image_points, dtype=np.float32)
    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        obj, img, k, None, iterationsCount=100, reprojectionError=2.0,
        confidence=0.995, flags=cv2.SOLVEPNP_ITERATIVE)
    if not success or inliers is None or len(inliers) < min_correspondences:
        return None
    inlier_ids = inliers.reshape(-1)
    projected, _ = cv2.projectPoints(obj[inlier_ids], rvec, tvec, k, None)
    residual = projected.reshape(-1, 2) - img[inlier_ids]
    reprojection_rmse = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
    rotation, _ = cv2.Rodrigues(rvec)
    return {
        'rotation_prev_to_current': rotation,
        'translation_prev_to_current_m': tvec.reshape(3),
        'inliers': int(len(inlier_ids)),
        'depth_correspondences': int(len(object_points)),
        'reprojection_rmse_px': reprojection_rmse,
    }


class VisualOdometryCore:
    def __init__(self):
        self.T_base_camera = base_camera_transform()
        self.T_world_camera = self.T_base_camera.copy()
        self.T_world_base = np.eye(4, dtype=float)
        self.last_time = None

    def update(self, motion, stamp_seconds):
        """Integrate one PnP result and return base pose and body twist."""
        T_current_previous = np.eye(4, dtype=float)
        T_current_previous[:3, :3] = motion['rotation_prev_to_current']
        T_current_previous[:3, 3] = motion['translation_prev_to_current_m']
        previous_base = self.T_world_base.copy()
        self.T_world_camera = self.T_world_camera @ np.linalg.inv(T_current_previous)
        self.T_world_base = self.T_world_camera @ np.linalg.inv(self.T_base_camera)
        yaw = math.atan2(self.T_world_base[1, 0], self.T_world_base[0, 0])
        previous_yaw = math.atan2(previous_base[1, 0], previous_base[0, 0])
        dt = None if self.last_time is None else stamp_seconds - self.last_time
        vx = wz = 0.0
        if dt is not None and dt > 0.0:
            dx = self.T_world_base[0, 3] - previous_base[0, 3]
            dy = self.T_world_base[1, 3] - previous_base[1, 3]
            vx = (dx * math.cos(yaw) + dy * math.sin(yaw)) / dt
            wz = wrap(yaw - previous_yaw) / dt
        self.last_time = stamp_seconds
        return {
            'x': float(self.T_world_base[0, 3]),
            'y': float(self.T_world_base[1, 3]),
            'yaw': yaw, 'linear_speed': vx, 'yaw_rate': wz,
            'dt': dt,
        }
