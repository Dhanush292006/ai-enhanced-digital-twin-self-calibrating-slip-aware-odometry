#!/usr/bin/env python3
"""Record synchronized ROS measurements and ground-truth-derived slip labels to CSV."""
import argparse
import csv
import json
import math
import os
import time
import uuid
from collections import deque
from datetime import datetime, timezone

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, Imu, JointState
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrapped(value):
    return math.atan2(math.sin(value), math.cos(value))


class TrajectoryRecorder(Node):
    def __init__(self, output_dir, name, duration, left_radius, right_radius,
                 separation, ground_condition, sync_tolerance, slip_floor, command_hold):
        super().__init__('trajectory_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.started_utc = datetime.now(timezone.utc).isoformat()
        self.experiment_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_' + uuid.uuid4().hex[:8]
        self.name = name
        self.duration = duration
        self.r_left, self.r_right = left_radius, right_radius
        self.separation = separation
        self.ground_condition = ground_condition
        self.sync_tolerance = sync_tolerance
        self.slip_floor = slip_floor
        self.command_hold = command_hold
        self.output_dir = os.path.abspath(os.path.expanduser(output_dir))
        os.makedirs(self.output_dir, exist_ok=True)
        self.csv_path = os.path.join(self.output_dir, self.experiment_id + '.csv')
        self.metadata_path = os.path.join(self.output_dir, self.experiment_id + '.json')
        self.fields = [
            'experiment_id', 'experiment_name', 'ground_condition', 'sim_time',
            'gt_x', 'gt_y', 'gt_yaw', 'gt_vx_body', 'gt_wz',
            'left_wheel_position_rad', 'right_wheel_position_rad',
            'left_wheel_radps', 'right_wheel_radps',
            'left_tread_mps', 'right_tread_mps', 'left_ground_mps', 'right_ground_mps',
            'left_slip_ratio', 'right_slip_ratio',
            'left_slip_ratio_bounded', 'right_slip_ratio_bounded',
            'left_slip_ratio_max_normalized', 'right_slip_ratio_max_normalized',
            'imu_ax', 'imu_ay', 'imu_az', 'imu_wx', 'imu_wy', 'imu_wz',
            'imu_qx', 'imu_qy', 'imu_qz', 'imu_qw',
            'command_vx', 'command_wz', 'camera_stamp', 'depth_camera_stamp',
            'twin_left_predicted_mps', 'twin_right_predicted_mps', 'twin_omega_wheel',
            'twin_imu_wz', 'twin_yaw_rate_residual', 'twin_confidence', 'twin_yaw_variance',
            'calibration_confidence', 'calibration_status_json', 'calibration_slip_suspected',
            'calibration_compensation_requested', 'calibration_sensor_reliable',
            'calibration_update_allowed', 'calibration_observation_rejected',
            'calibration_sufficient_excitation', 'calibration_residual_stable',
            'calibration_persistent_model_mismatch_suspected',
            'ekf_yaw_innovation_rad', 'ekf_yaw_innovation_rate_radps',
            'ekf_encoder_yaw_variance', 'ekf_gyro_bias_radps', 'ekf_bias_variance',
            'visual_status_json', 'visual_translation_prev_to_current_x_m',
            'visual_translation_prev_to_current_y_m', 'visual_translation_prev_to_current_z_m',
            'visual_relative_yaw_rad', 'visual_matches', 'visual_pnp_inliers',
            'visual_reprojection_rmse_px',
        ]
        for method in ('encoder', 'fused', 'ekf', 'visual', 'digital_twin'):
            self.fields.extend([f'odom_{method}_x', f'odom_{method}_y', f'odom_{method}_yaw'])
        self.file = open(self.csv_path, 'w', newline='', buffering=1)
        self.writer = csv.DictWriter(self.file, fieldnames=self.fields)
        self.writer.writeheader()
        self.buffers = {key: deque(maxlen=500) for key in (
            'joints', 'imu', 'command', 'camera', 'depth_camera', 'encoder', 'fused', 'ekf', 'digital_twin', 'twin_residual', 'calibration_confidence', 'calibration_decision', 'calibration_status', 'ekf_innovation', 'visual', 'visual_status', 'visual_relative')}
        self.previous_gt = None
        self.first_gt_time = None
        self.rows = 0
        self.finished = False
        self.create_subscription(TFMessage, '/ground_truth/tf', self.on_ground_truth, 100)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 100)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 100)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 100)
        self.create_subscription(Image, '/camera/image', self.on_camera, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth_camera, 10)
        from std_msgs.msg import Float64, Float64MultiArray, String
        self.create_subscription(Float64MultiArray, '/twin/prediction_residual', self.on_twin_residual, 100)
        self.create_subscription(Float64MultiArray, '/ekf/innovation', self.on_ekf_innovation, 50)
        self.create_subscription(Float64, '/calibration/confidence', self.on_calibration_confidence, 50)
        self.create_subscription(Float64MultiArray, '/calibration/decision', self.on_calibration_decision, 50)
        self.create_subscription(String, '/calibration/status', self.on_calibration_status, 50)
        self.create_subscription(String, '/visual/status', self.on_visual_status, 50)
        self.create_subscription(Float64MultiArray, '/visual/relative_motion', self.on_visual_relative, 50)
        for method in ('encoder', 'fused', 'ekf', 'visual', 'digital_twin'):
            self.create_subscription(
                Odometry, f'/odom/{method}',
                lambda msg, method=method: self.on_odom(method, msg), 100)
        self.get_logger().info(f'Recording experiment {self.experiment_id} to {self.csv_path}')

    def add(self, key, stamp, values):
        self.buffers[key].append((stamp, values))

    def on_joints(self, msg):
        positions, velocities = dict(zip(msg.name, msg.position)), dict(zip(msg.name, msg.velocity))
        if 'left_wheel_joint' not in velocities or 'right_wheel_joint' not in velocities:
            return
        self.add('joints', stamp_seconds(msg.header.stamp), {
            'left_position': positions.get('left_wheel_joint', ''),
            'right_position': positions.get('right_wheel_joint', ''),
            'left_velocity': velocities['left_wheel_joint'],
            'right_velocity': velocities['right_wheel_joint']})

    def on_imu(self, msg):
        self.add('imu', stamp_seconds(msg.header.stamp), {
            'ax': msg.linear_acceleration.x, 'ay': msg.linear_acceleration.y,
            'az': msg.linear_acceleration.z, 'wx': msg.angular_velocity.x,
            'wy': msg.angular_velocity.y, 'wz': msg.angular_velocity.z,
            'qx': msg.orientation.x, 'qy': msg.orientation.y,
            'qz': msg.orientation.z, 'qw': msg.orientation.w})

    def on_command(self, msg):
        self.add('command', self.get_clock().now().nanoseconds * 1e-9,
                 {'vx': msg.linear.x, 'wz': msg.angular.z})

    def on_camera(self, msg):
        self.add('camera', stamp_seconds(msg.header.stamp),
                 {'stamp': stamp_seconds(msg.header.stamp)})

    def on_depth_camera(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        self.add('depth_camera', stamp, {'stamp': stamp})

    def on_twin_residual(self, msg):
        if len(msg.data) < 7:
            return
        self.add('twin_residual', self.get_clock().now().nanoseconds * 1e-9, {
            'left_predicted_mps': msg.data[0], 'right_predicted_mps': msg.data[1],
            'omega_wheel': msg.data[2], 'imu_wz': msg.data[3],
            'yaw_rate_residual': msg.data[4], 'confidence': msg.data[5],
            'yaw_variance': msg.data[6]})

    def on_calibration_status(self, msg):
        self.add('calibration_status', self.get_clock().now().nanoseconds * 1e-9,
                 {'json': msg.data})

    def on_visual_status(self, msg):
        self.add('visual_status', self.get_clock().now().nanoseconds * 1e-9,
                 {'json': msg.data})

    def on_visual_relative(self, msg):
        if len(msg.data) < 7:
            return
        names = ('translation_prev_to_current_x_m',
                 'translation_prev_to_current_y_m',
                 'translation_prev_to_current_z_m', 'relative_yaw_rad',
                 'matches', 'pnp_inliers', 'reprojection_rmse_px')
        self.add('visual_relative', self.get_clock().now().nanoseconds * 1e-9,
                 dict(zip(names, msg.data[:7])))

    def on_ekf_innovation(self, msg):
        if len(msg.data) < 5:
            return
        names = ('yaw_innovation_rad', 'yaw_innovation_rate_radps',
                 'encoder_yaw_variance', 'gyro_bias_radps', 'bias_variance')
        self.add('ekf_innovation', self.get_clock().now().nanoseconds * 1e-9,
                 dict(zip(names, msg.data[:5])))

    def on_calibration_confidence(self, msg):
        self.add('calibration_confidence', self.get_clock().now().nanoseconds * 1e-9,
                 {'confidence': float(msg.data)})

    def on_calibration_decision(self, msg):
        if len(msg.data) < 8:
            return
        names = ('slip_suspected', 'compensation_requested', 'sensor_reliable',
                 'update_allowed', 'observation_rejected', 'sufficient_excitation',
                 'residual_stable', 'persistent_model_mismatch_suspected')
        self.add('calibration_decision', self.get_clock().now().nanoseconds * 1e-9,
                 dict(zip(names, msg.data[:8])))

    def on_odom(self, method, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.add(method, stamp_seconds(msg.header.stamp),
                 {'x': p.x, 'y': p.y, 'yaw': yaw_from_quaternion(q)})

    def latest_before(self, key, target, max_age):
        candidates = [item for item in self.buffers[key] if item[0] <= target]
        if not candidates:
            return {}
        stamp, values = candidates[-1]
        return values if target - stamp <= max_age else {}

    def nearest(self, key, target):
        entries = self.buffers[key]
        if not entries:
            return {}
        stamp, values = min(entries, key=lambda item: abs(item[0] - target))
        return values if abs(stamp - target) <= self.sync_tolerance else {}

    def on_ground_truth(self, msg):
        if self.finished:
            return
        for transform in msg.transforms:
            if transform.child_frame_id != 'research_rover' or transform.header.frame_id != 'research_lab':
                continue
            stamp = stamp_seconds(transform.header.stamp)
            p, q = transform.transform.translation, transform.transform.rotation
            pose = (stamp, p.x, p.y, yaw_from_quaternion(q))
            if self.first_gt_time is None:
                self.first_gt_time = stamp
            row = {field: '' for field in self.fields}
            row.update(experiment_id=self.experiment_id, experiment_name=self.name,
                       ground_condition=self.ground_condition,
                       sim_time=stamp - self.first_gt_time, gt_x=p.x, gt_y=p.y, gt_yaw=pose[3])
            if self.previous_gt is not None:
                old = self.previous_gt
                dt = stamp - old[0]
                if 1e-5 < dt <= 0.2:
                    yaw_mid = old[3] + 0.5 * wrapped(pose[3] - old[3])
                    dx, dy = p.x - old[1], p.y - old[2]
                    vx_body = (dx * math.cos(yaw_mid) + dy * math.sin(yaw_mid)) / dt
                    wz = wrapped(pose[3] - old[3]) / dt
                    row['gt_vx_body'], row['gt_wz'] = vx_body, wz
            self.previous_gt = pose

            joint = self.nearest('joints', stamp)
            if joint:
                wl, wr = joint['left_velocity'], joint['right_velocity']
                tread_l, tread_r = self.r_left * wl, self.r_right * wr
                row.update(left_wheel_position_rad=joint['left_position'],
                           right_wheel_position_rad=joint['right_position'],
                           left_wheel_radps=wl, right_wheel_radps=wr,
                           left_tread_mps=tread_l, right_tread_mps=tread_r)
                if row['gt_vx_body'] != '' and row['gt_wz'] != '':
                    ground_l = row['gt_vx_body'] - row['gt_wz'] * self.separation / 2.0
                    ground_r = row['gt_vx_body'] + row['gt_wz'] * self.separation / 2.0
                    row['left_ground_mps'], row['right_ground_mps'] = ground_l, ground_r
                    row['left_slip_ratio'] = (tread_l - ground_l) / max(abs(tread_l), self.slip_floor)
                    row['right_slip_ratio'] = (tread_r - ground_r) / max(abs(tread_r), self.slip_floor)
                    row['left_slip_ratio_max_normalized'] = (tread_l - ground_l) / max(abs(tread_l), abs(ground_l), self.slip_floor)
                    row['right_slip_ratio_max_normalized'] = (tread_r - ground_r) / max(abs(tread_r), abs(ground_r), self.slip_floor)
                    row['left_slip_ratio_bounded'] = (tread_l - ground_l) / max(abs(tread_l) + abs(ground_l), self.slip_floor)
                    row['right_slip_ratio_bounded'] = (tread_r - ground_r) / max(abs(tread_r) + abs(ground_r), self.slip_floor)

            imu = self.nearest('imu', stamp)
            if imu:
                row.update({f'imu_{key}': value for key, value in imu.items()})
            command = self.latest_before('command', stamp, self.command_hold)
            if command:
                row['command_vx'], row['command_wz'] = command['vx'], command['wz']
            camera = self.nearest('camera', stamp)
            if camera:
                row['camera_stamp'] = camera['stamp']
            depth = self.nearest('depth_camera', stamp)
            if depth:
                row['depth_camera_stamp'] = depth['stamp']
            twin = self.nearest('twin_residual', stamp)
            if twin:
                row.update({f'twin_{key}': value for key, value in twin.items()})
            for method in ('encoder', 'fused', 'ekf', 'visual', 'digital_twin'):
                estimate = self.nearest(method, stamp)
                if estimate:
                    row[f'odom_{method}_x'] = estimate['x']
                    row[f'odom_{method}_y'] = estimate['y']
                    row[f'odom_{method}_yaw'] = estimate['yaw']
            visual_status = self.nearest('visual_status', stamp)
            if visual_status:
                row['visual_status_json'] = visual_status['json']
            visual_relative = self.nearest('visual_relative', stamp)
            if visual_relative:
                for key, value in visual_relative.items():
                    row[f'visual_{key}'] = value
            ekf_diag = self.nearest('ekf_innovation', stamp)
            if ekf_diag:
                for key, value in ekf_diag.items():
                    row[f'ekf_{key}'] = value
            status = self.nearest('calibration_status', stamp)
            if status:
                row['calibration_status_json'] = status['json']
            confidence = self.nearest('calibration_confidence', stamp)
            if confidence:
                row['calibration_confidence'] = confidence['confidence']
            decision = self.nearest('calibration_decision', stamp)
            if decision:
                for key, value in decision.items():
                    row[f'calibration_{key}'] = value
            self.writer.writerow(row)
            self.rows += 1
            if self.rows % 500 == 0:
                self.get_logger().info(f'Wrote {self.rows} synchronized ground-truth samples')
            if self.duration > 0.0 and stamp - self.first_gt_time >= self.duration:
                self.finish()
                if rclpy.ok():
                    rclpy.shutdown()

    def finish(self):
        if self.finished:
            return
        self.finished = True
        self.file.flush()
        self.file.close()
        metadata = {
            'experiment_id': self.experiment_id, 'name': self.name,
            'ground_condition': self.ground_condition,
            'started_utc': self.started_utc,
            'finished_utc': datetime.now(timezone.utc).isoformat(),
            'duration_seconds': self.duration, 'samples': self.rows,
            'csv': os.path.basename(self.csv_path),
            'ground_truth_source': '/ground_truth/tf (evaluation only)',
            'topics': ['/joint_states', '/imu/data', '/cmd_vel', '/camera/image', '/camera/depth_image',
                       '/odom/encoder', '/odom/fused', '/odom/ekf', '/odom/visual', '/odom/digital_twin',
                       '/twin/prediction_residual', '/ekf/innovation',
                       '/calibration/confidence', '/calibration/decision', '/calibration/status', '/visual/status', '/visual/relative_motion'],
            'synchronization': {'method': 'nearest timestamp', 'tolerance_seconds': self.sync_tolerance,
                                'command': 'zero-order hold', 'command_hold_seconds': self.command_hold},
            'slip_labels': {
                'left_slip_ratio_bounded/right_slip_ratio_bounded': '(tread speed - ground speed) / max(abs(tread speed) + abs(ground speed), slip floor); bounded to [-1, 1]',
                'left_slip_ratio_max_normalized/right_slip_ratio_max_normalized': '(tread speed - ground speed) / max(abs(tread speed), abs(ground speed), slip floor); may exceed 1 when speed directions oppose',
                'left_slip_ratio/right_slip_ratio': 'legacy tread-normalized label: (tread speed - ground speed) / max(abs(tread speed), slip floor)',
            },
            'parameters': {'left_wheel_radius_m': self.r_left,
                           'right_wheel_radius_m': self.r_right,
                           'wheel_separation_m': self.separation,
                           'slip_floor_mps': self.slip_floor},
        }
        with open(self.metadata_path, 'w') as f:
            json.dump(metadata, f, indent=2)
        self.get_logger().info(f'Finished {self.experiment_id}: {self.rows} rows in {self.csv_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser.add_argument('--output-dir', default=os.path.join(project_root, 'data', 'raw'))
    parser.add_argument('--name', default='manual_run')
    parser.add_argument('--ground-condition', default='unspecified')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='simulation seconds to record; zero records until Ctrl+C')
    parser.add_argument('--left-radius', type=float, default=0.05)
    parser.add_argument('--right-radius', type=float, default=0.05)
    parser.add_argument('--wheel-separation', type=float, default=0.30)
    parser.add_argument('--sync-tolerance', type=float, default=0.05)
    parser.add_argument('--slip-floor', type=float, default=0.03)
    parser.add_argument('--command-hold', type=float, default=0.5,
                        help='zero-order hold for unstamped Twist command samples')
    args = parser.parse_args()
    rclpy.init()
    node = TrajectoryRecorder(args.output_dir, args.name, args.duration,
                              args.left_radius, args.right_radius, args.wheel_separation,
                              args.ground_condition, args.sync_tolerance, args.slip_floor, args.command_hold)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
