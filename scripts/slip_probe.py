#!/usr/bin/env python3
"""Command a straight run and compare wheel tread speed with Gazebo ground truth."""
import argparse
import csv
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


class SlipProbe(Node):
    def __init__(self, speed, duration, radius, separation, csv_path):
        super().__init__('slip_probe')
        self.speed, self.duration = speed, duration
        self.radius, self.separation = radius, separation
        self.csv_path = csv_path
        self.started = time.monotonic()
        self.last_command = 0.0
        self.joints = deque(maxlen=100000)
        self.poses = deque(maxlen=2000)
        self.first_pose_time = None
        self.command_start_wall = None
        self.finished = False
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(TFMessage, '/ground_truth/tf', self.on_tf, 50)
        self.timer = self.create_timer(0.02, self.tick)

    def on_joints(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        values = dict(zip(msg.name, msg.velocity))
        if 'left_wheel_joint' in values and 'right_wheel_joint' in values:
            self.joints.append((stamp, values['left_wheel_joint'], values['right_wheel_joint']))

    def on_tf(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id != 'research_rover' or tf.header.frame_id != 'research_lab':
                continue
            p, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            if self.first_pose_time is None:
                self.first_pose_time = stamp
                self.command_start_wall = time.monotonic()
            if not self.poses or stamp > self.poses[-1][0]:
                self.poses.append((stamp, p.x, p.y, yaw))

    def tick(self):
        now = time.monotonic()
        command_elapsed = now - self.command_start_wall if self.command_start_wall is not None else -1.0
        if now - self.last_command >= 0.1:
            command = Twist()
            if 0.0 <= command_elapsed < self.duration:
                command.linear.x = self.speed
            self.cmd_pub.publish(command)
            self.last_command = now
        if command_elapsed >= self.duration + 2.0 and not self.finished:
            self.finished = True
            self.timer.cancel()
            self.report()
            rclpy.shutdown()

    def report(self):
        pose_items, joint_items = list(self.poses), list(self.joints)
        rows = []
        for a, b in zip(pose_items, pose_items[1:]):
            dt = b[0] - a[0]
            if dt <= 1e-4 or not joint_items:
                continue
            heading = a[3] + 0.5 * math.atan2(math.sin(b[3]-a[3]), math.cos(b[3]-a[3]))
            dx, dy = b[1]-a[1], b[2]-a[2]
            body_v = (dx*math.cos(heading) + dy*math.sin(heading)) / dt
            yaw_rate = math.atan2(math.sin(b[3]-a[3]), math.cos(b[3]-a[3])) / dt
            _, wl, wr = min(joint_items, key=lambda j: abs(j[0]-b[0]))
            # Gazebo DiffDrive maps positive forward motion to positive wheel joint speed.
            left_tread, right_tread = self.radius*wl, self.radius*wr
            left_ground = body_v - yaw_rate*self.separation/2.0
            right_ground = body_v + yaw_rate*self.separation/2.0
            rel_time = b[0] - self.first_pose_time if self.first_pose_time is not None else 0.0
            left_slip = abs(left_tread-left_ground) / max(abs(left_tread), 0.03)
            right_slip = abs(right_tread-right_ground) / max(abs(right_tread), 0.03)
            rows.append((rel_time, b[0], b[1], b[2], b[3], body_v, yaw_rate, wl, wr,
                         left_tread, right_tread, left_ground, right_ground, left_slip, right_slip))

        transient = [r for r in rows if 0.2 <= r[0] < min(2.5, self.duration) and max(abs(r[7]), abs(r[8])) > 0.2]
        steady = [r for r in rows if 2.5 <= r[0] <= self.duration and max(abs(r[7]), abs(r[8])) >= 0.70*abs(self.speed)/self.radius]
        print(f'pose_samples={len(pose_items)} joint_samples={len(joint_items)} measured_samples={len(rows)}')
        if joint_items and self.first_pose_time is not None:
            for offset in (0.0, 0.25, 0.5, 1.0, 1.5):
                target_time = self.first_pose_time + offset
                _, wl, wr = min(joint_items, key=lambda j: abs(j[0]-target_time))
                print(f'wheel_speed_at_{offset:.2f}s_radps_left={wl:.3f} right={wr:.3f}')
        for label, group in [('acceleration', transient), ('steady', steady)]:
            if not group:
                print(f'{label}_samples=0')
                continue
            n = len(group)
            print(f'{label}_samples={n}')
            print(f'{label}_mean_forward_speed_mps={sum(r[5] for r in group)/n:.4f}')
            print(f'{label}_mean_abs_slip_ratio_left={sum(r[13] for r in group)/n:.4f} right={sum(r[14] for r in group)/n:.4f}')
            print(f'{label}_peak_abs_slip_ratio_left={max(r[13] for r in group):.4f} right={max(r[14] for r in group):.4f}')
        if len(pose_items) > 1:
            first, last = pose_items[0], pose_items[-1]
            print(f'ground_truth_total_distance_m={math.hypot(last[1]-first[1], last[2]-first[2]):.4f}')
        if self.csv_path:
            names = ['time_from_probe_s','sim_time','x','y','yaw','body_vx','body_wz','left_wheel_radps','right_wheel_radps','left_tread_mps','right_tread_mps','left_ground_mps','right_ground_mps','left_slip_ratio','right_slip_ratio']
            with open(self.csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(names)
                writer.writerows(rows)
            print(f'csv={self.csv_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, default=0.20)
    parser.add_argument('--duration', type=float, default=4.0)
    parser.add_argument('--wheel-radius', type=float, default=0.05)
    parser.add_argument('--wheel-separation', type=float, default=0.30)
    parser.add_argument('--csv', default='')
    args = parser.parse_args()
    rclpy.init()
    node = SlipProbe(args.speed, args.duration, args.wheel_radius, args.wheel_separation, args.csv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
