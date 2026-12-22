#!/usr/bin/env python3
"""Publish repeatable straight, circular, or parametric figure-eight velocity profiles."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class MotionProfile(Node):
    def __init__(self, profile, duration, linear_speed, angular_speed, axis_a, axis_b):
        super().__init__('motion_profile_runner')
        self.profile = profile
        self.duration = duration
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.axis_a, self.axis_b = axis_a, axis_b
        self.started = time.monotonic()
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.02, self.step)
        self.finished = False
        self.get_logger().info(f'Starting {profile} profile for {duration:.2f} s')

    def command_at(self, elapsed):
        if self.profile == 'straight':
            return self.linear_speed, 0.0
        if self.profile == 'circle':
            return self.linear_speed, self.angular_speed

        # Parametric figure-eight: x=a sin(phi), y=b sin(2 phi), rotated
        # so the initial tangent aligns with the robot's +x axis.
        phi_rate = 2.0 * math.pi / self.duration
        phi = phi_rate * elapsed
        a, b = self.axis_a, self.axis_b
        initial_yaw = math.atan2(2.0 * b, a)
        c0, s0 = math.cos(initial_yaw), math.sin(initial_yaw)
        dx = a * math.cos(phi)
        dy = 2.0 * b * math.cos(2.0 * phi)
        ddx = -a * math.sin(phi)
        ddy = -4.0 * b * math.sin(2.0 * phi)
        vx = c0 * dx + s0 * dy
        vy = -s0 * dx + c0 * dy
        ax = c0 * ddx + s0 * ddy
        ay = -s0 * ddx + c0 * ddy
        speed = phi_rate * math.hypot(vx, vy)
        yaw_rate = phi_rate * (vx * ay - vy * ax) / max(vx * vx + vy * vy, 1e-9)
        return speed, yaw_rate

    def step(self):
        elapsed = time.monotonic() - self.started
        command = Twist()
        if elapsed < self.duration:
            command.linear.x, command.angular.z = self.command_at(elapsed)
        else:
            self.publisher.publish(command)
            self.finished = True
            self.timer.cancel()
            self.get_logger().info('Motion profile complete; published stop command')
            rclpy.shutdown()
            return
        self.publisher.publish(command)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=('straight', 'circle', 'figure_eight'), required=True)
    parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--linear-speed', type=float, default=0.4)
    parser.add_argument('--angular-speed', type=float, default=0.8,
                        help='constant yaw rate for circle profile')
    parser.add_argument('--axis-a', type=float, default=0.35)
    parser.add_argument('--axis-b', type=float, default=0.35)
    args = parser.parse_args()
    if args.duration <= 0.0:
        parser.error('--duration must be positive')
    if args.profile == 'circle' and args.angular_speed == 0.0:
        parser.error('circle profile requires nonzero --angular-speed')
    if min(args.axis_a, args.axis_b) <= 0.0:
        parser.error('figure-eight axes must be positive')
    rclpy.init()
    node = MotionProfile(args.profile, args.duration, args.linear_speed,
                         args.angular_speed, args.axis_a, args.axis_b)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
