"""Acceleration-limited differential wheel motor response for the Gazebo-native fallback."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class MotorDynamics(Node):
    def __init__(self):
        super().__init__('motor_dynamics')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('max_wheel_speed', 16.0)
        self.declare_parameter('max_wheel_acceleration', 8.0)
        self.declare_parameter('command_timeout', 0.5)
        self.radius = float(self.get_parameter('wheel_radius').value)
        self.separation = float(self.get_parameter('wheel_separation').value)
        self.max_speed = float(self.get_parameter('max_wheel_speed').value)
        self.max_accel = float(self.get_parameter('max_wheel_acceleration').value)
        self.timeout = float(self.get_parameter('command_timeout').value)
        self.desired_v = 0.0
        self.desired_w = 0.0
        self.last_command = 0.0
        self.last_tick = time.monotonic()
        self.left_speed = 0.0
        self.right_speed = 0.0
        self.input = self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.output = self.create_publisher(Twist, '/cmd_vel_gz', 10)
        self.timer = self.create_timer(0.02, self.step)

    def on_command(self, msg):
        self.desired_v = max(-0.6, min(0.6, msg.linear.x))
        self.desired_w = max(-2.0, min(2.0, msg.angular.z))
        self.last_command = time.monotonic()

    @staticmethod
    def approach(current, target, max_delta):
        return current + max(-max_delta, min(max_delta, target - current))

    def step(self):
        now = time.monotonic()
        dt = max(1e-4, min(0.1, now - self.last_tick))
        self.last_tick = now
        if now - self.last_command > self.timeout:
            desired_v = desired_w = 0.0
        else:
            desired_v, desired_w = self.desired_v, self.desired_w
        target_left = (desired_v - desired_w * self.separation / 2.0) / self.radius
        target_right = (desired_v + desired_w * self.separation / 2.0) / self.radius
        target_left = max(-self.max_speed, min(self.max_speed, target_left))
        target_right = max(-self.max_speed, min(self.max_speed, target_right))
        delta = self.max_accel * dt
        self.left_speed = self.approach(self.left_speed, target_left, delta)
        self.right_speed = self.approach(self.right_speed, target_right, delta)
        command = Twist()
        command.linear.x = self.radius * (self.left_speed + self.right_speed) / 2.0
        command.angular.z = self.radius * (self.right_speed - self.left_speed) / self.separation
        self.output.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = MotorDynamics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
