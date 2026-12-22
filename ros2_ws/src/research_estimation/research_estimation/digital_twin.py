"""Independent mathematical twin using encoders plus a confidence-weighted IMU yaw-rate update."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from .common import set_covariance, set_yaw, wrap


class DigitalTwin(Node):
    def __init__(self):
        super().__init__('digital_twin')
        self.declare_parameter('left_radius', 0.05)
        self.declare_parameter('right_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.r_left = float(self.get_parameter('left_radius').value)
        self.r_right = float(self.get_parameter('right_radius').value)
        self.b = float(self.get_parameter('wheel_separation').value)
        self.x = self.y = self.yaw = 0.0
        self.previous_time = None
        self.last_publish = None
        self.imu_rate = 0.0
        self.imu_variance = 0.01
        self.yaw_rate_variance = 0.04
        self.position_variance = 1e-4
        self.encoder_pub = self.create_publisher(Odometry, '/odom/digital_twin', 20)
        self.residual_pub = self.create_publisher(Float64MultiArray, '/twin/prediction_residual', 20)
        self.calibration_pub = self.create_publisher(Float64MultiArray, '/calibration/parameters', 20)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)

    def on_imu(self, msg):
        self.imu_rate = msg.angular_velocity.z
        cov = msg.angular_velocity_covariance[8]
        self.imu_variance = max(0.0025, cov if cov > 0.0 else 0.01)

    def on_joints(self, msg):
        names = {name: i for i, name in enumerate(msg.name)}
        if 'left_wheel_joint' not in names or 'right_wheel_joint' not in names:
            return
        wl = msg.velocity[names['left_wheel_joint']]
        wr = msg.velocity[names['right_wheel_joint']]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.previous_time is None else stamp - self.previous_time
        self.previous_time = stamp
        v_left, v_right = self.r_left * wl, self.r_right * wr
        v = 0.5 * (v_left + v_right)
        omega_wheel = (v_right - v_left) / self.b
        if 0.0 < dt <= 0.1:
            residual = self.imu_rate - omega_wheel
            # Scalar Kalman fusion of encoder yaw rate and IMU angular rate.
            wheel_var = 0.02 + min(0.5, 0.5 * abs(residual))
            kalman_gain = wheel_var / (wheel_var + self.imu_variance)
            omega = omega_wheel + kalman_gain * residual
            self.yaw_rate_variance = (1.0 - kalman_gain) * wheel_var
            mid_yaw = self.yaw + 0.5 * omega * dt
            self.x += v * dt * math.cos(mid_yaw)
            self.y += v * dt * math.sin(mid_yaw)
            self.yaw = wrap(self.yaw + omega * dt)
            self.position_variance += dt * (0.0002 + abs(residual) * 0.0005)
        else:
            residual = self.imu_rate - omega_wheel
            omega = omega_wheel
        if self.last_publish is not None and stamp - self.last_publish < 0.02:
            return
        confidence = 1.0 / (1.0 + abs(residual) / 0.1)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        set_yaw(out, self.yaw)
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = omega
        set_covariance(out, self.position_variance, self.yaw_rate_variance, 0.015, self.yaw_rate_variance)
        self.encoder_pub.publish(out)
        residual_msg = Float64MultiArray()
        residual_msg.data = [v_left, v_right, omega_wheel, self.imu_rate, residual, confidence, self.yaw_rate_variance]
        self.residual_pub.publish(residual_msg)
        calibration = Float64MultiArray()
        calibration.data = [self.r_left, self.r_right, self.b, confidence]
        self.calibration_pub.publish(calibration)
        self.last_publish = stamp


def main(args=None):
    rclpy.init(args=args)
    node = DigitalTwin()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
