"""ROS 2 node for confidence-adaptive encoder/IMU error-state EKF odometry."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from .common import set_yaw
from .ekf_core import KinematicImuEKF


class EkfOdometry(Node):
    def __init__(self):
        super().__init__('ekf_odometry')
        self.declare_parameter('left_radius', 0.05)
        self.declare_parameter('right_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('slip_adaptation_gain', 5.0)
        self.declare_parameter('encoder_yaw_noise_std', 0.015)
        self.declare_parameter('bias_random_walk', 1e-6)
        self.declare_parameter('bias_adaptation_threshold', 0.02)
        self.r_left = float(self.get_parameter('left_radius').value)
        self.r_right = float(self.get_parameter('right_radius').value)
        self.b = float(self.get_parameter('wheel_separation').value)
        self.filter = KinematicImuEKF(
            self.get_parameter('slip_adaptation_gain').value,
            self.get_parameter('encoder_yaw_noise_std').value,
            self.get_parameter('bias_random_walk').value,
            self.get_parameter('bias_adaptation_threshold').value)
        self.previous_time = None
        self.imu_rate = 0.0
        self.imu_variance = 0.01
        self.last_yaw_rate = 0.0
        self.last_publish = None
        self.publisher = self.create_publisher(Odometry, '/odom/ekf', 20)
        self.innovation_pub = self.create_publisher(Float64MultiArray, '/ekf/innovation', 20)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)

    def on_imu(self, msg):
        self.imu_rate = float(msg.angular_velocity.z)
        variance = float(msg.angular_velocity_covariance[8])
        self.imu_variance = max(1e-6, variance if variance > 0.0 else 0.01)

    def on_joints(self, msg):
        names = {name: i for i, name in enumerate(msg.name)}
        if 'left_wheel_joint' not in names or 'right_wheel_joint' not in names:
            return
        wl = float(msg.velocity[names['left_wheel_joint']])
        wr = float(msg.velocity[names['right_wheel_joint']])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.previous_time is None else stamp - self.previous_time
        self.previous_time = stamp
        v = 0.5 * (self.r_left * wl + self.r_right * wr)
        omega_encoder = (self.r_right * wr - self.r_left * wl) / self.b
        if 0.0 < dt <= 0.2:
            diagnostic = self.filter.step(v, omega_encoder, self.imu_rate, dt,
                                          self.imu_variance)
            self.last_yaw_rate = diagnostic['yaw_rate']
            msg_out = Float64MultiArray()
            msg_out.data = [diagnostic['innovation_rad'],
                            diagnostic['innovation_rate_radps'],
                            diagnostic['encoder_yaw_variance'],
                            diagnostic['gyro_bias_radps'],
                            float(self.filter.P[3, 3])]
            self.innovation_pub.publish(msg_out)
        elif dt <= 0.0 or dt > 0.2:
            self.last_yaw_rate = omega_encoder

        if self.last_publish is not None and stamp - self.last_publish < 0.02:
            return
        state, covariance = self.filter.state, self.filter.P
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = float(state[0])
        out.pose.pose.position.y = float(state[1])
        set_yaw(out, float(state[2]))
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = self.last_yaw_rate
        pose_cov = [0.0] * 36
        for a, i in enumerate((0, 1, 5)):
            for b, j in enumerate((0, 1, 5)):
                pose_cov[i * 6 + j] = float(covariance[a, b])
        pose_cov[14] = 1e6
        pose_cov[21] = 1e6
        pose_cov[28] = 1e6
        out.pose.covariance = pose_cov
        twist_cov = [0.0] * 36
        twist_cov[0] = 0.02 ** 2
        twist_cov[7] = twist_cov[14] = 1e6
        twist_cov[21] = twist_cov[28] = 1e6
        twist_cov[35] = max(1e-6, float(covariance[2, 2]) / max(dt * dt, 1e-4))
        out.twist.covariance = twist_cov
        self.publisher.publish(out)
        self.last_publish = stamp


def main(args=None):
    rclpy.init(args=args)
    node = EkfOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
