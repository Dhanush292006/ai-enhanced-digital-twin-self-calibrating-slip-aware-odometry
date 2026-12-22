"""Fixed-parameter scalar Kalman fusion of encoder and IMU yaw rate."""
import math
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from .common import set_covariance, set_yaw, wrap

class FusedOdometry(Node):
    def __init__(self):
        super().__init__('fused_odometry')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.r = float(self.get_parameter('wheel_radius').value)
        self.b = float(self.get_parameter('wheel_separation').value)
        self.x = self.y = self.yaw = 0.0
        self.previous_time = self.last_publish = None
        self.imu_rate, self.imu_variance = 0.0, 0.01
        self.publisher = self.create_publisher(Odometry, '/odom/fused', 20)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)

    def on_imu(self, msg):
        self.imu_rate = msg.angular_velocity.z
        variance = msg.angular_velocity_covariance[8]
        self.imu_variance = max(0.0025, variance if variance > 0 else 0.01)

    def on_joints(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if 'left_wheel_joint' not in index or 'right_wheel_joint' not in index:
            return
        wl, wr = msg.velocity[index['left_wheel_joint']], msg.velocity[index['right_wheel_joint']]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = self.r * (wl + wr) / 2.0
        omega_wheel = self.r * (wr - wl) / self.b
        dt = 0.0 if self.previous_time is None else stamp - self.previous_time
        self.previous_time = stamp
        omega, yaw_var = omega_wheel, 0.02
        if 0.0 < dt <= 0.1:
            wheel_var = 0.02
            gain = wheel_var / (wheel_var + self.imu_variance)
            omega = omega_wheel + gain * (self.imu_rate - omega_wheel)
            yaw_var = max(0.0025, (1.0 - gain) * wheel_var)
            midpoint = self.yaw + 0.5 * omega * dt
            self.x += v * dt * math.cos(midpoint)
            self.y += v * dt * math.sin(midpoint)
            self.yaw = wrap(self.yaw + omega * dt)
        if self.last_publish is not None and stamp - self.last_publish < 0.02:
            return
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id, out.child_frame_id = 'odom', 'base_footprint'
        out.pose.pose.position.x, out.pose.pose.position.y = self.x, self.y
        set_yaw(out, self.yaw)
        out.twist.twist.linear.x, out.twist.twist.angular.z = v, omega
        set_covariance(out, 0.003, yaw_var, 0.015, yaw_var)
        self.publisher.publish(out)
        self.last_publish = stamp

def main(args=None):
    rclpy.init(args=args)
    node = FusedOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()

if __name__ == '__main__':
    main()
