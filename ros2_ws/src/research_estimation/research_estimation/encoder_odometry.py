"""Integrate wheel encoder velocities into a conventional differential-drive odometry baseline."""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .common import set_covariance, set_yaw, wrap


class EncoderOdometry(Node):
    def __init__(self):
        super().__init__('encoder_odometry')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')
        self.r = float(self.get_parameter('wheel_radius').value)
        self.b = float(self.get_parameter('wheel_separation').value)
        self.left_name = self.get_parameter('left_joint').value
        self.right_name = self.get_parameter('right_joint').value
        self.x = self.y = self.yaw = 0.0
        self.previous_time = None
        self.last_publish = None
        self.publisher = self.create_publisher(Odometry, '/odom/encoder', 20)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)

    def on_joints(self, msg):
        names = {name: i for i, name in enumerate(msg.name)}
        if self.left_name not in names or self.right_name not in names:
            return
        wl = msg.velocity[names[self.left_name]]
        wr = msg.velocity[names[self.right_name]]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = self.r * (wl + wr) / 2.0
        omega = self.r * (wr - wl) / self.b
        if self.previous_time is not None:
            dt = stamp - self.previous_time
            if 0.0 < dt <= 0.1:
                mid = self.yaw + 0.5 * omega * dt
                self.x += v * dt * __import__('math').cos(mid)
                self.y += v * dt * __import__('math').sin(mid)
                self.yaw = wrap(self.yaw + omega * dt)
        self.previous_time = stamp
        if self.last_publish is not None and stamp - self.last_publish < 0.02:
            return
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        set_yaw(out, self.yaw)
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = omega
        set_covariance(out, 0.0025, 0.01, 0.01, 0.02)
        self.publisher.publish(out)
        self.last_publish = stamp


def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
