"""Rule-based confidence and update-gating node for calibration experiments."""
import json
import math
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, String

from .decision_core import evaluate_decision


class CalibrationDecisionManager(Node):
    def __init__(self):
        super().__init__('calibration_decision_manager')
        self.declare_parameter('slip_threshold_radps', 0.12)
        self.declare_parameter('stable_window_samples', 25)
        self.declare_parameter('stable_residual_std_radps', 0.03)
        self.declare_parameter('imu_timeout_sec', 0.15)
        self.declare_parameter('wheel_timeout_sec', 0.15)
        self.declare_parameter('residual_timeout_sec', 0.15)
        self.declare_parameter('command_timeout_sec', 0.5)
        self.slip_threshold = float(self.get_parameter('slip_threshold_radps').value)
        self.stable_window = int(self.get_parameter('stable_window_samples').value)
        self.stable_std = float(self.get_parameter('stable_residual_std_radps').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout_sec').value)
        self.wheel_timeout = float(self.get_parameter('wheel_timeout_sec').value)
        self.residual_timeout = float(self.get_parameter('residual_timeout_sec').value)
        self.command_timeout = float(self.get_parameter('command_timeout_sec').value)
        self.residual_history = deque(maxlen=max(100, self.stable_window))
        self.excitation_history = deque(maxlen=300)
        self.current_residual = None
        self.ekf_innovation_rate = None
        self.twin_confidence = None
        self.twin_yaw_variance = None
        self.imu_variance = None
        self.imu_time = self.wheel_time = self.residual_time = self.command_time = 0.0
        self.left_rate = self.right_rate = 0.0
        self.command_v = self.command_w = 0.0
        self.confidence_pub = self.create_publisher(Float64, '/calibration/confidence', 20)
        self.decision_pub = self.create_publisher(Float64MultiArray, '/calibration/decision', 20)
        self.status_pub = self.create_publisher(String, '/calibration/status', 20)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 20)
        self.create_subscription(Float64MultiArray, '/twin/prediction_residual', self.on_twin, 50)
        self.create_subscription(Float64MultiArray, '/ekf/innovation', self.on_ekf, 50)
        self.timer = self.create_timer(0.1, self.evaluate)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg):
        variance = float(msg.angular_velocity_covariance[8])
        self.imu_variance = max(1e-8, variance if variance > 0.0 else math.inf)
        self.imu_time = self.now()

    def on_joints(self, msg):
        indices = {name: i for i, name in enumerate(msg.name)}
        if 'left_wheel_joint' not in indices or 'right_wheel_joint' not in indices:
            return
        self.left_rate = float(msg.velocity[indices['left_wheel_joint']])
        self.right_rate = float(msg.velocity[indices['right_wheel_joint']])
        self.wheel_time = self.now()

    def on_command(self, msg):
        self.command_v, self.command_w = float(msg.linear.x), float(msg.angular.z)
        self.command_time = self.now()

    def on_twin(self, msg):
        if len(msg.data) < 7:
            return
        self.current_residual = float(msg.data[4])
        self.twin_confidence = float(msg.data[5])
        self.twin_yaw_variance = float(msg.data[6])
        self.residual_time = self.now()

    def on_ekf(self, msg):
        if len(msg.data) >= 2:
            self.ekf_innovation_rate = float(msg.data[1])

    def evaluate(self):
        now = self.now()
        self.excitation_history.append((self.command_v, self.command_w,
                                        self.left_rate, self.right_rate))
        if self.residual_time and now - self.residual_time <= self.residual_timeout:
            self.residual_history.append(self.current_residual)
        result = evaluate_decision(
            list(self.residual_history), list(self.excitation_history),
            self.current_residual, self.ekf_innovation_rate,
            self.twin_confidence, self.twin_yaw_variance, self.imu_variance,
            bool(self.imu_time and now - self.imu_time <= self.imu_timeout),
            bool(self.wheel_time and now - self.wheel_time <= self.wheel_timeout),
            bool(self.residual_time and now - self.residual_time <= self.residual_timeout),
            bool(self.command_time and now - self.command_time <= self.command_timeout),
            self.left_rate, self.right_rate, self.slip_threshold,
            self.stable_window, self.stable_std)
        confidence = Float64()
        confidence.data = result['calibration_confidence']
        self.confidence_pub.publish(confidence)
        flags = Float64MultiArray()
        flags.data = [float(result[key]) for key in (
            'slip_suspected', 'compensation_requested', 'sensor_reliable',
            'calibration_update_allowed', 'observation_rejected',
            'sufficient_excitation', 'residual_stable',
            'persistent_model_mismatch_suspected')]
        self.decision_pub.publish(flags)
        status = String()
        status.data = json.dumps(result, sort_keys=True)
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationDecisionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        node.context.try_shutdown()


if __name__ == '__main__':
    main()
