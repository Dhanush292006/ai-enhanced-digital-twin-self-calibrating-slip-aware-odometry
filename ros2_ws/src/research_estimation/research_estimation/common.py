import math
from nav_msgs.msg import Odometry


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def set_yaw(msg, yaw):
    msg.pose.pose.orientation.x = 0.0
    msg.pose.pose.orientation.y = 0.0
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)


def set_covariance(msg: Odometry, position_var, yaw_var, linear_var, angular_var):
    pose = [0.0] * 36
    pose[0], pose[7], pose[14] = position_var, position_var, 1e6
    pose[21], pose[28], pose[35] = 1e6, 1e6, yaw_var
    twist = [0.0] * 36
    twist[0], twist[7], twist[14] = linear_var, 1e6, 1e6
    twist[21], twist[28], twist[35] = 1e6, 1e6, angular_var
    msg.pose.covariance = pose
    msg.twist.covariance = twist
