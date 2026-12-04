"""Odometry node: wheel speeds -> /odom and TF odom -> base_link.

Dead reckoning from the wheel speeds the motor node applies
(/drive/wheel_speeds), with the skid factor of the car description for the
turn slip. Later sensors plug in without code changes:
  encoders  wheel_speed_topic:=/drive/wheel_speeds_measured (encoder_node)
  IMU       use_imu:=true: the yaw rate of sensor_msgs/Imu on `imu_topic`
            replaces the wheel-derived one while it is fresh
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry as OdometryMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster

from . import params as P
from .odometry import Odometry

ODOM = {
    'wheel_speed_topic': '/drive/wheel_speeds',
    'use_imu': False,
    'imu_topic': '/imu/data',
    'imu_timeout': 0.2,
    'odom_frame': 'odom',
    'base_frame': 'base_link',
    'publish_tf': True,
    'max_dt': 0.2,              # s, a longer gap between samples is not integrated
}


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        self.d = d = P.declare(self, {**P.CAR, **ODOM})
        self.odom = Odometry(P.geometry(d))
        self.last = None
        self.yaw_rate = None
        self.yaw_rate_time = None
        self.pub = self.create_publisher(OdometryMsg, '/odom', 10)
        self.tf = TransformBroadcaster(self) if d['publish_tf'] else None
        self.create_subscription(JointState, d['wheel_speed_topic'], self.on_wheels, 10)
        if d['use_imu']:
            self.create_subscription(Imu, d['imu_topic'], self.on_imu, 10)

    def on_imu(self, msg):
        self.yaw_rate = msg.angular_velocity.z
        self.yaw_rate_time = self.get_clock().now()

    def on_wheels(self, msg):
        if len(msg.velocity) < 2:
            return
        stamp = Time.from_msg(msg.header.stamp)
        dt = 0.0 if self.last is None else (stamp - self.last).nanoseconds / 1e9
        self.last = stamp
        if not 0.0 <= dt <= self.d['max_dt']:
            dt = 0.0
        yaw_rate = None
        if self.yaw_rate_time is not None and \
                (self.get_clock().now() - self.yaw_rate_time).nanoseconds / 1e9 \
                < self.d['imu_timeout']:
            yaw_rate = self.yaw_rate
        r = self.d['wheel_radius']
        x, y, yaw = self.odom.update(msg.velocity[0] * r, msg.velocity[1] * r, dt, yaw_rate)
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        out = OdometryMsg()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.d['odom_frame']
        out.child_frame_id = self.d['base_frame']
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = qz, qw
        out.twist.twist.linear.x = self.odom.v
        out.twist.twist.angular.z = self.odom.w
        # dead reckoning on a skid-steer car: a rough, growing uncertainty is
        # not modelled; these say "do not trust this much"
        out.pose.covariance[0] = out.pose.covariance[7] = 0.05
        out.pose.covariance[35] = 0.2
        out.twist.covariance[0] = 0.01
        out.twist.covariance[35] = 0.1
        self.pub.publish(out)
        if self.tf is not None:
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = out.child_frame_id
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(OdometryNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
