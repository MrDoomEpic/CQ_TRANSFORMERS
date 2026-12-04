"""2D kinematic simulator node (laptop): stands in for the car's hardware.

Consumes    /drive/wheel_speeds (the duty the motor node applies with its
            simulated backend), /odom (only to place the odom frame in RViz)
Publishes   /line/front, /line/back (as the line sensor node does),
            /vision/semaphore and /vision/detections (boxes) if
            simulate_vision, /sim/ground_truth (nav_msgs/Odometry, frame map),
            /sim/markers (tape, boxes, car), TF map -> odom
"""
import math
import time

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt8MultiArray
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from . import params as P
from .course import Course
from .line_sensor_node import line_message
from .sim_core import sim_params, SimWorld


class SimNode(Node):
    def __init__(self):
        super().__init__('sim_node')
        d = P.declare(self, {**P.CAR, **P.SIM})
        self.d = d
        path = d['course_file'] or P.share_file('config', 'course_zigzag.yaml')
        self.course = Course.load(path)
        self.world = SimWorld(self.course, sim_params(d))
        self.duty = (0.0, 0.0)
        self.duty_time = -math.inf
        self.last_step = time.monotonic()
        self.last_bits = {}
        self.odom_pose = (0.0, 0.0, 0.0)
        self.line_pub = {end: self.create_publisher(UInt8MultiArray, f'/line/{end}', 10)
                         for end in ('front', 'back')}
        self.truth_pub = self.create_publisher(Odometry, '/sim/ground_truth', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sim/markers', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointState, '/drive/wheel_speeds', self.on_wheels, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(1.0 / d['sim_rate'], self.on_step)
        self.create_timer(0.05, self.on_publish)
        self.create_timer(1.0, self.publish_markers)
        if d['simulate_vision']:
            self.sem_pub = self.create_publisher(String, '/vision/semaphore', 10)
            self.det_pub = self.create_publisher(Detection2DArray, '/vision/detections', 10)
            self.create_timer(0.1, self.on_vision)
        self.get_logger().info(f'course {path}, boards with '
                               f'{len(self.world.sensors["front"])}/'
                               f'{len(self.world.sensors["back"])} channels')

    def on_wheels(self, msg):
        if len(msg.effort) >= 2:
            self.duty = (msg.effort[0], msg.effort[1])
            self.duty_time = time.monotonic()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.odom_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                          2.0 * math.atan2(q.z, q.w))

    def on_step(self):
        now = time.monotonic()
        dt = min(now - self.last_step, 0.05)
        self.last_step = now
        duty = self.duty if now - self.duty_time < 0.5 else (0.0, 0.0)
        self.world.step(dt, *duty)
        for end in ('front', 'back'):
            bits = self.world.read_line(end)
            if bits != self.last_bits.get(end):
                self.last_bits[end] = bits
                self.line_pub[end].publish(line_message(bits))

    def on_publish(self):
        w = self.world
        stamp = self.get_clock().now().to_msg()
        for end, bits in self.last_bits.items():       # heartbeat
            self.line_pub[end].publish(line_message(bits))
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = w.x, w.y
        msg.pose.pose.orientation.z = math.sin(w.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(w.yaw / 2.0)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = w.v, w.w
        self.truth_pub.publish(msg)
        # map -> odom such that base_link (via the odometry) sits at the true pose
        ox, oy, oyaw = self.odom_pose
        yaw = w.yaw - oyaw
        c, s = math.cos(yaw), math.sin(yaw)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = w.x - (c * ox - s * oy)
        t.transform.translation.y = w.y - (s * ox + c * oy)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(t)

    def on_vision(self):
        w = self.world
        self.sem_pub.publish(String(data=self.course.semaphore(w.t)))
        for end in ('front', 'back'):
            msg = Detection2DArray()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f'camera_{end}_optical'
            for class_id, cx, cy, width, height in w.detect_boxes(end):
                det = Detection2D()
                det.header = msg.header
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = class_id
                hyp.hypothesis.score = 1.0
                det.results.append(hyp)
                det.bbox.center.position.x, det.bbox.center.position.y = cx, cy
                det.bbox.size_x, det.bbox.size_y = width, height
                msg.detections.append(det)
            self.det_pub.publish(msg)

    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        out = MarkerArray()

        def marker(ident, kind, frame, rgba, scale):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, frame
            m.ns, m.id, m.type, m.action = 'sim', ident, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            out.markers.append(m)
            return m

        tape = marker(0, Marker.LINE_LIST, 'map', (0.05, 0.05, 0.05, 1.0),
                      (self.course.tape_width, 0.0, 0.0))
        for line in self.course.lines:
            for a, b in zip(line[:-1], line[1:]):
                tape.points += [Point(x=float(a[0]), y=float(a[1])),
                                Point(x=float(b[0]), y=float(b[1]))]
        body = marker(1, Marker.CUBE, 'base_link', (0.2, 0.5, 0.9, 0.6),
                      (self.d['wheelbase'] + 2 * self.d['wheel_radius'],
                       self.d['track_width'], 0.04))
        body.pose.position.z = 0.03
        nose = marker(2, Marker.ARROW, 'base_link', (0.9, 0.2, 0.2, 1.0), (0.08, 0.015, 0.015))
        nose.pose.position.z = 0.06
        dots = marker(3, Marker.SPHERE_LIST, 'base_link', (1.0, 0.8, 0.0, 1.0),
                      (0.008, 0.008, 0.008))
        for board in self.world.sensors.values():
            dots.points += [Point(x=float(x), y=float(y)) for x, y in board]
        for i, box in enumerate(self.course.boxes):
            m = marker(10 + i, Marker.CUBE, 'map', (0.7, 0.5, 0.3, 1.0),
                       (box.size, box.size, box.size))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = box.x, box.y, box.size / 2
            if self.world.t >= box.until:
                m.action = Marker.DELETE
        self.marker_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(SimNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
