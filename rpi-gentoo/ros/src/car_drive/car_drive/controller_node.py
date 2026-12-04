"""Drive controller node: the state machine of controller.py on ROS topics.

Subscribes  /line/front, /line/back (std_msgs/UInt8MultiArray), /odom,
            /vision/semaphore (std_msgs/String), /vision/detections
            (vision_msgs/Detection2DArray), /drive/estop (std_msgs/Bool)
Publishes   /cmd_vel (only while driving: in IDLE and DONE the topic is left
            to teleop), /drive/active_end, /drive/state
Services    /drive/start, /drive/stop (std_srvs/Trigger)
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8MultiArray
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray

from . import params as P
from .controller import BACK, DONE, DriveController, FRONT, IDLE


class ControllerNode(Node):
    def __init__(self):
        super().__init__('drive_controller')
        d = P.declare(self, {**P.CAR, **P.CONTROLLER, **P.CONTROLLER_NODE})
        self.d = d
        self.ctrl = DriveController(P.controller_params(d),
                                    on_event=self.on_event)
        self.autostart = d['autostart']
        self.was_driving = False
        self.last_state = None
        self.last_status = 0.0
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.end_pub = self.create_publisher(String, '/drive/active_end', 10)
        self.state_pub = self.create_publisher(String, '/drive/state', 10)
        self.create_subscription(UInt8MultiArray, '/line/front',
                                 lambda m: self.ctrl.set_line(FRONT, m.data, self.now()), 10)
        self.create_subscription(UInt8MultiArray, '/line/back',
                                 lambda m: self.ctrl.set_line(BACK, m.data, self.now()), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/vision/semaphore',
                                 lambda m: self.ctrl.set_semaphore(m.data, self.now()), 10)
        self.create_subscription(Detection2DArray, '/vision/detections',
                                 self.on_detections, 10)
        self.create_subscription(Bool, '/drive/estop',
                                 lambda m: self.ctrl.set_estop(m.data), 10)
        self.create_service(Trigger, '/drive/start', self.on_start)
        self.create_service(Trigger, '/drive/stop', self.on_stop)
        self.create_timer(1.0 / d['rate'], self.on_timer)

    def on_event(self, text):
        if text.startswith(('not starting', 'done: all channels')):
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    @staticmethod
    def now():
        return time.monotonic()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.ctrl.set_odom(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, self.now())

    def on_detections(self, msg):
        frame = msg.header.frame_id
        end = FRONT if frame == self.d['front_frame'] else \
            BACK if frame == self.d['back_frame'] else None
        dets = [(det.results[0].hypothesis.class_id, det.bbox.center.position.x,
                 det.bbox.center.position.y, det.bbox.size_x, det.bbox.size_y)
                for det in msg.detections if det.results]
        self.ctrl.set_detections(end, dets, self.now())

    def on_start(self, request, response):
        response.success = self.ctrl.start()
        response.message = self.ctrl.state if response.success else \
            'refused: the IR boards read what no tape can (see the log): check *_line_is_high'
        return response

    def on_stop(self, request, response):
        self.autostart = False
        self.ctrl.stop()
        response.success, response.message = True, self.ctrl.state
        return response

    def on_timer(self):
        now = self.now()
        ctrl = self.ctrl
        if self.autostart and ctrl.base == IDLE and ctrl.pose is not None \
                and ctrl.line[FRONT] is not None and ctrl.line[BACK] is not None:
            self.autostart = False      # one attempt; after a refusal use /drive/start
            ctrl.start()
        v, w = ctrl.step(now)
        driving = ctrl.base not in (IDLE, DONE)
        if driving or self.was_driving:     # one last zero when driving ends
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(v), float(w)
            self.cmd_pub.publish(cmd)
        self.was_driving = driving
        if ctrl.state != self.last_state or now - self.last_status >= 0.2:
            self.last_state, self.last_status = ctrl.state, now
            self.state_pub.publish(String(data=ctrl.state))
            self.end_pub.publish(String(data=ctrl.active_end))


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(ControllerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
