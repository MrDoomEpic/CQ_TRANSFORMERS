"""Motor node: /cmd_vel -> skid-steer kinematics -> L298N duty per side.

Subscribes  /cmd_vel (geometry_msgs/Twist), /drive/estop (std_msgs/Bool)
Publishes   /drive/wheel_speeds (sensor_msgs/JointState): name [left_wheel,
            right_wheel], velocity = applied wheel speed in rad/s (what the
            duty stands for, after ramps and limits), effort = signed duty
            -1..1. The odometry and the simulator consume it.

The motors are switched off on every exit path: normal shutdown, Ctrl-C,
SIGTERM, SIGHUP and exceptions (backend.close(): EN duty 0, PWM disabled,
IN lines low). SIGKILL cannot be caught: the launch file respawns the node,
and opening the backend resets the PWM to duty 0.
"""
import atexit
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from . import params as P
from .backends import LEFT, RIGHT, SimBackend
from .motor_logic import MotorController


def make_backend(d):
    if d['backend'] == 'hardware':
        from .backends import Rp1L298nBackend
        return Rp1L298nBackend(pwm_frequency=d['pwm_frequency'],
                               invert=(d['invert_left'], d['invert_right']),
                               brake_duty=d['brake_duty'], duty_limit=d['max_duty'])
    if d['backend'] == 'sim':
        return SimBackend(d['sim_trace_file'])
    raise ValueError(f"backend must be 'hardware' or 'sim', not {d['backend']!r}")


class MotorNode(Node):
    def __init__(self):
        super().__init__('motor_node')
        d = P.declare(self, {**P.CAR, **P.MOTOR})
        self.wheel_radius = d['wheel_radius']
        self.controller = MotorController(P.geometry(d), *P.duty_maps(d), P.motor_config(d))
        self.backend = make_backend(d)
        self.status = None
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Bool, '/drive/estop', self.on_estop, 10)
        self.pub = self.create_publisher(JointState, '/drive/wheel_speeds', 10)
        self.timer = self.create_timer(1.0 / d['rate'], self.on_timer)
        self.get_logger().info(
            f"backend {d['backend']}, PWM {d['pwm_frequency']:.0f} Hz, max wheel speed "
            f"{d['max_wheel_speed']} m/s, min duty {d['min_duty']}")

    def on_cmd(self, msg):
        self.controller.set_command(msg.linear.x, msg.angular.z, time.monotonic())

    def on_estop(self, msg):
        self.controller.set_estop(msg.data)

    def on_timer(self):
        left, right = self.controller.update(time.monotonic())
        self.backend.set(LEFT, left.duty, left.brake)
        self.backend.set(RIGHT, right.duty, right.brake)
        if self.controller.status != self.status:
            self.status = self.controller.status
            self.get_logger().info(f'motor status: {self.status}')
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_wheel', 'right_wheel']
        msg.velocity = [left.speed / self.wheel_radius, right.speed / self.wheel_radius]
        msg.effort = [left.duty, right.duty]
        self.pub.publish(msg)

    def motors_off(self):
        self.backend.close()


def main(args=None):
    rclpy.init(args=args)
    # rclpy handles SIGINT and SIGTERM (spin returns); a hang-up exits likewise
    signal.signal(signal.SIGHUP, lambda *_: sys.exit(1))
    node = None
    code = 0
    try:
        node = MotorNode()
        atexit.register(node.motors_off)    # last resort; close() is idempotent
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except BaseException as e:      # noqa: B902 - report, switch off, then exit
        code = e.code if isinstance(e, SystemExit) else 1
        if not isinstance(e, SystemExit):
            import traceback
            traceback.print_exc()
    finally:
        if node is not None:
            node.motors_off()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
