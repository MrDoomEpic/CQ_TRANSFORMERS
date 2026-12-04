"""Optional wheel encoder node: gpiod edge events -> /drive/wheel_speeds_measured.

Not needed (and not started) unless encoders are fitted. Publishes
sensor_msgs/JointState like the motor node's /drive/wheel_speeds, but
measured: position in rad, velocity in rad/s. Point the odometry at it with
`wheel_speed_topic:=/drive/wheel_speeds_measured`.

Parameters: encoder_left_pins / encoder_right_pins ([A, B], or [A] for a
single-channel encoder whose direction is taken from the applied duty),
encoder_counts_per_rev (edges per wheel revolution: 4 x lines for A/B,
2 x slots for a single channel), encoder_invert_left / _right, rate.
UNTESTED on hardware: no encoders are fitted yet.
"""
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from . import params as P
from .encoders import PulseCounter, QuadratureDecoder, WheelSpeed

ENCODER = {
    'encoder_left_pins': [5, 6],
    'encoder_right_pins': [19, 11],
    'encoder_counts_per_rev': 80.0,
    'encoder_invert_left': False,
    'encoder_invert_right': False,
    'rate': 50.0,
}


class EncoderNode(Node):
    def __init__(self):
        super().__init__('encoder_node')
        d = P.declare(self, ENCODER)
        self.lock = threading.Lock()
        self.rate = d['rate']
        pins, self.route, self.decoders, self.speeds = [], [], [], []
        for side in ('left', 'right'):
            side_pins = [int(p) for p in d[f'encoder_{side}_pins']]
            decoder = QuadratureDecoder() if len(side_pins) == 2 else PulseCounter()
            self.decoders.append(decoder)
            self.speeds.append(WheelSpeed(d['encoder_counts_per_rev'],
                                          d[f'encoder_invert_{side}']))
            self.route += [(decoder, ch) for ch in range(len(side_pins))]
            pins += side_pins
        from .gpio_inputs import GpioEdgeReader     # hardware only
        self.reader = GpioEdgeReader(pins, self.on_edge, consumer='car_drive-encoder')
        for (decoder, ch), level in zip(self.route, self.reader.levels()):
            if isinstance(decoder, QuadratureDecoder):
                decoder.state |= level << (1 - ch)
        self.reader.start()
        self.create_subscription(JointState, '/drive/wheel_speeds', self.on_applied, 10)
        self.pub = self.create_publisher(JointState, '/drive/wheel_speeds_measured', 10)
        self.create_timer(1.0 / self.rate, self.on_timer)

    def on_edge(self, index, level, t):         # reader thread
        decoder, channel = self.route[index]
        with self.lock:
            decoder.edge(channel, level)

    def on_applied(self, msg):
        with self.lock:
            for decoder, duty in zip(self.decoders, msg.effort):
                if isinstance(decoder, PulseCounter) and duty:
                    decoder.direction = 1 if duty > 0 else -1

    def on_timer(self):
        with self.lock:
            counts = [d.count for d in self.decoders]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_wheel', 'right_wheel']
        for speed, count in zip(self.speeds, counts):
            position, velocity = speed.update(count, 1.0 / self.rate)
            msg.position.append(position)
            msg.velocity.append(velocity)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EncoderNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.reader.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
