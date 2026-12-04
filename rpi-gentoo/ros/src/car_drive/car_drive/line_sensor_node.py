"""IR line sensor node: gpiod edge events -> /line/front and /line/back.

Message: std_msgs/UInt8MultiArray, data[i] = 1 when channel i sees the line
(dark tape), 0 otherwise; channels ordered from the car's left (+y) to its
right, for both boards. Published on every (debounced) change and at
`publish_rate` Hz as a heartbeat.

Parameters: front_pins, back_pins (BCM GPIO, car left to right; default the
two 3-channel boards: front L, C, R = 23, 24, 25, back = 17, 27, 22),
front_line_is_high, back_line_is_high (polarity of the board's OUT over the
line), debounce_ms, bias (as_is | disabled | pull_up | pull_down),
publish_rate, polarity_warn_after (a board that reads "line" on all channels,
or on both outer ones only, for this long gets a warning: no tape does that).
"""
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import MultiArrayDimension, UInt8MultiArray

from . import params as P
from .line_logic import Debouncer, levels_to_bits, polarity_hint

LINE = {
    'front_line_is_high': True,
    'back_line_is_high': True,
    'debounce_ms': 3.0,
    'bias': 'as_is',
    'publish_rate': 20.0,
    'resync_period': 0.5,       # s, re-read the levels in case an edge was lost
    'polarity_warn_after': 3.0,     # s a board may look inverted before a warning (0: off)
}


def line_message(bits):
    msg = UInt8MultiArray()
    msg.layout.dim = [MultiArrayDimension(label='channel', size=len(bits), stride=len(bits))]
    msg.data = [int(b) for b in bits]
    return msg


class LineSensorNode(Node):
    def __init__(self):
        super().__init__('line_sensor_node')
        d = P.declare(self, {**P.CAR, **LINE})
        # data[i] of /line/<end> is the pin at <end>_pins[i]: car left to right
        self.boards = []        # (end, publisher, first index, count, line_is_high)
        pins = []
        for end in ('front', 'back'):
            board = [int(p) for p in d[f'{end}_pins']]
            self.boards.append((end, self.create_publisher(UInt8MultiArray, f'/line/{end}', 10),
                                len(pins), len(board), d[f'{end}_line_is_high']))
            pins += board
        if len(set(pins)) != len(pins):
            raise ValueError(f'front_pins and back_pins share a GPIO: {pins}')
        self.warn_after = d['polarity_warn_after']
        self.suspect = {}       # end -> (hint, since, last warning)
        self.lock = threading.Lock()
        self.resync_period = d['resync_period']
        self.next_resync = 0.0
        from .gpio_inputs import GpioEdgeReader     # hardware only
        self.reader = GpioEdgeReader(pins, self.on_edge, self.on_idle, bias=d['bias'],
                                     consumer='car_drive-line')
        self.debouncer = Debouncer(self.reader.levels(), d['debounce_ms'] / 1000.0)
        self.reader.start()
        self.create_timer(1.0 / d['publish_rate'], self.publish)
        self.get_logger().info(f'IR line sensors on GPIO {pins}, levels now '
                               f'{self.debouncer.stable}')

    def on_edge(self, index, level, t):         # reader thread
        with self.lock:
            self.debouncer.edge(index, level, t)

    def on_idle(self, now):                     # reader thread
        with self.lock:
            if now >= self.next_resync:
                self.next_resync = now + self.resync_period
                for i, level in enumerate(self.reader.levels()):
                    self.debouncer.edge(i, level, now)
            changed = self.debouncer.poll(now)
            deadline = self.debouncer.next_deadline()
        if changed:
            self.publish()
        return deadline

    def publish(self):
        with self.lock:
            levels = list(self.debouncer.stable)
            for end, pub, first, count, line_is_high in self.boards:
                bits = levels_to_bits(levels[first:first + count], line_is_high)
                pub.publish(line_message(bits))
                self.check_polarity(end, bits)

    def check_polarity(self, end, bits):
        """Warn when a board keeps reading something no tape can produce."""
        hint = polarity_hint(bits)
        now = time.monotonic()
        if hint is None or self.warn_after <= 0:
            self.suspect.pop(end, None)
            return
        old = self.suspect.get(end)
        if old is None or old[0] != hint:
            self.suspect[end] = (hint, now, -1e9)
        elif now - old[1] >= self.warn_after and now - old[2] >= 10.0:
            self.suspect[end] = (hint, old[1], now)
            self.get_logger().warning(f'{end} board reads {bits}: {hint}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LineSensorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.reader.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
