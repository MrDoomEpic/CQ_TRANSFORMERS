"""Small helpers shared by the vision nodes."""
import numpy as np
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from vision_msgs.msg import Detection2D, ObjectHypothesisWithPose

ENDS = ('front', 'back')

# Newest frame only. Reliable, like the camera node's publisher: a 0.7 MB image
# is many UDP fragments under DDS and a best-effort reader loses whole frames
# when one fragment is dropped (measured: 15 Hz published, 10.5 Hz received).
# With keep-last 1 a slow reader still never holds the publisher back.
IMAGE_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)


class RateLimiter:
    """Lets events through at up to `rate` Hz on average. Works on a schedule
    rather than a minimum gap, so 15 Hz frames limited to 10 Hz give 10 Hz (not
    7.5), and frames arriving a little early are not dropped. rate <= 0: no limit."""

    def __init__(self, rate):
        self.period = 1.0 / rate if rate > 0 else 0.0
        self.due = 0.0

    def ready(self, now):
        if self.period <= 0:
            return True
        if now + min(0.2 * self.period, 0.01) < self.due:
            return False
        self.due = max(self.due, now - self.period) + self.period
        return True


def image_to_bgr(msg):
    """sensor_msgs/Image (bgr8 or rgb8) -> HxWx3 uint8 array (no copy for bgr8)."""
    if msg.encoding not in ('bgr8', 'rgb8'):
        raise ValueError(f'unsupported image encoding {msg.encoding!r}')
    a = np.frombuffer(msg.data, np.uint8)
    if msg.step == msg.width * 3:
        a = a.reshape(msg.height, msg.width, 3)
    else:
        a = a.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return a[..., ::-1].copy() if msg.encoding == 'rgb8' else a


def make_detection(header, class_id, score, x0, y0, x1, y1):
    d = Detection2D()
    d.header = header
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = class_id
    h.hypothesis.score = float(score)
    d.results.append(h)
    d.bbox.center.position.x = float(x0 + x1) / 2
    d.bbox.center.position.y = float(y0 + y1) / 2
    d.bbox.size_x = float(x1 - x0)
    d.bbox.size_y = float(y1 - y0)
    return d
