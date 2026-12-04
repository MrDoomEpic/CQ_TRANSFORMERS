"""Semaphore node: colour of the traffic light seen by the leading camera.

  in   /camera/{front,back}/image_raw   (only the leading end is subscribed)
       /drive/active_end                std_msgs/String  front | back
  out  /vision/semaphore                std_msgs/String  red | yellow | green | none, every processed frame
       /vision/detections               vision_msgs/Detection2DArray, one `semaphore_<colour>` detection
                                        (bbox = housing, clipped to the image) when a colour is seen
       /vision/semaphore/debug/compressed  annotated JPEG, only while subscribed
"""
import signal
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from .ros_util import ENDS, IMAGE_QOS, RateLimiter, image_to_bgr, make_detection
from .semaphore import SemaphoreDetector, SemaphoreFilter, SemaphoreParams, draw_result


class SemaphoreNode(Node):
    def __init__(self):
        super().__init__('semaphore_node')
        d = self.declare_parameter
        defaults = SemaphoreParams()
        d('default_end', 'front')      # camera used until /drive/active_end is heard
        d('max_rate', 20.0)            # Hz; frames arriving faster are skipped. 0 = every frame
        d('filter_window', 3)          # majority vote over this many frames (1 = off)
        d('filter_min_votes', 2)
        d('publish_detections', True)
        names = ('proc_width', 'min_confidence', 'require_housing', 's_min', 'v_min', 'v_white',
                 'hue_max', 'hue_red', 'hue_yellow', 'hue_green', 'min_housing_score',
                 'colour_weight', 'conflict_colour_prob')
        for name in names:
            d(name, getattr(defaults, name))
        d('hue_sigma', [float(v) for v in defaults.hue_sigma])   # red, yellow, green
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        params = SemaphoreParams()
        for name in names:
            setattr(params, name, type(getattr(defaults, name))(g(name)))
        params.hue_sigma = tuple(float(v) for v in g('hue_sigma'))
        self.detector = SemaphoreDetector(params)
        self.filter = SemaphoreFilter(int(g('filter_window')), int(g('filter_min_votes')))
        self.limiter = RateLimiter(float(g('max_rate')))
        self.publish_detections = bool(g('publish_detections'))
        self.pub = self.create_publisher(String, '/vision/semaphore', 10)
        self.det_pub = self.create_publisher(Detection2DArray, '/vision/detections', 10)
        self.debug_pub = self.create_publisher(CompressedImage, '/vision/semaphore/debug/compressed', 1)
        self.sub = None
        self.end = None
        self.n, self.t_sum, self.t_det, self.t_log = 0, 0.0, 0.0, time.monotonic()
        self.create_subscription(String, '/drive/active_end', self._on_active_end, 10)
        end = g('default_end')
        self._select(end if end in ENDS else 'front')

    def _select(self, end):
        if end == self.end:
            return
        if self.sub is not None:
            self.destroy_subscription(self.sub)
        self.end = end
        self.filter.reset()
        self.sub = self.create_subscription(Image, f'/camera/{end}/image_raw', self._on_image, IMAGE_QOS)
        self.get_logger().info(f'watching the {end} camera')

    def _on_active_end(self, msg):
        if msg.data in ENDS:
            self._select(msg.data)

    def _on_image(self, msg):
        now = time.monotonic()
        if not self.limiter.ready(now):
            return
        try:
            img = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        t_det = time.monotonic()
        res = self.detector.detect(img)
        self.t_det += time.monotonic() - t_det
        colour = self.filter.update(res.colour)
        self.pub.publish(String(data=colour))
        if self.publish_detections and res.colour != 'none' and res.colour == colour:
            h, w = img.shape[:2]
            x0, y0, x1, y1 = res.housing_box
            x0, y0, x1, y1 = max(x0, 0.0), max(y0, 0.0), min(x1, float(w)), min(y1, float(h))
            if x1 > x0 and y1 > y0:
                arr = Detection2DArray()
                arr.header = msg.header
                arr.detections.append(make_detection(msg.header, f'semaphore_{colour}', res.confidence, x0, y0, x1, y1))
                self.det_pub.publish(arr)
        if self.debug_pub.get_subscription_count() > 0:
            ok, buf = cv2.imencode('.jpg', draw_result(img, res), [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                cm = CompressedImage()
                cm.header, cm.format, cm.data = msg.header, 'jpeg', buf.tobytes()
                self.debug_pub.publish(cm)
        self.n += 1
        self.t_sum += time.monotonic() - now
        if now - self.t_log >= 10.0:
            self.get_logger().info(f'{self.n / (now - self.t_log):.1f} Hz, {1000 * self.t_det / max(self.n, 1):.1f} ms detect, '
                                   f'{1000 * self.t_sum / max(self.n, 1):.1f} ms callback, {self.end} camera: {colour}')
            self.n, self.t_sum, self.t_det, self.t_log = 0, 0.0, 0.0, now


def main(args=None):
    cv2.setNumThreads(1)   # small images: threads only add overhead and steal cores
    rclpy.init(args=args)
    node = None
    try:
        node = SemaphoreNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():   # a publish that raced with shutdown is not an error
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
