"""Sign and cardboard box detector (ONNX Runtime, CPU).

  in   /camera/{front,back}/image_raw
       /drive/active_end                 front | back: that camera gets the inferences
  out  /vision/detections                vision_msgs/Detection2DArray; header = source image header,
                                         class_id = class name from the model (`box`, `sign_<name>`),
                                         bbox in pixels of the camera image. Published for every
                                         processed frame, also when empty.

The camera of the leading end is processed at up to `max_rate`. With
`inactive_every_n` = N > 0 the other camera gets one inference after every N
of the leading one.
"""
import os
import signal
import time

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from .onnx_detector import OnnxDetector
from .ros_util import ENDS, IMAGE_QOS, RateLimiter, image_to_bgr, make_detection


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector_node')
        d = self.declare_parameter
        d('model_path', '')           # '' = <share>/car_vision/models/detector.onnx
        d('threads', 2)               # onnxruntime intra-op threads
        d('spin_threads', False)      # let idle onnxruntime threads busy-wait (faster, costs CPU)
        d('score_threshold', 0.45)
        d('iou_threshold', 0.5)
        d('max_detections', 20)
        d('max_rate', 10.0)           # Hz on the leading camera; 0 = as fast as frames arrive
        d('inactive_every_n', 0)      # 0 = never look at the other camera
        d('default_end', 'front')
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        path = g('model_path') or os.path.join(get_package_share_directory('car_vision'), 'models', 'detector.onnx')
        self.limiter = RateLimiter(float(g('max_rate')))
        self.every_n = int(g('inactive_every_n'))
        self.pub = self.create_publisher(Detection2DArray, '/vision/detections', 10)
        self.det = None
        if not os.path.exists(path):
            self.get_logger().error(f'model {path} not found: no detections will be published')
        else:
            self.det = OnnxDetector(path, threads=int(g('threads')), score_thr=float(g('score_threshold')),
                                    iou_thr=float(g('iou_threshold')), max_det=int(g('max_detections')),
                                    spin=bool(g('spin_threads')))
            self.get_logger().info(f'model {path}: input {self.det.w}x{self.det.h}, classes {self.det.names}'
                                   f'{" (int8)" if "quantized" in self.det.meta else ""}')
        self.end = None
        self.subs = {}
        self.since_inactive = 0
        self.n, self.t_sum, self.t_log = 0, 0.0, time.monotonic()
        self.create_subscription(String, '/drive/active_end', self._on_active_end, 10)
        end = g('default_end')
        self._select(end if end in ENDS else 'front')

    def _select(self, end):
        if end == self.end:
            return
        self.end = end
        self.since_inactive = 0
        wanted = set(ENDS) if self.every_n > 0 else {end}
        for e in list(self.subs):
            if e not in wanted:
                self.destroy_subscription(self.subs.pop(e))
        for e in wanted:
            if e not in self.subs:
                self.subs[e] = self.create_subscription(
                    Image, f'/camera/{e}/image_raw', lambda m, e=e: self._on_image(e, m), IMAGE_QOS)
        self.get_logger().info(f'leading camera: {end}')

    def _on_active_end(self, msg):
        if msg.data in ENDS:
            self._select(msg.data)

    def _on_image(self, end, msg):
        if self.det is None:
            return
        now = time.monotonic()
        if end == self.end:
            if not self.limiter.ready(now):
                return
            self.since_inactive += 1
        else:
            if self.every_n <= 0 or self.since_inactive < self.every_n:
                return
            self.since_inactive = 0
        try:
            img = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        dets = self.det.infer(img)
        arr = Detection2DArray()
        arr.header = msg.header
        for x0, y0, x1, y1, score, c in dets:
            arr.detections.append(make_detection(msg.header, self.det.names[c], score, x0, y0, x1, y1))
        self.pub.publish(arr)
        self.n += 1
        self.t_sum += time.monotonic() - now
        if now - self.t_log >= 10.0:
            self.get_logger().info(f'{self.n / (now - self.t_log):.1f} Hz, {1000 * self.t_sum / max(self.n, 1):.1f} ms/frame')
            self.n, self.t_sum, self.t_log = 0, 0.0, now


def main(args=None):
    cv2.setNumThreads(1)
    rclpy.init(args=args)
    node = None
    try:
        node = DetectorNode()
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
