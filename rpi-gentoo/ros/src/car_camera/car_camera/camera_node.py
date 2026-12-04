"""Camera node: publishes the front and the back camera.

  /camera/<end>/image_raw             sensor_msgs/Image, bgr8
  /camera/<end>/image_raw/compressed  sensor_msgs/CompressedImage, jpeg (encoded only while someone subscribes)
  /camera/<end>/camera_info           sensor_msgs/CameraInfo (only with a calibration file)
  frame_id camera_<end>_optical

One capture thread per camera. The camera of the end that is not leading
(/drive/active_end) is published at `idle_fps` to save CPU for the vision
nodes. Sources: picamera2 on the car; a folder of images, a video file or a
synthetic pattern on the laptop (see backends.py).
"""
import json
import signal
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

from .backends import RateLimiter, encode_jpeg, make_backend, picamera2_available

ENDS = ('front', 'back')


def load_camera_info(path, width, height):
    """ROS camera calibration YAML -> CameraInfo scaled to width x height."""
    import yaml
    with open(path) as f:
        y = yaml.safe_load(f)
    sx, sy = width / y['image_width'], height / y['image_height']
    info = CameraInfo()
    info.width, info.height = width, height
    info.distortion_model = y.get('distortion_model', 'plumb_bob')
    info.d = [float(v) for v in y['distortion_coefficients']['data']]
    k = [float(v) for v in y['camera_matrix']['data']]
    k[0], k[2], k[4], k[5] = k[0] * sx, k[2] * sx, k[4] * sy, k[5] * sy
    info.k = k
    info.r = [float(v) for v in y.get('rectification_matrix', {}).get('data', [1, 0, 0, 0, 1, 0, 0, 0, 1])]
    p = [float(v) for v in y.get('projection_matrix', {}).get('data', [k[0], 0, k[2], 0, 0, k[4], k[5], 0, 0, 0, 1, 0])]
    p[0], p[2], p[3], p[5], p[6], p[7] = p[0] * sx, p[2] * sx, p[3] * sx, p[5] * sy, p[6] * sy, p[7] * sy
    info.p = p
    return info


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        d = self.declare_parameter
        d('backend', 'auto')            # auto | picamera2 | folder | video | synthetic
        d('front_camera', 'i2c@80000')  # picamera2: index or part of the libcamera id; '' = no such camera
        d('back_camera', 'i2c@88000')
        d('front_source', '')           # folder / video backends: path
        d('back_source', '')
        d('front_rotate_180', False)
        d('back_rotate_180', False)
        d('front_camera_info_file', '')
        d('back_camera_info_file', '')
        d('width', 640)
        d('height', 360)
        d('fps', 15.0)
        d('idle_fps', 5.0)              # rate of the camera that is not leading; 0 = same as fps
        d('sensor_mode', 'full')        # full (2304x1296 binned, whole field of view) | crop (1536x864) | WxH
        d('jpeg_quality', 80)
        d('jpeg_fps', 10.0)             # max rate of the compressed topic; 0 = every frame
        d('publish_raw', True)
        d('publish_compressed', True)
        d('reliable', True)
        d('folder_hold', 1)             # folder backend: frames per image
        # exposure / colour / focus (picamera2)
        d('ae_enable', True)
        d('exposure_time_us', 0)
        d('analogue_gain', 0.0)
        d('ev', 0.0)
        d('flicker_period_us', 0)
        d('awb_mode', 'auto')
        d('colour_gains', [0.0, 0.0])
        d('af_mode', 'manual')
        d('lens_position', 0.7)
        d('extra_controls', '')         # JSON dict of further libcamera controls
        d('log_metadata_period', 10.0)  # s; 0 = never

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.width, self.height, self.fps = int(g('width')), int(g('height')), float(g('fps'))
        self.idle_fps = float(g('idle_fps'))
        self.jpeg_quality, self.jpeg_fps = int(g('jpeg_quality')), float(g('jpeg_fps'))
        self.pub_raw, self.pub_jpeg = bool(g('publish_raw')), bool(g('publish_compressed'))
        self.log_period = float(g('log_metadata_period'))
        kind = g('backend')
        if kind == 'auto':
            kind = 'picamera2' if picamera2_available() else 'synthetic'
        extra = json.loads(g('extra_controls')) if g('extra_controls') else {}
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE if g('reliable') else ReliabilityPolicy.BEST_EFFORT)
        self.active_end = None          # unknown until /drive/active_end says so: both at full rate
        self.create_subscription(String, '/drive/active_end', self._on_active_end, 10)
        self.running = True
        self.cams = {}
        for end in ENDS:
            source = g(f'{end}_camera') if kind == 'picamera2' else g(f'{end}_source')
            if kind in ('picamera2', 'folder', 'video') and not source:
                self.get_logger().info(f'{end} camera: not configured, skipped')
                continue
            options = dict(sensor_mode=g('sensor_mode'), rotate_180=bool(g(f'{end}_rotate_180')),
                           ae_enable=bool(g('ae_enable')), exposure_time_us=int(g('exposure_time_us')),
                           analogue_gain=float(g('analogue_gain')), ev=float(g('ev')),
                           flicker_period_us=int(g('flicker_period_us')), awb_mode=g('awb_mode'),
                           colour_gains=tuple(g('colour_gains')), af_mode=g('af_mode'),
                           lens_position=float(g('lens_position')), extra=extra) if kind == 'picamera2' \
                else dict(hold=int(g('folder_hold')))
            try:
                backend = make_backend(kind, source, self.width, self.height, self.fps, end, options)
                backend.start()
            except Exception as e:  # one broken camera must not take the other down
                self.get_logger().error(f'{end} camera ({kind} {source!r}) failed to start: {e}')
                continue
            info = None
            if g(f'{end}_camera_info_file'):
                info = load_camera_info(g(f'{end}_camera_info_file'), self.width, self.height)
            cam = dict(
                backend=backend, info=info, frame_id=f'camera_{end}_optical',
                raw=self.create_publisher(Image, f'/camera/{end}/image_raw', qos),
                jpeg=self.create_publisher(CompressedImage, f'/camera/{end}/image_raw/compressed', qos),
                info_pub=self.create_publisher(CameraInfo, f'/camera/{end}/camera_info', qos) if info else None)
            cam['thread'] = threading.Thread(target=self._capture_loop, args=(end, cam), daemon=True, name=f'cam_{end}')
            self.cams[end] = cam
            self.get_logger().info(f'{end} camera: {backend.describe()}')
        if not self.cams:
            raise RuntimeError('no camera could be started')
        for cam in self.cams.values():
            cam['thread'].start()

    def _on_active_end(self, msg):
        if msg.data in ENDS and msg.data != self.active_end:
            self.active_end = msg.data
            self.get_logger().info(f'leading end: {msg.data}')

    def _capture_loop(self, end, cam):
        backend = cam['backend']
        last_pub = 0.0
        jpeg_limit = RateLimiter(self.jpeg_fps)
        n_pub, t_rate = 0, time.monotonic()
        last_log = t_rate
        while self.running and rclpy.ok():
            # decide before reading whether this frame will be used: a dropped
            # frame costs no pixel copy
            now = time.monotonic()
            idle = self.active_end is not None and self.active_end != end and self.idle_fps > 0
            period = 1.0 / self.idle_fps if idle else 0.0
            want = now + 1.0 / self.fps - last_pub >= period - 0.5 / self.fps   # the frame arrives one period from now
            try:
                frame = backend.read(copy=want)
            except Exception as e:
                if self.running:
                    self.get_logger().error(f'{end} camera read failed: {e}')
                break
            if frame is None:
                self.get_logger().info(f'{end} camera: source ended')
                break
            if not want or frame.bgr is None:
                continue
            now = time.monotonic()
            last_pub = now
            # stamp = exposure time expressed on the ROS clock
            age = min(max(time.monotonic_ns() - frame.stamp_ns, 0), 500_000_000)
            stamp = (self.get_clock().now() - rclpy.duration.Duration(nanoseconds=age)).to_msg()
            img = frame.bgr
            try:
                if self.pub_raw:
                    msg = Image()
                    msg.header.stamp, msg.header.frame_id = stamp, cam['frame_id']
                    msg.height, msg.width = img.shape[0], img.shape[1]
                    msg.encoding, msg.is_bigendian, msg.step = 'bgr8', 0, img.shape[1] * 3
                    msg.data = np.ascontiguousarray(img).tobytes()
                    cam['raw'].publish(msg)
                if cam['info_pub'] is not None:
                    cam['info'].header.stamp, cam['info'].header.frame_id = stamp, cam['frame_id']
                    cam['info_pub'].publish(cam['info'])
                if self.pub_jpeg and cam['jpeg'].get_subscription_count() > 0 and jpeg_limit.ready(now):
                    cmsg = CompressedImage()
                    cmsg.header.stamp, cmsg.header.frame_id = stamp, cam['frame_id']
                    cmsg.format = 'jpeg'
                    cmsg.data = encode_jpeg(img, self.jpeg_quality)
                    cam['jpeg'].publish(cmsg)
            except Exception as e:
                if self.running and rclpy.ok():
                    self.get_logger().error(f'{end} camera publish failed: {e}')
                break
            n_pub += 1
            if self.log_period > 0 and now - last_log >= self.log_period:
                rate = n_pub / max(now - t_rate, 1e-6)
                n_pub, t_rate, last_log = 0, now, now
                meta = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in frame.meta.items() if k != 'file'}
                self.get_logger().info(f'{end}: {rate:.1f} Hz{" (idle)" if idle else ""} {meta if meta else ""}')

    def shutdown(self):
        self.running = False
        for cam in self.cams.values():
            cam['thread'].join(timeout=2.0)
            try:
                cam['backend'].stop()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():   # a publish that raced with shutdown is not an error
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
