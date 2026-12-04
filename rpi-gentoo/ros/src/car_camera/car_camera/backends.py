"""Frame sources for the camera node. This module has no ROS and no hardware
imports; the picamera2 source lives in picamera2_backend.py and is imported
only when asked for.

A backend delivers frames with `read()`, which blocks until the next frame is
due (the backend paces itself at its frame rate).
"""
from dataclasses import dataclass, field
import os
import time

import cv2
import numpy as np

IMG_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


@dataclass
class Frame:
    bgr: np.ndarray          # HxWx3 uint8, or None when read(copy=False)
    stamp_ns: int            # time.monotonic_ns() of the exposure
    meta: dict = field(default_factory=dict)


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


class Backend:
    width: int
    height: int
    fps: float

    def start(self):
        pass

    def read(self, copy=True):
        """Next frame (blocking). copy=False: the caller will drop this frame,
        skip the pixel copy. None when the source has ended."""
        raise NotImplementedError

    def stop(self):
        pass

    def describe(self):
        return type(self).__name__


class _Paced(Backend):
    def __init__(self, width, height, fps):
        self.width, self.height, self.fps = int(width), int(height), float(fps)
        self._next = None

    def _wait(self):
        now = time.monotonic()
        if self._next is None or now - self._next > 1.0:
            self._next = now
        if self._next > now:
            time.sleep(self._next - now)
        self._next += 1.0 / self.fps

    def _fit(self, img):
        if img.shape[1] != self.width or img.shape[0] != self.height:
            shrink = img.shape[1] > self.width
            img = cv2.resize(img, (self.width, self.height), interpolation=cv2.INTER_AREA if shrink else cv2.INTER_LINEAR)
        return img


class SyntheticBackend(_Paced):
    """Colour bars, a moving disc and a frame counter."""

    def __init__(self, width=640, height=360, fps=15.0, label='cam'):
        super().__init__(width, height, fps)
        self.label, self.n = label, 0
        bars = [(255, 255, 255), (0, 255, 255), (255, 255, 0), (0, 255, 0), (255, 0, 255), (0, 0, 255), (255, 0, 0), (40, 40, 40)]
        self.base = np.zeros((self.height, self.width, 3), np.uint8)
        bw = self.width / len(bars)
        for i, c in enumerate(bars):
            self.base[:, int(i * bw):int((i + 1) * bw)] = c
        self.base[self.height // 2:] //= 3

    def read(self, copy=True):
        self._wait()
        self.n += 1
        if not copy:
            return Frame(None, time.monotonic_ns(), {'index': self.n})
        img = self.base.copy()
        x = int((self.n * 7) % self.width)
        cv2.circle(img, (x, self.height * 3 // 4), self.height // 10, (255, 255, 255), -1)
        cv2.putText(img, f'{self.label} {self.n}', (8, self.height - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        return Frame(img, time.monotonic_ns(), {'index': self.n})

    def describe(self):
        return f'synthetic pattern {self.width}x{self.height}@{self.fps:g}'


class FolderBackend(_Paced):
    """Images of a folder in name order, each shown `hold` frames, looping."""

    def __init__(self, path, width=640, height=360, fps=15.0, loop=True, hold=1):
        super().__init__(width, height, fps)
        self.path, self.loop, self.hold = path, loop, max(1, int(hold))
        if os.path.isdir(path):
            self.files = sorted(os.path.join(path, f) for f in os.listdir(path) if f.lower().endswith(IMG_EXT))
        else:
            self.files = [path]
        if not self.files:
            raise FileNotFoundError(f'no images in {path}')
        self.i = 0
        self._cache = (None, None)

    def read(self, copy=True):
        idx = self.i // self.hold
        if idx >= len(self.files):
            if not self.loop:
                return None
            self.i = idx = 0
        self._wait()
        self.i += 1
        f = self.files[idx]
        if not copy:
            return Frame(None, time.monotonic_ns(), {'file': f})
        if self._cache[0] != f:
            img = cv2.imread(f, cv2.IMREAD_COLOR)
            if img is None:
                raise OSError(f'cannot read {f}')
            self._cache = (f, self._fit(img))
        return Frame(self._cache[1].copy(), time.monotonic_ns(), {'file': f})

    def describe(self):
        return f'folder {self.path} ({len(self.files)} images) {self.width}x{self.height}@{self.fps:g}'


class VideoBackend(_Paced):
    """A video file (looping) or a V4L2 device number (laptop webcam)."""

    def __init__(self, path, width=640, height=360, fps=15.0, loop=True):
        super().__init__(width, height, fps)
        self.path, self.loop = path, loop
        self.cap = None

    def start(self):
        src = int(self.path) if str(self.path).isdigit() else self.path
        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            raise OSError(f'cannot open video {self.path}')

    def read(self, copy=True):
        self._wait()
        ok, img = self.cap.read()
        if not ok:
            if not self.loop or str(self.path).isdigit():
                return None
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, img = self.cap.read()
            if not ok:
                return None
        return Frame(self._fit(img) if copy else None, time.monotonic_ns(), {})

    def stop(self):
        if self.cap is not None:
            self.cap.release()

    def describe(self):
        return f'video {self.path} {self.width}x{self.height}@{self.fps:g}'


def picamera2_available():
    import importlib.util
    return importlib.util.find_spec('picamera2') is not None


def make_backend(kind, source, width, height, fps, label='cam', options=None):
    """kind: 'picamera2', 'folder', 'video', 'synthetic' or 'auto' (picamera2
    when importable, else synthetic). source: camera selector or path."""
    options = options or {}
    if kind == 'auto':
        kind = 'picamera2' if picamera2_available() else 'synthetic'
    if kind == 'picamera2':
        from .picamera2_backend import Picamera2Backend  # hardware import, on the car only
        return Picamera2Backend(source, width, height, fps, **options)
    if kind == 'folder':
        return FolderBackend(source, width, height, fps, hold=options.get('hold', 1))
    if kind == 'video':
        return VideoBackend(source, width, height, fps)
    if kind == 'synthetic':
        return SyntheticBackend(width, height, fps, label)
    raise ValueError(f'unknown camera backend {kind!r}')


def encode_jpeg(bgr, quality=80):
    """BGR image -> JPEG bytes; simplejpeg (libjpeg-turbo, releases the GIL) when
    installed, else OpenCV."""
    global _simplejpeg
    if _simplejpeg is None:
        try:
            import simplejpeg
            _simplejpeg = simplejpeg
        except ImportError:
            _simplejpeg = False
    if _simplejpeg:
        return _simplejpeg.encode_jpeg(np.ascontiguousarray(bgr), quality=int(quality), colorspace='BGR', colorsubsampling='420')
    ok, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    return buf.tobytes()


_simplejpeg = None
