"""picamera2 (libcamera) source for the Camera Module 3 (imx708). Imported
only on the car. No ROS imports, so it can be tried with plain Python:

    python3 -m car_camera.picamera2_backend            # list cameras
    python3 -m car_camera.picamera2_backend --camera i2c@88000 --frames 60 --save /tmp/f.jpg

The ISP scales to the requested size in hardware and delivers BGR; the only
CPU work per frame is one copy out of the DMA buffer.
"""
import time

from .backends import Backend, Frame

AWB_MODES = {'auto': 0, 'incandescent': 1, 'tungsten': 2, 'fluorescent': 3, 'indoor': 4, 'daylight': 5, 'cloudy': 6}
AF_MODES = {'manual': 0, 'auto': 1, 'continuous': 2}
# imx708 sensor modes: full field of view 2x2 binned, or the faster centre crop
SENSOR_MODES = {'full': (2304, 1296), 'crop': (1536, 864)}
META_KEYS = ('ExposureTime', 'AnalogueGain', 'DigitalGain', 'ColourGains', 'ColourTemperature', 'LensPosition', 'Lux')


def list_cameras():
    from picamera2 import Picamera2
    return Picamera2.global_camera_info()


def find_camera(selector):
    """selector: index ('0'), or any part of the libcamera id, e.g. 'i2c@88000'.
    -> picamera2 camera number"""
    infos = list_cameras()
    sel = str(selector)
    if sel.isdigit():
        for i in infos:
            if i['Num'] == int(sel):
                return i['Num']
    else:
        hits = [i for i in infos if sel in i['Id']]
        if len(hits) == 1:
            return hits[0]['Num']
        if len(hits) > 1:
            raise LookupError(f'camera selector {sel!r} matches several cameras: {[i["Id"] for i in hits]}')
    raise LookupError(f'no camera matches {sel!r}; present: {[i["Id"] for i in infos]}')


def build_controls(fps, ae_enable=True, exposure_time_us=0, analogue_gain=0.0, ev=0.0, flicker_period_us=0,
                   awb_mode='auto', colour_gains=(0.0, 0.0), af_mode='manual', lens_position=0.7,
                   extra=None, **_):
    """Parameter values -> libcamera control dict (plain names and numbers)."""
    c = {'FrameRate': float(fps)}
    if ae_enable:
        c['AeEnable'] = True
        c['ExposureValue'] = float(ev)
        if flicker_period_us > 0:
            c['AeFlickerMode'] = 1
            c['AeFlickerPeriod'] = int(flicker_period_us)
    else:
        c['AeEnable'] = False
        c['ExposureTime'] = int(exposure_time_us) if exposure_time_us > 0 else 10000
        c['AnalogueGain'] = float(analogue_gain) if analogue_gain > 0 else 2.0
    gains = tuple(float(g) for g in colour_gains)
    if len(gains) == 2 and gains[0] > 0 and gains[1] > 0:
        c['ColourGains'] = gains          # fixed white balance (this turns AWB off)
    else:
        if awb_mode not in AWB_MODES:
            raise ValueError(f'awb_mode {awb_mode!r}: use one of {sorted(AWB_MODES)} or set colour_gains')
        c['AwbEnable'] = True
        c['AwbMode'] = AWB_MODES[awb_mode]
    if af_mode not in AF_MODES:
        raise ValueError(f'af_mode {af_mode!r}: use one of {sorted(AF_MODES)}')
    c['AfMode'] = AF_MODES[af_mode]
    if af_mode == 'manual':
        c['LensPosition'] = float(lens_position)   # dioptres: 0 = infinity, 1 = 1 m, 2 = 0.5 m
    c.update(extra or {})
    return c


class Picamera2Backend(Backend):
    def __init__(self, camera, width=640, height=360, fps=15.0, sensor_mode='full', rotate_180=False,
                 buffer_count=4, **control_params):
        self.camera, self.width, self.height, self.fps = camera, int(width), int(height), float(fps)
        self.sensor_mode, self.rotate_180, self.buffer_count = sensor_mode, rotate_180, buffer_count
        self.controls = build_controls(fps, **control_params)
        self.cam = None
        self.info = {}

    def start(self):
        from picamera2 import Picamera2
        from libcamera import Transform
        num = find_camera(self.camera)
        self.info = next(i for i in list_cameras() if i['Num'] == num)
        self.cam = Picamera2(num)
        if self.sensor_mode in SENSOR_MODES:
            size = SENSOR_MODES[self.sensor_mode]
        else:
            size = tuple(int(v) for v in str(self.sensor_mode).lower().split('x'))
        available = set(self.cam.camera_controls)
        controls = {k: v for k, v in self.controls.items() if k == 'FrameRate' or k in available}
        cfg = self.cam.create_video_configuration(
            main={'size': (self.width, self.height), 'format': 'RGB888'},   # "RGB888" is B,G,R in memory
            sensor={'output_size': size, 'bit_depth': 10},
            transform=Transform(hflip=self.rotate_180, vflip=self.rotate_180),
            controls=controls, buffer_count=self.buffer_count, queue=False)
        self.cam.configure(cfg)
        self.cam.start()

    def read(self, copy=True):
        req = self.cam.capture_request()
        try:
            md = req.get_metadata()
            img = req.make_array('main') if copy else None
        finally:
            req.release()
        stamp = md.get('SensorTimestamp') or time.monotonic_ns()
        return Frame(img, int(stamp), {k: md[k] for k in META_KEYS if k in md})

    def set_controls(self, controls):
        self.cam.set_controls(controls)

    def stop(self):
        if self.cam is not None:
            try:
                self.cam.stop()
            finally:
                self.cam.close()
                self.cam = None

    def describe(self):
        return (f'picamera2 {self.info.get("Model", "?")} {self.info.get("Id", self.camera)} '
                f'{self.width}x{self.height}@{self.fps:g} sensor {self.sensor_mode}')


def main():
    import argparse
    import json
    ap = argparse.ArgumentParser(description='List the cameras, or grab frames from one and print timing and metadata.')
    ap.add_argument('--camera', help='index or part of the libcamera id')
    ap.add_argument('--size', default='640x360')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--sensor-mode', default='full')
    ap.add_argument('--frames', type=int, default=45)
    ap.add_argument('--save', help='write the last frame here (jpg/png)')
    a = ap.parse_args()
    if a.camera is None:
        for i in list_cameras():
            print(i['Num'], i['Model'], i['Id'])
        return
    w, h = (int(v) for v in a.size.split('x'))
    b = Picamera2Backend(a.camera, w, h, a.fps, a.sensor_mode)
    b.start()
    print(b.describe())
    try:
        f = None
        for _ in range(10):
            b.read(copy=False)
        t0 = time.monotonic()
        for _ in range(a.frames):
            f = b.read()
        dt = time.monotonic() - t0
        print(f'{a.frames / dt:.1f} fps, frame {f.bgr.shape}, metadata {json.dumps(f.meta)}')
        if a.save:
            import cv2
            cv2.imwrite(a.save, f.bgr)
    finally:
        b.stop()


if __name__ == '__main__':
    main()
