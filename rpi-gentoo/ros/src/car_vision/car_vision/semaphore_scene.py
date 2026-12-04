"""Python reproduction of the FPGA semaphore picture and a camera simulator.

`render_scene` draws exactly what fpga/src/semaphore/scene.v puts on the VGA
output (640x480, 12-bit colour): the background photo, the housing with three
lamps (one lit) and the pole.

`render_camera_view` shows that picture on a simulated monitor in a room and
photographs it with a simulated camera: perspective, monitor stretch, bezel,
black level, moire, refresh bands, bloom, exposure with clipping, white
balance and colour crosstalk, blur, noise, occluders and coloured
distractors. It is used to test the detector without the real hardware
(test/test_semaphore.py, tools in ../../../vision).

Only numpy and OpenCV; no ROS.
"""
from dataclasses import dataclass, field
import os

import cv2
import numpy as np

W, H = 640, 480
STATES = ('red', 'yellow', 'green')

# geometry, as in scene.v
CX = 320
CY = {'red': 110, 'yellow': 220, 'green': 330}
HX0, HX1, HY0, HY1, BW = 250, 390, 50, 390, 4
PX0, PX1 = 308, 332
R_CORE2, R_LAMP2, R_GLOW2 = 529, 2116, 2916

# colours (12-bit RGB words), as in scene.v: off, core, lens, glow
LAMP_RGB = {
    'red': (0x100, 0xF65, 0xF00, 0x811),
    'yellow': (0x110, 0xFE7, 0xFB0, 0x850),
    'green': (0x010, 0x8FA, 0x0E5, 0x063),
}

_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')
DEFAULT_BACKGROUND = os.path.join(_DATA, 'background.mem')


def _word_to_bgr(word):
    r, g, b = (word >> 8) & 15, (word >> 4) & 15, word & 15
    return (b * 17, g * 17, r * 17)  # a 4-bit VGA DAC level n is n/15 of full scale


def load_background(path=DEFAULT_BACKGROUND):
    """background.mem (320x240 12-bit words) -> 480x640x3 BGR uint8, as scene.v
    draws it (each stored pixel is 2x2 screen pixels)."""
    words = []
    with open(path) as f:
        for line in f:
            line = line.split('//')[0].strip()
            if line:
                words.append(int(line, 16))
    a = np.array(words, dtype=np.uint16).reshape(240, 320)
    bgr = np.stack([(a & 15), ((a >> 4) & 15), ((a >> 8) & 15)], axis=-1).astype(np.uint8) * 17
    return np.repeat(np.repeat(bgr, 2, axis=0), 2, axis=1)


def flat_background(bgr=(128, 128, 128)):
    return np.full((H, W, 3), bgr, np.uint8)


_BG_CACHE = {}


def render_scene(state, background=None):
    """The 640x480 VGA picture (BGR uint8). state: 'red', 'yellow', 'green' or
    None/'off' (no lamp lit; the FPGA never shows this, used for negatives)."""
    if background is None:
        if 'bg' not in _BG_CACHE:
            _BG_CACHE['bg'] = load_background()
        background = _BG_CACHE['bg']
    img = background.copy()
    yy, xx = np.mgrid[0:H, 0:W]
    in_house = (xx >= HX0) & (xx < HX1) & (yy >= HY0) & (yy < HY1)
    in_border = in_house & ((xx < HX0 + BW) | (xx >= HX1 - BW) | (yy < HY0 + BW) | (yy >= HY1 - BW))
    in_pole = (xx >= PX0) & (xx < PX1) & (yy >= HY1)
    # lowest priority first, so later assignments override like the if/else chain
    img[in_pole & (xx < PX0 + 6)] = _word_to_bgr(0x999)
    img[in_pole & (xx >= PX0 + 6)] = _word_to_bgr(0x666)
    img[in_house] = _word_to_bgr(0x222)
    img[in_border] = _word_to_bgr(0x555)
    for name in ('green', 'yellow', 'red'):  # reverse priority
        off, core, lens, glow = LAMP_RGB[name]
        d2 = (xx - CX) ** 2 + (yy - CY[name]) ** 2
        on = (state == name)
        if on:
            img[in_house & (d2 < R_GLOW2)] = _word_to_bgr(glow)
            img[in_house & (d2 < R_LAMP2)] = _word_to_bgr(lens)
            img[in_house & (d2 < R_CORE2)] = _word_to_bgr(core)
        else:
            img[in_house & (d2 < R_LAMP2)] = _word_to_bgr(off)
    return img


# ---------------------------------------------------------------------------
# camera simulation
# ---------------------------------------------------------------------------

@dataclass
class ViewParams:
    """One simulated photograph. All randomised by `random_view`."""
    out_size: tuple = (640, 360)      # camera frame (w, h)
    screen_w: float = 300.0           # width of the monitor picture in the frame, px
    stretch: float = 1.0              # monitor aspect / (4/3): 1.333 = stretched to 16:9
    yaw: float = 0.0                  # deg, rotation about the vertical axis
    pitch: float = 0.0                # deg
    roll: float = 0.0                 # deg
    center: tuple = (0.5, 0.5)        # monitor centre in the frame, fraction of w, h
    bezel: float = 0.03               # bezel width, fraction of screen width
    black_level: float = 0.01         # monitor black (linear, fraction of white)
    monitor_gain: float = 1.0         # monitor brightness (linear)
    exposure: float = 1.0             # camera gain on linear light
    wb: tuple = (1.0, 1.0, 1.0)       # camera B, G, R gains
    crosstalk: float = 0.06           # colour channel mixing
    saturation: float = 1.0
    bloom: float = 0.15               # veiling glare strength
    blur: float = 0.6                 # defocus sigma, px
    motion: int = 0                   # horizontal motion blur length, px
    noise: float = 2.0                # sensor noise sigma (8-bit units)
    moire: float = 0.0                # amplitude of the moire modulation
    bands: float = 0.0                # amplitude of the refresh bands
    ambient: float = 0.35             # room brightness (linear) of the surroundings
    room: str = 'wall'                # 'wall', 'clutter'
    distractors: int = 0              # coloured blobs in the room
    occluder: tuple = None            # (x0, y0, x1, y1) in scene pixels, drawn dark grey
    glare: float = 0.0                # reflection of a light on the screen


@dataclass
class ViewTruth:
    state: str
    lamp_xy: tuple                    # lit lamp centre in the frame (px), or None
    lamp_r: float                     # mean radius of the lit lamp in the frame, px
    housing_box: tuple                # (x0, y0, x1, y1) in the frame
    visible: bool                     # lit lamp fully inside the frame and not occluded
    params: ViewParams = field(repr=False, default=None)


def _srgb_to_lin(x):
    return np.power(x.astype(np.float32) / 255.0, 2.2)


def _lin_to_srgb(x):
    return (np.power(np.clip(x, 0, 1), 1 / 2.2) * 255.0 + 0.5).astype(np.uint8)


def _homography(p, rng=None):
    """Scene (640x480, plus bezel) -> frame homography from a pinhole model."""
    ow, oh = p.out_size
    sw = W * p.stretch  # displayed width in "scene units"; height stays H
    # monitor plane corners in its own metric frame (unit: scene px), centred
    f = 1.2 * ow       # focal length in px (about 45 deg HFOV; only the ratios matter)
    dist = f * sw / p.screen_w
    yaw, pitch, roll = np.radians([p.yaw, p.pitch, p.roll])
    Ry = np.array([[np.cos(yaw), 0, np.sin(yaw)], [0, 1, 0], [-np.sin(yaw), 0, np.cos(yaw)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(pitch), -np.sin(pitch)], [0, np.sin(pitch), np.cos(pitch)]])
    Rz = np.array([[np.cos(roll), -np.sin(roll), 0], [np.sin(roll), np.cos(roll), 0], [0, 0, 1]])
    R = Rz @ Rx @ Ry
    src = np.array([[0, 0], [W, 0], [W, H], [0, H]], np.float32)
    dst = []
    for x, y in src:
        P = R @ np.array([(x - W / 2) * p.stretch, y - H / 2, 0.0]) + np.array([0, 0, dist])
        dst.append([f * P[0] / P[2] + ow * p.center[0], f * P[1] / P[2] + oh * p.center[1]])
    return cv2.getPerspectiveTransform(src, np.array(dst, np.float32))


def _room(p, rng):
    ow, oh = p.out_size
    base = np.array([rng.uniform(0.5, 1.0), rng.uniform(0.5, 1.0), rng.uniform(0.5, 1.0)], np.float32)
    base = base / base.max() * p.ambient
    gy = np.linspace(rng.uniform(0.6, 1.0), rng.uniform(0.6, 1.0), oh, dtype=np.float32)[:, None, None]
    gx = np.linspace(rng.uniform(0.7, 1.0), rng.uniform(0.7, 1.0), ow, dtype=np.float32)[None, :, None]
    room = np.ones((oh, ow, 3), np.float32) * base * gy * gx
    if p.room == 'clutter':
        for _ in range(rng.integers(4, 12)):
            x0, y0 = rng.integers(0, ow), rng.integers(0, oh)
            w, h = rng.integers(20, ow // 2), rng.integers(20, oh // 2)
            col = rng.uniform(0.02, 1.0, 3).astype(np.float32) * p.ambient * 1.5
            cv2.rectangle(room, (int(x0), int(y0)), (int(x0 + w), int(y0 + h)), col.tolist(), -1)
    for _ in range(p.distractors):
        # saturated red / yellow / green / orange things lying around
        col = np.array([(0.02, 0.02, 0.9), (0.02, 0.6, 0.9), (0.05, 0.8, 0.1), (0.02, 0.25, 0.9),
                        (0.9, 0.9, 0.9)][rng.integers(0, 5)], np.float32)
        col = col * rng.uniform(0.3, 1.2)
        c = (int(rng.integers(0, ow)), int(rng.integers(0, oh)))
        r = int(rng.integers(4, 40))
        if rng.random() < 0.6:
            cv2.circle(room, c, r, col.tolist(), -1)
        else:
            cv2.rectangle(room, c, (c[0] + r * 2, c[1] + int(r * rng.uniform(0.5, 3))), col.tolist(), -1)
    return room


def render_camera_view(scene_bgr, state, p, rng=None):
    """Photograph `scene_bgr` (the 640x480 picture) as described by ViewParams.
    -> (frame BGR uint8, ViewTruth)"""
    rng = rng or np.random.default_rng(0)
    ow, oh = p.out_size
    scene = scene_bgr
    if p.occluder is not None:
        scene = scene.copy()
        x0, y0, x1, y1 = [int(v) for v in p.occluder]
        cv2.rectangle(scene, (x0, y0), (x1, y1), (70, 75, 80), -1)
    lin = _srgb_to_lin(scene) * p.monitor_gain
    lin = p.black_level + (1 - p.black_level) * lin
    if p.glare > 0:  # soft reflection of a lamp on the glass
        gx, gy = rng.uniform(0, W), rng.uniform(0, H)
        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        lin = lin + p.glare * np.exp(-((xx - gx) ** 2 + (yy - gy) ** 2) / (2 * 90.0 ** 2))[..., None]
    # bezel: black frame around the picture
    bz = int(round(p.bezel * W))
    padded = cv2.copyMakeBorder(lin, bz, bz, bz, bz, cv2.BORDER_CONSTANT, value=(0.012, 0.012, 0.012))
    Hm = _homography(p)
    T = np.array([[1, 0, -bz], [0, 1, -bz], [0, 0, 1]], np.float64)
    room = _room(p, rng)
    Hfull = Hm @ T
    # area-like sampling when the picture is much smaller than the scene
    scale = p.screen_w / W
    src = padded
    if scale < 0.5:
        k = int(1 / scale)
        k = k + 1 if k % 2 == 0 else k
        src = cv2.blur(padded, (k, k))
    warped = cv2.warpPerspective(src, Hfull, (ow, oh), flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
    mask = cv2.warpPerspective(np.ones(padded.shape[:2], np.float32), Hfull, (ow, oh),
                               flags=cv2.INTER_LINEAR)[..., None]
    if p.moire > 0:  # beat pattern between the monitor and sensor pixel grids
        yy, xx = np.mgrid[0:oh, 0:ow].astype(np.float32)
        ang = rng.uniform(0, np.pi)
        period = rng.uniform(3, 14)
        ph = (xx * np.cos(ang) + yy * np.sin(ang)) * 2 * np.pi / period
        mod = np.stack([np.sin(ph + rng.uniform(0, 2)), np.sin(ph), np.sin(ph - rng.uniform(0, 2))], -1)
        warped = warped * (1 + p.moire * mod)
    if p.bands > 0:  # backlight PWM against the rolling shutter
        yy = np.arange(oh, dtype=np.float32)[:, None, None]
        warped = warped * (1 + p.bands * np.sin(yy * 2 * np.pi / rng.uniform(25, 200) + rng.uniform(0, 6)))
    img = room * (1 - mask) + warped * mask
    img = img * p.exposure
    if p.bloom > 0:  # veiling glare around bright areas
        s = max(2.0, 0.035 * p.screen_w)
        img = img + p.bloom * cv2.GaussianBlur(img, (0, 0), s) + 0.5 * p.bloom * cv2.GaussianBlur(img, (0, 0), 3 * s)
    c = p.crosstalk
    M = np.array([[1 - 2 * c, c, c], [c, 1 - 2 * c, c], [c, c, 1 - 2 * c]], np.float32)
    img = img @ M.T
    img = img * np.array(p.wb, np.float32)
    if p.saturation != 1.0:
        g = img.mean(axis=2, keepdims=True)
        img = g + (img - g) * p.saturation
    if p.blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), p.blur)
    if p.motion > 1:
        img = cv2.blur(img, (int(p.motion), 1))
    out = np.power(np.clip(img, 0, 1), 1 / 2.2) * 255.0
    if p.noise > 0:
        out = out + rng.normal(0, p.noise, out.shape).astype(np.float32)
    out = np.clip(out + 0.5, 0, 255).astype(np.uint8)

    # ground truth
    def proj(pts):
        pts = np.array(pts, np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, Hm.astype(np.float32)).reshape(-1, 2)
    hq = proj([[HX0, HY0], [HX1, HY0], [HX1, HY1], [HX0, HY1]])
    hbox = (float(hq[:, 0].min()), float(hq[:, 1].min()), float(hq[:, 0].max()), float(hq[:, 1].max()))
    lamp_xy, lamp_r, visible = None, 0.0, False
    if state in CY:
        cy = CY[state]
        pts = proj([[CX, cy], [CX - 46, cy], [CX + 46, cy], [CX, cy - 46], [CX, cy + 46]])
        lamp_xy = (float(pts[0, 0]), float(pts[0, 1]))
        lamp_r = float((np.linalg.norm(pts[1] - pts[2]) + np.linalg.norm(pts[3] - pts[4])) / 4)
        inside = bool((pts[:, 0].min() >= 0) and (pts[:, 0].max() < ow) and (pts[:, 1].min() >= 0)
                      and (pts[:, 1].max() < oh))
        occl = False
        if p.occluder is not None:
            x0, y0, x1, y1 = p.occluder
            occl = not (x1 < CX - 46 or x0 > CX + 46 or y1 < cy - 46 or y0 > cy + 46)
        visible = inside and not occl
    return out, ViewTruth(state, lamp_xy, lamp_r, hbox, visible, p)


def random_view(rng, difficulty='normal', out_size=(640, 360)):
    """Random ViewParams. difficulty: 'easy' (frontal, clean), 'normal'
    (everything in a plausible range) or 'hard' (wide ranges, occluders)."""
    ow, oh = out_size
    p = ViewParams(out_size=out_size)
    if difficulty == 'easy':
        p.screen_w = rng.uniform(0.3, 0.9) * ow
        p.yaw, p.pitch, p.roll = rng.uniform(-10, 10), rng.uniform(-5, 5), rng.uniform(-2, 2)
        p.exposure = rng.uniform(0.8, 1.3)
        p.noise = 1.5
        p.center = (rng.uniform(0.4, 0.6), rng.uniform(0.4, 0.6))
        return p
    hard = difficulty == 'hard'
    p.screen_w = float(np.exp(rng.uniform(np.log(0.12 if hard else 0.16), np.log(1.3))) * ow)
    p.stretch = float(rng.choice([1.0, 1.0, 1.2, 4 / 3]))
    p.yaw = rng.uniform(-50, 50) if hard else rng.uniform(-35, 35)
    p.pitch = rng.uniform(-25, 25) if hard else rng.uniform(-15, 15)
    p.roll = rng.uniform(-8, 8) if hard else rng.uniform(-4, 4)
    p.center = (rng.uniform(0.2, 0.8), rng.uniform(0.25, 0.75))
    p.bezel = rng.uniform(0.01, 0.06)
    p.black_level = rng.uniform(0.002, 0.06 if hard else 0.03)
    p.monitor_gain = rng.uniform(0.5, 1.0)
    p.exposure = float(np.exp(rng.uniform(np.log(0.35 if hard else 0.5), np.log(5.0 if hard else 3.0))))
    lim = 0.35 if hard else 0.2
    p.wb = tuple(float(np.exp(rng.uniform(-lim, lim))) for _ in range(3))
    p.crosstalk = rng.uniform(0.0, 0.12 if hard else 0.08)
    p.saturation = rng.uniform(0.6, 1.3)
    p.bloom = rng.uniform(0.0, 0.5 if hard else 0.3)
    p.blur = rng.uniform(0.3, 3.0 if hard else 1.8)
    p.motion = int(rng.integers(0, 9 if hard else 5))
    p.noise = rng.uniform(0.5, 8.0 if hard else 4.0)
    p.moire = rng.uniform(0, 0.25 if hard else 0.12) if rng.random() < 0.6 else 0.0
    p.bands = rng.uniform(0, 0.3 if hard else 0.15) if rng.random() < 0.5 else 0.0
    p.ambient = float(np.exp(rng.uniform(np.log(0.02), np.log(0.9))))
    p.room = 'clutter' if rng.random() < 0.5 else 'wall'
    p.distractors = int(rng.integers(0, 6))
    p.glare = rng.uniform(0, 0.25) if (hard and rng.random() < 0.3) else 0.0
    if hard and rng.random() < 0.35:
        # something in front of the picture: a bar across part of the housing or screen
        if rng.random() < 0.5:
            y0 = rng.uniform(40, 400)
            p.occluder = (rng.uniform(0, 300), y0, rng.uniform(340, 640), y0 + rng.uniform(15, 70))
        else:
            x0 = rng.uniform(150, 480)
            p.occluder = (x0, rng.uniform(0, 200), x0 + rng.uniform(15, 60), rng.uniform(280, 480))
    return p
