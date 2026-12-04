"""Traffic light (semaphore) detector for the FPGA VGA scene. No training data.

The semaphore is a picture on a monitor: a dark housing (140x340 scene pixels)
with a grey border, three lamps of radius 46 at 110 px spacing, exactly one of
them lit (red on top, yellow in the middle, green at the bottom), on a pole,
in front of a photo.

Method, per frame:
 1. shrink to `proc_width`, light blur, HSV;
 2. candidates: connected blobs of "lit" pixels (bright and saturated in a
    red..green hue; holes are filled, since an over-exposed lamp has a white
    core with a coloured rim);
 3. for each candidate and each hypothesis "this is the top / middle / bottom
    lamp", predict where the housing rectangle must be (from the blob size,
    for a few bloom factors, separately in x and y so a stretched or obliquely
    seen monitor still fits) and measure the edge contrast dark-inside /
    brighter-outside on its four sides with an integral image;
 4. colour evidence from the hue of the blob's coloured pixels;
 5. combine position and colour evidence; a blob without a housing around it
    is rejected (a red ball is not a semaphore).

Position is the stronger cue (it survives white balance and exposure errors);
colour decides when the housing ends are out of the frame or hidden.

Only numpy and OpenCV; no ROS.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

COLOURS = ('red', 'yellow', 'green')

# scene geometry relative to the lit lamp centre, in scene pixels (see scene.v)
_R = 46.0
_HALF_W = 70.0
_TOP = (-60.0, -170.0, -280.0)     # housing top edge for lamp index 0, 1, 2
_BOT = (280.0, 170.0, 60.0)        # housing bottom edge


@dataclass
class SemaphoreParams:
    proc_width: int = 640          # frames wider than this are shrunk first
    blur: int = 3                  # Gaussian kernel (0 = off)
    s_min: int = 70                # min saturation of a lit pixel (0..255)
    v_min: int = 110               # min value of a lit pixel
    v_white: int = 245             # clipped pixel (any saturation)
    hue_max: int = 98              # lit hues: H <= hue_max or H >= hue_wrap (OpenCV H, 0..180)
    hue_wrap: int = 160
    levels: tuple = ((0, 0), (40, 40), (80, 80))  # extra (saturation, value) thresholds for blobs
    erosions: tuple = (1, 2)       # also look for blobs after eroding the mask by this many px
    close_edge: float = 0.1        # side contrast needed when the housing ends are out of the frame
    close_height_frac: float = 0.2  # ... and the blob must be at least this tall (fraction of the frame)
    min_diameter: float = 5.0      # smallest blob (px at proc scale) considered
    max_height_frac: float = 0.7   # largest blob height, fraction of the frame height
    max_candidates: int = 12
    bloom_factors: tuple = (0.9, 1.0, 1.1, 1.2, 1.32, 1.45, 1.6)  # blob size / lamp size
    # hue prototypes (OpenCV H) and tolerance per colour
    hue_red: float = 178.0
    hue_yellow: float = 24.0
    hue_green: float = 68.0
    hue_sigma: tuple = (9.0, 9.0, 16.0)
    colour_weight: float = 1.0     # exponent of the colour likelihood
    geo_temperature: float = 0.05  # softmax temperature of the position evidence
    min_housing_score: float = 0.07  # weighted edge contrast needed to accept a housing
    min_edge: float = 0.04         # contrast of one housing edge that counts as present
    max_inside_ratio: float = 0.8   # housing interior brightness / lamp brightness
    min_confidence: float = 0.55   # below this the answer is 'none'
    conflict_colour_prob: float = 0.05  # reject when the hue gives the lamp chosen by position less than this
    require_housing: bool = True


@dataclass
class SemaphoreResult:
    colour: str = 'none'           # 'red', 'yellow', 'green' or 'none'
    confidence: float = 0.0
    lamp_box: tuple = None         # (x0, y0, x1, y1) lit lamp, pixels of the input image
    housing_box: tuple = None      # (x0, y0, x1, y1) estimated housing, may exceed the image
    geo_probs: tuple = None        # position evidence for red, yellow, green
    colour_probs: tuple = None     # hue evidence
    housing_score: float = 0.0
    candidates: int = 0
    debug: dict = field(default_factory=dict, repr=False)


def _rect_mean(ii, x0, y0, x1, y1, w, h, min_inside=0.6):
    """Mean of the rectangle from an integral image; None if less than
    `min_inside` of it lies inside the image."""
    area = (x1 - x0) * (y1 - y0)
    if area <= 0:
        return None
    cx0, cy0 = int(round(max(x0, 0))), int(round(max(y0, 0)))
    cx1, cy1 = int(round(min(x1, w))), int(round(min(y1, h)))
    if cx1 <= cx0 or cy1 <= cy0:
        return None
    inside = (cx1 - cx0) * (cy1 - cy0)
    if inside < min_inside * area:
        return None
    s = ii[cy1, cx1] - ii[cy0, cx1] - ii[cy1, cx0] + ii[cy0, cx0]
    return float(s) / inside


def _contrast(outer, inner):
    if outer is None or inner is None:
        return None
    return (outer - inner) / (outer + inner + 16.0)


def _mean2(a, b):
    if a is None:
        return b
    if b is None:
        return a
    return 0.5 * (a + b)


class SemaphoreDetector:
    def __init__(self, params=None):
        self.p = params or SemaphoreParams()

    # -- geometry ---------------------------------------------------------
    def _housing_fit(self, ii, w, h, cx, cy, bw, bh, lamp_v):
        """Edge evidence for the three hypotheses -> list of 3 dicts.

        The blob is larger than the lamp by an unknown bloom factor, and not
        by the same factor in x and y (the glow is cut off by the housing
        sides), so the horizontal scale is fitted first on the left/right
        edges, then the vertical scale together with the lamp index on the
        top/bottom edges."""
        ya, yb = cy - 0.45 * bh, cy + 0.45 * bh
        lr = None
        for g in self.p.bloom_factors:
            ux = bw / (2 * _R * g)   # frame px per scene px, horizontally
            li = _rect_mean(ii, cx - 67 * ux, ya, cx - 57 * ux, yb, w, h)
            ri = _rect_mean(ii, cx + 57 * ux, ya, cx + 67 * ux, yb, w, h)
            e_l = _contrast(_rect_mean(ii, cx - 92 * ux, ya, cx - 76 * ux, yb, w, h), li)
            e_r = _contrast(_rect_mean(ii, cx + 76 * ux, ya, cx + 92 * ux, yb, w, h), ri)
            s = sum(-0.05 if e is None else e for e in (e_l, e_r))
            if lr is None or s > lr[0]:
                lr = (s, ux, e_l, e_r, _mean2(li, ri))
        _, ux, e_l, e_r, in_lr = lr
        if e_l is None or e_r is None or min(e_l, e_r) < self.p.min_edge:
            return None   # no dark housing side next to the blob: not a lamp (cheap early exit)
        best = [None, None, None]
        for g in self.p.bloom_factors:
            uy = bh / (2 * _R * g)
            if not 0.45 < uy / ux < 1.6:
                continue
            for k in range(3):
                top, bot = cy + _TOP[k] * uy, cy + _BOT[k] * uy
                # inside corners (clear of the lit lamp when it is the end lamp)
                t_in = _mean2(_rect_mean(ii, cx - 63 * ux, top + 5 * uy, cx - 38 * ux, top + 20 * uy, w, h),
                              _rect_mean(ii, cx + 38 * ux, top + 5 * uy, cx + 63 * ux, top + 20 * uy, w, h))
                t_out = _rect_mean(ii, cx - 63 * ux, top - 22 * uy, cx + 63 * ux, top - 6 * uy, w, h)
                b_in = _mean2(_rect_mean(ii, cx - 63 * ux, bot - 20 * uy, cx - 38 * ux, bot - 5 * uy, w, h),
                              _rect_mean(ii, cx + 38 * ux, bot - 20 * uy, cx + 63 * ux, bot - 5 * uy, w, h))
                b_out = _rect_mean(ii, cx - 63 * ux, bot + 6 * uy, cx + 63 * ux, bot + 22 * uy, w, h)
                e_t, e_b = _contrast(t_out, t_in), _contrast(b_out, b_in)
                # the other two lamps must be dark
                col = []
                for j in range(3):
                    if j != k:
                        yc = cy + (j - k) * 110 * uy
                        col.append(_rect_mean(ii, cx - 30 * ux, yc - 30 * uy, cx + 30 * ux, yc + 30 * uy, w, h, 0.5))
                col = [c for c in col if c is not None]
                sides = [(e_t, 0.3), (e_b, 0.3), (e_l, 0.2), (e_r, 0.2)]
                n_valid = sum(1 for e, _ in sides if e is not None)
                n_tb = (e_t is not None) + (e_b is not None)
                score = sum((0.08 if e is None else max(min(e, 0.6), -0.3)) * wgt for e, wgt in sides)
                inside_vals = [v for v in (t_in, b_in, in_lr) if v is not None] + col
                inside = float(np.mean(inside_vals)) if inside_vals else 255.0
                if col:  # something bright where a lamp should be dark
                    score -= 0.5 * max(0.0, max(col) / max(lamp_v, 1.0) - 0.6)
                cand = dict(score=score, g=g, ux=ux, uy=uy, n_valid=n_valid, n_tb=n_tb, inside=inside,
                            edges=(e_t, e_b, e_l, e_r), box=(cx - _HALF_W * ux, top, cx + _HALF_W * ux, bot))
                if best[k] is None or score > best[k]['score']:
                    best[k] = cand
        return best

    # -- colour -----------------------------------------------------------
    def _colour_probs(self, hsv, lit_colour, x0, y0, x1, y1):
        roi_h = hsv[y0:y1, x0:x1, 0]
        m = lit_colour[y0:y1, x0:x1] > 0
        n = int(m.sum())
        if n < 4:
            return np.ones(3) / 3, n, None
        hh = roi_h[m].astype(np.float32) * (np.pi / 90.0)
        wgt = hsv[y0:y1, x0:x1, 1][m].astype(np.float32)
        ang = np.arctan2((np.sin(hh) * wgt).sum(), (np.cos(hh) * wgt).sum())
        hue = (ang * 90.0 / np.pi) % 180.0
        protos = (self.p.hue_red, self.p.hue_yellow, self.p.hue_green)
        ll = []
        for proto, sig in zip(protos, self.p.hue_sigma):
            d = abs(hue - proto)
            d = min(d, 180.0 - d)
            ll.append(-0.5 * (d / sig) ** 2)
        ll = np.array(ll)
        pr = np.exp(ll - ll.max())
        pr = pr / pr.sum()
        # never let colour alone veto: floor
        pr = 0.97 * pr + 0.01
        return pr, n, float(hue)

    # -- main -------------------------------------------------------------
    def detect(self, bgr):
        p = self.p
        H0, W0 = bgr.shape[:2]
        scale = 1.0
        img = bgr
        if W0 > p.proc_width:
            scale = p.proc_width / W0
            img = cv2.resize(bgr, (p.proc_width, int(round(H0 * scale))), interpolation=cv2.INTER_AREA)
        if p.blur >= 3:
            img = cv2.GaussianBlur(img, (p.blur, p.blur), 0)
        h, w = img.shape[:2]
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        vch = hsv[..., 2]

        def lit_mask(ds, dv):   # 0/255
            lo_s, lo_v = min(p.s_min + ds, 255), min(p.v_min + dv, 255)
            return cv2.inRange(hsv, (0, lo_s, lo_v), (p.hue_max, 255, 255)) | \
                cv2.inRange(hsv, (p.hue_wrap, lo_s, lo_v), (180, 255, 255))

        lit_colour = lit_mask(0, 0)
        # Blobs of coloured lit pixels, at several thresholds: at the lowest a
        # small lamp can merge with saturated parts of the photo next to the
        # housing (trees under the green lamp, sky over the red one); a higher
        # one cuts it loose. White pixels alone never start a candidate (windows
        # and room lamps are white); an over-exposed lamp is a coloured ring
        # around a white core, which still has the right bounding box, hence
        # the low fill threshold.
        res = SemaphoreResult()
        white = cv2.inRange(vch, p.v_white, 255)
        cands = []
        min_area = 0.5 * p.min_diameter ** 2
        kernel = np.ones((3, 3), np.uint8)
        closed0 = cv2.morphologyEx(lit_colour, cv2.MORPH_CLOSE, kernel)
        passes = [(closed0, 0)]
        for ds, dv in p.levels[1:]:
            passes.append((cv2.morphologyEx(lit_mask(ds, dv), cv2.MORPH_CLOSE, kernel), 0))
        for e in p.erosions:   # cuts thin bridges between a small lamp and its surroundings
            passes.append((cv2.erode(closed0, np.ones((2 * e + 1, 2 * e + 1), np.uint8)), e))
        for mask, grow in passes:
            n, _, stats, _ = cv2.connectedComponentsWithStatsWithAlgorithm(mask, 8, cv2.CV_16U, cv2.CCL_BBDT)
            for i in range(1, n):
                x, y, bw, bh, area = (int(v) for v in stats[i])
                if grow:
                    area = int(area * (bw + 2 * grow) * (bh + 2 * grow) / (bw * bh))
                    x, y = max(x - grow, 0), max(y - grow, 0)
                    bw, bh = min(bw + 2 * grow, w - x), min(bh + 2 * grow, h - y)
                if bw < p.min_diameter or bh < p.min_diameter or area < min_area:
                    continue
                if bh > p.max_height_frac * h or not (0.33 < bw / bh < 3.0):
                    continue
                if area < 0.2 * bw * bh:
                    continue
                if area < 0.5 * bw * bh:      # a disc fills 0.785 of its box; count the clipped core
                    filled = cv2.countNonZero(closed0[y:y + bh, x:x + bw] | white[y:y + bh, x:x + bw])
                    if filled < 0.5 * bw * bh:
                        continue
                dup = False
                for _, x2, y2, bw2, bh2 in cands:
                    iw = min(x + bw, x2 + bw2) - max(x, x2)
                    ih = min(y + bh, y2 + bh2) - max(y, y2)
                    if iw > 0 and ih > 0 and iw * ih > 0.7 * max(bw * bh, bw2 * bh2):
                        dup = True
                        break
                if not dup:
                    cands.append((area, x, y, bw, bh))
        res.candidates = len(cands)
        if not cands:
            return res
        cands.sort(reverse=True)
        cands = cands[:p.max_candidates]
        ii = cv2.integral(vch)
        best_total = None
        for area, x, y, bw, bh in cands:
            cx, cy = x + bw / 2.0, y + bh / 2.0
            lamp_v = float(cv2.mean(vch[y:y + bh, x:x + bw])[0])
            fits = self._housing_fit(ii, w, h, cx, cy, float(bw), float(bh), lamp_v)
            if fits is None or any(f is None for f in fits):
                continue
            cprobs, ncol, hue = self._colour_probs(hsv, lit_colour, x, y, x + bw, y + bh)
            gs = np.array([f['score'] for f in fits])
            gp = np.exp((gs - gs.max()) / p.geo_temperature)
            gp = gp / gp.sum()
            post = gp * cprobs ** p.colour_weight
            post = post / post.sum()
            k = int(np.argmax(post))
            fit = fits[k]
            # position says one lamp, a clearly different hue says another: not
            # the semaphore (e.g. the red lorry in the background photo next to
            # the dark monitor bezel). A mild colour cast does not trigger this.
            if cprobs[int(np.argmax(gp))] < p.conflict_colour_prob and float(cprobs.max()) > 0.9:
                continue
            e_lr = [e for e in fit['edges'][2:] if e is not None]
            n_pos = sum(1 for e in fit['edges'] if e is not None and e >= p.min_edge)
            # the housing sides next to the lit lamp are always there if it is a
            # semaphore, and its top or bottom end must be seen
            e_tb = [e for e in fit['edges'][:2] if e is not None]
            dark = fit['inside'] <= p.max_inside_ratio * lamp_v
            housing_ok = (fit['score'] >= p.min_housing_score and n_pos >= 3
                          and len(e_lr) == 2 and min(e_lr) >= p.min_edge
                          and len(e_tb) >= 1 and max(e_tb) >= p.min_edge and dark)
            if not housing_ok and not e_tb and len(e_lr) == 2 and min(e_lr) >= p.close_edge \
                    and bh >= p.close_height_frac * h and fit['inside'] <= 0.6 * lamp_v:
                housing_ok = True   # very close: only the housing sides are in the frame, colour decides
            if p.require_housing and not housing_ok:
                continue
            # confidence: posterior, reduced when the housing evidence is thin
            quality = min(1.0, max(0.0, fit['score']) / 0.15)
            if fit['n_tb'] == 0:
                quality *= 0.8
            conf = float(post[k]) * (0.5 + 0.5 * quality)
            total = conf * (0.5 + min(fit['score'], 0.5))
            if best_total is None or total > best_total:
                best_total = total
                inv = 1.0 / scale
                res.colour = COLOURS[k]
                res.confidence = conf
                res.lamp_box = (x * inv, y * inv, (x + bw) * inv, (y + bh) * inv)
                res.housing_box = tuple(float(v) * inv for v in fit['box'])
                res.geo_probs = tuple(float(v) for v in gp)
                res.colour_probs = tuple(float(v) for v in cprobs)
                res.housing_score = float(fit['score'])
                res.debug = dict(hue=hue, fit=fit, lamp_v=lamp_v)
        if res.confidence < p.min_confidence:
            res.debug['rejected'] = res.colour
            res.colour = 'none'
        return res


class SemaphoreFilter:
    """Majority vote over the last `window` frames; 'none' unless a colour has
    at least `min_votes`. Removes single-frame glitches at the cost of
    (min_votes - 1) frames of delay."""

    def __init__(self, window=3, min_votes=2):
        self.window, self.min_votes = max(1, window), max(1, min_votes)
        self.hist = []

    def reset(self):
        self.hist = []

    def update(self, colour):
        self.hist.append(colour)
        self.hist = self.hist[-self.window:]
        best, votes = 'none', 0
        for c in COLOURS:
            v = self.hist.count(c)
            if v > votes:
                best, votes = c, v
        return best if votes >= self.min_votes else 'none'


def draw_result(bgr, res):
    """Annotated copy for debugging."""
    out = bgr.copy()
    col = {'red': (0, 0, 255), 'yellow': (0, 220, 255), 'green': (0, 255, 0), 'none': (200, 200, 200)}[res.colour]
    if res.housing_box and res.colour != 'none':
        x0, y0, x1, y1 = [int(round(v)) for v in res.housing_box]
        cv2.rectangle(out, (x0, y0), (x1, y1), col, 2)
    if res.lamp_box and res.colour != 'none':
        x0, y0, x1, y1 = [int(round(v)) for v in res.lamp_box]
        cv2.rectangle(out, (x0, y0), (x1, y1), (255, 255, 255), 1)
    cv2.putText(out, f'{res.colour} {res.confidence:.2f}', (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
    return out
