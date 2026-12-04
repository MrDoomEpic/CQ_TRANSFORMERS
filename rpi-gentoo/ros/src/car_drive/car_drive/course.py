"""Course map for the simulator: tape polylines, boxes, a semaphore.

YAML format (metres, world frame, x right / y up in RViz):
    tape_width: 0.019
    start: {x: 0.15, y: 0.0, yaw_deg: 0.0}
    lines:                      # polylines of tape
      - [[0.0, 0.0], [0.8, 0.0], [0.2, 0.3]]
    route: 0                    # index of the polyline the car should drive (tests)
    semaphore: {green_after: 3.0}       # s of red after the start; omit for none
    boxes:                      # optional obstacles seen by the cameras
      - {x: 0.5, y: 0.0, size: 0.08, until: 12.0}   # removed at t = until
"""
from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class Box:
    x: float
    y: float
    size: float = 0.08
    until: float = math.inf


@dataclass
class Course:
    lines: list
    tape_width: float = 0.019
    start: tuple = (0.0, 0.0, 0.0)
    route: int = 0
    green_after: float = None
    boxes: list = field(default_factory=list)

    def __post_init__(self):
        a, b = [], []
        for line in self.lines:
            pts = np.asarray(line, dtype=float)
            a.append(pts[:-1])
            b.append(pts[1:])
        self._a = np.concatenate(a)
        self._ab = np.concatenate(b) - self._a
        self._len2 = np.maximum((self._ab ** 2).sum(axis=1), 1e-12)

    @classmethod
    def from_dict(cls, d):
        s = d.get('start') or {}
        sem = d.get('semaphore') or {}
        return cls(lines=d['lines'], tape_width=float(d.get('tape_width', 0.019)),
                   start=(float(s.get('x', 0.0)), float(s.get('y', 0.0)),
                          math.radians(float(s.get('yaw_deg', 0.0)))),
                   route=int(d.get('route', 0)),
                   green_after=sem.get('green_after'),
                   boxes=[Box(float(b['x']), float(b['y']), float(b.get('size', 0.08)),
                              float(b.get('until', math.inf)))
                          for b in d.get('boxes') or []])

    @classmethod
    def load(cls, path):
        import yaml
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f))

    def distance(self, points):
        """Distance of each point (N x 2) to the nearest tape centre line."""
        p = np.atleast_2d(np.asarray(points, dtype=float))[:, None, :]
        ap = p - self._a[None]
        t = np.clip((ap * self._ab[None]).sum(axis=2) / self._len2[None], 0.0, 1.0)
        d = ap - t[..., None] * self._ab[None]
        return np.sqrt((d ** 2).sum(axis=2)).min(axis=1)

    def on_tape(self, points):
        return self.distance(points) <= self.tape_width / 2.0

    def waypoints(self):
        """The corners and the end of the route (its first point is the start side)."""
        return [tuple(p) for p in self.lines[self.route]][1:]

    def semaphore(self, t):
        if self.green_after is None:
            return 'none'
        return 'green' if t >= self.green_after else 'red'


def route_progress(trace, waypoints, tol):
    """How many waypoints the (x, y) trace passed within `tol`, in order."""
    reached = 0
    for x, y in trace:
        while reached < len(waypoints) and \
                math.hypot(x - waypoints[reached][0], y - waypoints[reached][1]) <= tol:
            reached += 1
    return reached
