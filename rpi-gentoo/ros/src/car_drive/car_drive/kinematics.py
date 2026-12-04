"""Differential (skid-steer) drive kinematics and the speed <-> duty map.

Pure Python, no ROS: used by the motor node, the odometry and the simulator.
Conventions: REP-103, v m/s (+ toward the front camera), w rad/s (CCW +),
wheel speeds are linear speeds of the wheel contact point in m/s.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DriveGeometry:
    track_width: float          # m, left to right wheel centre lines
    wheel_radius: float         # m
    skid_factor: float = 1.0    # effective track = track_width * skid_factor

    @property
    def effective_track(self):
        """Track width a slip-free differential drive would need to turn alike.

        A four-wheel skid-steer car drags its wheels sideways in a turn, so it
        turns slower than (vr - vl) / track_width: skid_factor >= 1.
        """
        return self.track_width * self.skid_factor


def twist_to_wheels(geom, v, w):
    """(v, w) -> (left, right) wheel speeds in m/s."""
    half = geom.effective_track / 2.0
    return v - w * half, v + w * half


def wheels_to_twist(geom, left, right):
    """(left, right) wheel speeds in m/s -> (v, w)."""
    return (left + right) / 2.0, (right - left) / geom.effective_track


def limit_wheels(left, right, max_speed):
    """Scale both speeds so neither exceeds max_speed (keeps the curvature)."""
    top = max(abs(left), abs(right))
    if top > max_speed > 0.0:
        k = max_speed / top
        return left * k, right * k
    return left, right


@dataclass(frozen=True)
class DutyMap:
    """Wheel speed (m/s) <-> signed PWM duty (-1..1) for one side.

    duty = min_duty + (1 - min_duty) * gain * |speed| / max_wheel_speed
    min_duty is the duty at which the wheels just start to turn (deadband
    compensation); gain trims a side that is weaker (> 1) or stronger (< 1).
    """

    max_wheel_speed: float      # m/s at 100 % duty (gain 1)
    min_duty: float = 0.0
    gain: float = 1.0
    max_duty: float = 1.0
    zero_speed: float = 1e-4    # m/s, below this the output is exactly 0

    def duty(self, speed):
        if abs(speed) < self.zero_speed or not math.isfinite(speed):
            return 0.0
        f = abs(speed) / self.max_wheel_speed * self.gain
        d = self.min_duty + (1.0 - self.min_duty) * f
        return math.copysign(min(d, self.max_duty, 1.0), speed)

    def speed(self, duty):
        """Inverse of duty(): the speed this duty is expected to give."""
        d = min(abs(duty), 1.0)
        if d <= self.min_duty or self.gain <= 0.0:
            return 0.0
        f = (d - self.min_duty) / (1.0 - self.min_duty)
        return math.copysign(f * self.max_wheel_speed / self.gain, duty)
