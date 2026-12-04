"""Dead-reckoning odometry for the skid-steer car (pure Python)."""
import math

from .kinematics import wheels_to_twist


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class Odometry:
    """Integrates wheel speeds (m/s) into a planar pose.

    The wheel speeds are the applied setpoints (no encoders) or measured
    ones (encoders); a yaw rate from an IMU replaces the wheel-derived one
    when given. The skid factor of the geometry accounts for turn slip.
    """

    def __init__(self, geom):
        self.geom = geom
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0

    def update(self, left, right, dt, yaw_rate=None):
        v, w = wheels_to_twist(self.geom, left, right)
        if yaw_rate is not None:
            w = yaw_rate
        if dt > 0.0:
            mid = self.yaw + w * dt / 2.0
            self.x += v * math.cos(mid) * dt
            self.y += v * math.sin(mid) * dt
            self.yaw = wrap_angle(self.yaw + w * dt)
        self.v, self.w = v, w
        return self.x, self.y, self.yaw
