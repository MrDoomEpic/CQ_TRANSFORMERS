"""Wheel encoder decoding (pure Python). Optional hardware, see encoder_node."""
import math

# quadrature: (previous AB, new AB) -> step; + when A leads B
_STEP = {(0, 2): 1, (2, 3): 1, (3, 1): 1, (1, 0): 1,
         (2, 0): -1, (3, 2): -1, (1, 3): -1, (0, 1): -1}


class QuadratureDecoder:
    """4x decoding of an A/B encoder; an impossible transition counts as an error."""

    def __init__(self, a=0, b=0):
        self.state = (a << 1) | b
        self.count = 0
        self.errors = 0

    def edge(self, channel, level):
        """channel 0 = A, 1 = B."""
        a, b = self.state >> 1, self.state & 1
        if channel == 0:
            a = int(level)
        else:
            b = int(level)
        new = (a << 1) | b
        if new != self.state:
            step = _STEP.get((self.state, new))
            if step is None:
                self.errors += 1
            else:
                self.count += step
            self.state = new


class PulseCounter:
    """Single-channel encoder: counts edges, the direction is supplied."""

    def __init__(self):
        self.count = 0
        self.direction = 1

    def edge(self, channel, level):
        self.count += self.direction


class WheelSpeed:
    """Counts -> wheel angle (rad) and angular speed (rad/s)."""

    def __init__(self, counts_per_rev, invert=False):
        self.scale = (-1.0 if invert else 1.0) * 2.0 * math.pi / counts_per_rev
        self.last_count = 0
        self.position = 0.0
        self.velocity = 0.0

    def update(self, count, dt):
        delta = (count - self.last_count) * self.scale
        self.last_count = count
        self.position += delta
        if dt > 0:
            self.velocity = delta / dt
        return self.position, self.velocity
