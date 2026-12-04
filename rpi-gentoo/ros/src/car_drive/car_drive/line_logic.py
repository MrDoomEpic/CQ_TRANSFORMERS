"""IR line sensor helpers: debounce, polarity, line position.

Message convention of /line/front and /line/back (std_msgs/UInt8MultiArray):
data[i] is 1 when channel i sees the line (dark tape), else 0. Channels are
ordered from the car's left (+y of base_link) to its right, for both boards.
"""
import math


def line_offset(bits):
    """Normalised lateral position of the line under a board.

    +1 = under the leftmost channel (car left, +y), -1 = rightmost, 0 =
    centred; None when no channel sees the line. A single-channel board
    gives 0.0 or None.
    """
    n = len(bits)
    active = [i for i, b in enumerate(bits) if b]
    if not active:
        return None
    if n == 1:
        return 0.0
    half = (n - 1) / 2.0
    return (half - sum(active) / len(active)) / half


def track_line(bits, last=None):
    """Position of the tape we are following, and how many channels it covers.

    The dark channels are grouped into runs of neighbours; the run nearest to
    `last` (the previous position, default: the centre) is our tape, so a
    second tape coming in from the side does not pull the position over.
    Returns (normalised offset as line_offset() or None, channels in the run).
    """
    n = len(bits)
    runs, start = [], None
    for i in range(n + 1):
        on = i < n and bits[i]
        if on and start is None:
            start = i
        elif not on and start is not None:
            runs.append((start, i - 1))
            start = None
    if not runs:
        return None, 0
    if n == 1:
        return 0.0, 1
    half = (n - 1) / 2.0
    ref = 0.0 if last is None else last
    offset, width = min((((half - (a + b) / 2.0) / half, b - a + 1) for a, b in runs),
                        key=lambda r: abs(r[0] - ref))
    return offset, width


def channel_positions(n, spacing):
    """Lateral position y (m, + = left) of each channel, left to right."""
    half = (n - 1) / 2.0
    return [(half - i) * spacing for i in range(n)]


class Debouncer:
    """Accepts a level change once it has been stable for `debounce` seconds."""

    def __init__(self, levels, debounce):
        self.stable = [int(v) for v in levels]
        self.debounce = debounce
        self.pending = [None] * len(self.stable)     # (level, since)

    def edge(self, channel, level, t):
        """Report the level of a channel after an edge at time t."""
        level = int(level)
        if level == self.stable[channel]:
            self.pending[channel] = None             # bounced back
        elif self.pending[channel] is None or self.pending[channel][0] != level:
            self.pending[channel] = (level, t)

    def poll(self, t):
        """Commit the changes that are old enough; True if anything changed."""
        changed = False
        for i, p in enumerate(self.pending):
            if p is not None and t - p[1] >= self.debounce:
                self.stable[i] = p[0]
                self.pending[i] = None
                changed = True
        return changed

    def next_deadline(self):
        times = [p[1] + self.debounce for p in self.pending if p is not None]
        return min(times) if times else math.inf


def levels_to_bits(levels, line_is_high):
    """Electrical levels (0/1) -> line bits (1 = line) for a board polarity."""
    return [int(bool(v) == bool(line_is_high)) for v in levels]


def polarity_hint(bits):
    """Why a board reading looks wrong, or None. For boards with 3+ channels.

    A tape is narrower than the board, so a board never sees "line" under
    both outer channels with "no line" between them, and it sees "line"
    under all channels only briefly (a crossing or a corner).
    """
    n = len(bits)
    if n < 3:
        return None
    if all(bits):
        return ('all channels see a line: inverted polarity (line_is_high), board too '
                'far from the floor, a dark floor, or the sensitivity trimmers')
    if bits[0] and bits[-1]:
        return ('line under both outer channels but not between them: the polarity '
                '(line_is_high) is most likely inverted')
    return None
