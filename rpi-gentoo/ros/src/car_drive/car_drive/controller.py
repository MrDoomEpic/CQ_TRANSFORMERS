"""Drive controller state machine (pure Python, time passed in).

Base states
    IDLE          waiting for start()
    WAIT_GREEN    start gate: wait until the semaphore is green
    FOLLOW        line following with the IR board of the leading end
    CORNER_ADVANCE  the line ended: drive on until the rotation centre is
                  over the line end
    CORNER_SETTLE let the car come to rest
    PIVOT         turn in place until an IR board finds the next leg; the end
                  whose board finds it becomes the leading end (zig-zag
                  reversal when it is the former trailing end)
    PIVOT_SETTLE  come to rest, then FOLLOW
    PIVOT_FINE    the board overshot the tape: turn back slowly onto it
    DONE          no further line found (or a "finish" sign): stopped

Holds (the base state is frozen, zero command, resumed afterwards)
    ESTOP, SENSOR_STALE, STOP_RED, SIGN_STOP, STOP_OBSTACLE

`state` is the hold name when held, else the base state name.

Steering sign: angular.z > 0 always steers to the left of the direction of
travel, whichever end leads (yaw is yaw). Only linear.x flips with the end.

Extension points: `sign_handlers` and `box_handlers` (dicts name -> method),
`corner_mode`, and the handlers table in `_handlers`.
"""
from dataclasses import dataclass, field
import math

from .line_logic import polarity_hint, track_line

FRONT, BACK = 'front', 'back'
OTHER = {FRONT: BACK, BACK: FRONT}

IDLE, WAIT_GREEN, FOLLOW = 'IDLE', 'WAIT_GREEN', 'FOLLOW'
CORNER_ADVANCE, CORNER_SETTLE = 'CORNER_ADVANCE', 'CORNER_SETTLE'
PIVOT, PIVOT_SETTLE, PIVOT_FINE, DONE = 'PIVOT', 'PIVOT_SETTLE', 'PIVOT_FINE', 'DONE'
ESTOP, SENSOR_STALE, STOP_RED = 'ESTOP', 'SENSOR_STALE', 'STOP_RED'
SIGN_STOP, STOP_OBSTACLE = 'SIGN_STOP', 'STOP_OBSTACLE'
MOVING = (FOLLOW, CORNER_ADVANCE, CORNER_SETTLE, PIVOT, PIVOT_SETTLE, PIVOT_FINE)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _clip(x, lim):
    return max(-lim, min(lim, x))


@dataclass
class ControllerParams:
    # start gate and semaphore
    wait_for_green: bool = True     # start() goes to WAIT_GREEN first
    green_confirm: int = 2          # consecutive "green" messages needed
    stop_on_red: bool = True        # hold on red while driving
    yellow_stops: bool = True       # yellow counts as red while driving
    red_confirm: int = 2            # consecutive red/yellow messages needed
    red_release_after: float = 3.0  # s without red/yellow that end a red hold (0: green only)
    initial_active_end: str = FRONT
    check_polarity: bool = True     # refuse to start while a board reads what no tape can
    # line following
    follow_speed: float = 0.15      # m/s
    follow_kp: float = 100.0        # rad/s per m of line offset under the board
    follow_kd: float = 0.0          # rad/s per m/s
    follow_slow: float = 0.5        # speed reduction at follow_slow_offset and beyond, 0..1
    follow_slow_offset: float = 0.03    # m
    channel_spacing: float = 0.015  # m between the channels of a board
    line_max_channels: int = 2      # more adjacent dark channels = a junction (corner, crossing)
    junction_distance: float = 0.05     # m driven straight on after a junction
    junction_max_distance: float = 0.10     # m of "all dark" after which the run is aborted
    max_follow_rate: float = 3.0    # rad/s
    edge_side: int = 1              # single-channel boards: +1 ride the tape edge left
                                    # of travel, -1 the right one
    edge_rate_on: float = 0.4       # rad/s, drift towards the edge while on the tape
    edge_rate: float = 1.0          # rad/s, swing back while off the tape
    edge_swing_max: float = math.radians(25)    # swing this far each way before "line ended"
    edge_speed_factor: float = 0.7  # of follow_speed, on the tape
    edge_white_speed_factor: float = 0.3    # of that, off the tape
    line_lost_distance: float = 0.03    # m without line before the line counts as ended
    line_confirm_time: float = 0.03     # s a board must see a line for it to count as found
    heading_filter_time: float = 0.3    # s, low-pass of the leg heading
    # corners
    corner_mode: str = 'auto'       # auto | reverse | turn | stop
    front_sensor_x: float = 0.08    # m, IR board position along base_link x
    back_sensor_x: float = -0.08
    corner_stop_fraction: float = 0.55  # stop with the centre this fraction of the sensor
                                        # distance before the line end (never beyond it)
    corner_speed: float = 0.12      # m/s
    heading_hold_kp: float = 3.0    # rad/s per rad
    heading_tolerance: float = math.radians(4)
    corner_advance_timeout: float = 4.0     # s
    settle_time: float = 0.25       # s
    pivot_rate: float = 1.5         # rad/s
    pivot_fine_rate: float = 0.7    # rad/s
    pivot_min_angle: float = math.radians(15)       # trailing board: a line closer to the
                                                    # old heading is the line we came on
    pivot_max_angle: float = math.radians(130)      # sweep each way, auto/reverse
    pivot_max_angle_turn: float = math.radians(160)     # sweep each way, turn
    pivot_fine_max_angle: float = math.radians(40)
    pivot_lead_max_angle: float = math.radians(75)  # auto: the leading board may take a line
                                                    # only this close to the old heading (a
                                                    # line further round is behind the car)
    pivot_first_direction: str = 'alternate'    # alternate (or what the board saw) | left | right
    pivot_initial_direction: str = 'left'       # first corner when alternating
    pivot_hint_distance: float = 0.15   # m, how long what a board saw stays a hint
    # data age limits
    line_timeout: float = 0.5
    odom_timeout: float = 0.5
    # vision hooks
    active_camera_only: bool = True
    image_width: int = 640
    box_action: str = 'stop'        # stop | reverse | ignore
    box_stop_height_px: float = 120.0   # bbox height from which a box is "near"
    box_lane_fraction: float = 0.5  # central part of the image that is our lane
    box_clear_time: float = 1.0     # s without a near box before driving on
    sign_trigger_height_px: float = 80.0
    sign_cooldown: float = 5.0      # s before the same sign triggers again
    reverse_cooldown: float = 2.0   # s between vision-triggered reversals
    sign_actions: dict = field(default_factory=dict)    # name -> "action[:arg]"


class DriveController:
    def __init__(self, params=None, on_event=None):
        self.p = params or ControllerParams()
        self.on_event = on_event or (lambda text: None)
        self.base = IDLE
        self.hold = None
        self.active_end = self.p.initial_active_end
        self.estop = False
        self.t = 0.0                    # active time: stands still while held
        self.last_step = None
        # sensors
        self.line = {FRONT: None, BACK: None}
        self.line_time = {FRONT: -math.inf, BACK: -math.inf}
        self.dark_since = {}            # board (and board/centre) -> time it became dark
        self.odom_time = -math.inf
        self.pose = None
        self.path = 0.0                 # m travelled (unsigned)
        self.yaw_acc = 0.0              # unwrapped yaw
        # semaphore
        self.green_count = 0
        self.red_count = 0
        self.red_hold = False
        self.last_red = -math.inf
        # vision
        self.box_seen = -math.inf
        self.sign_stop_until = -math.inf
        self.sign_last = {}
        self.last_reverse = -math.inf
        self.speed_factor = 1.0
        self.speed_factor_until = math.inf
        self.next_pivot_dir = 0
        self.last_pivot_rot = 0
        self.corners = 0
        self.reversals = 0
        self.sign_handlers = {
            'stop': self._sign_stop, 'speed': self._sign_speed,
            'reverse': self._sign_reverse, 'left': self._sign_turn,
            'right': self._sign_turn, 'finish': self._sign_finish,
            'ignore': lambda name, action, arg, now: None,
        }
        self.box_handlers = {
            'stop': self._box_stop, 'reverse': self._box_reverse,
            'ignore': lambda now: None,
        }
        self._handlers = {
            WAIT_GREEN: self._wait_green, FOLLOW: self._follow,
            CORNER_ADVANCE: self._corner_advance, CORNER_SETTLE: self._corner_settle,
            PIVOT: self._pivot, PIVOT_SETTLE: self._pivot_settle,
            PIVOT_FINE: self._pivot_fine,
        }

    # ---- inputs -------------------------------------------------------
    @property
    def state(self):
        return self.hold or self.base

    def start(self):
        if self.base in (IDLE, DONE):
            if self.p.check_polarity:
                for end in (FRONT, BACK):
                    hint = polarity_hint(self.line[end] or ())
                    if hint:
                        self.on_event(f'not starting: {end} board reads '
                                      f'{self.line[end]}: {hint}')
                        return False
            self.green_count = 0
            self.red_hold = False
            if self.p.wait_for_green:
                self._go(WAIT_GREEN)
            else:
                self._enter_follow()
        return True

    def stop(self):
        self._go(IDLE)

    def set_estop(self, active):
        self.estop = bool(active)

    def set_line(self, end, bits, now):
        bits = tuple(int(b) for b in bits)
        self.line[end] = bits
        self.line_time[end] = now
        n = len(bits)
        centre = bool(n and (bits[n // 2] or bits[(n - 1) // 2]))
        for key, dark in ((end, any(bits)), (end + '/centre', centre)):
            if not dark:
                self.dark_since[key] = None
            elif self.dark_since.get(key) is None:
                self.dark_since[key] = now

    def set_odom(self, x, y, yaw, now):
        if self.pose is not None:
            px, py, pyaw = self.pose
            self.path += math.hypot(x - px, y - py)
            self.yaw_acc += _wrap(yaw - pyaw)
        self.pose = (x, y, yaw)
        self.odom_time = now

    def set_semaphore(self, colour, now):
        self.green_count = self.green_count + 1 if colour == 'green' else 0
        stop = colour == 'red' or (colour == 'yellow' and self.p.yellow_stops)
        self.red_count = self.red_count + 1 if stop else 0
        if stop:
            self.last_red = now
        if self.p.stop_on_red and self.red_count >= self.p.red_confirm \
                and self.base in MOVING and not self.red_hold:
            self.red_hold = True
            self.on_event(f'semaphore {colour}: stop')
        if self.red_hold and self.green_count >= self.p.green_confirm:
            self.red_hold = False
            self.on_event('semaphore green: go')

    def set_detections(self, end, detections, now):
        """detections: iterable of (class_id, centre x, centre y, width, height) in px.

        `end` is the camera they come from (front/back) or None if unknown.
        """
        if self.p.active_camera_only and end is not None and end != self.active_end:
            return
        for class_id, cx, _cy, _w, h in detections:
            if class_id == 'box':
                off = abs(cx - self.p.image_width / 2.0)
                if h >= self.p.box_stop_height_px and \
                        off <= self.p.box_lane_fraction * self.p.image_width / 2.0:
                    self.box_handlers.get(self.p.box_action, self._box_stop)(now)
            elif class_id.startswith('sign_'):
                name = class_id[len('sign_'):]
                spec = self.p.sign_actions.get(name)
                if spec is None or h < self.p.sign_trigger_height_px \
                        or self.base not in MOVING \
                        or now - self.sign_last.get(name, -math.inf) < self.p.sign_cooldown:
                    continue
                action, _, arg = spec.partition(':')
                handler = self.sign_handlers.get(action)
                if handler is None:
                    continue
                self.sign_last[name] = now
                self.on_event(f'sign {name}: {spec}')
                handler(name, action, arg, now)

    # ---- vision hooks -------------------------------------------------
    def _box_stop(self, now):
        if now - self.box_seen > self.p.box_clear_time and self.base in MOVING:
            self.on_event('box ahead: stop')
        self.box_seen = now

    def _box_reverse(self, now):
        self._reverse(now, 'box ahead')

    def _reverse(self, now, why):
        """Swap the leading end on the spot and follow the line back."""
        if self.base != FOLLOW or now - self.last_reverse < self.p.reverse_cooldown:
            return
        self.last_reverse = now
        self._set_active(OTHER[self.active_end], why)
        self._enter_follow()

    def _sign_stop(self, name, action, arg, now):
        self.sign_stop_until = now + float(arg or 2.0)

    def _sign_speed(self, name, action, arg, now):
        factor, _, seconds = arg.partition(':')
        self.speed_factor = float(factor or 1.0)
        self.speed_factor_until = now + float(seconds) if seconds else math.inf

    def _sign_reverse(self, name, action, arg, now):
        self._reverse(now, f'sign {name}')

    def _sign_turn(self, name, action, arg, now):
        self.next_pivot_dir = 1 if action == 'left' else -1

    def _sign_finish(self, name, action, arg, now):
        self._finish(f'sign {name}')

    # ---- state machine ------------------------------------------------
    def _go(self, base):
        if base != self.base:
            self.base = base
            self.on_event(f'state {base}')

    def _finish(self, why):
        self.on_event(f'done: {why}')
        self._go(DONE)

    def _set_active(self, end, why):
        if end != self.active_end:
            self.active_end = end
            self.reversals += 1
            self.on_event(f'active end -> {end} ({why})')

    def _seen(self, end, now=None, centre=False):
        """A board (or its centre: the middle channel, or either middle channel
        of an even board) sees the line; with `now`: for long enough to rule
        out a glitch."""
        since = self.dark_since.get(end + '/centre' if centre else end)
        if since is None:
            return False
        return now is None or now - since >= self.p.line_confirm_time

    def _dir(self):
        return 1.0 if self.active_end == FRONT else -1.0

    def _hold(self, now):
        if self.estop:
            return ESTOP
        if self.base not in MOVING:
            return None
        ends = (FRONT, BACK) if self.base in (PIVOT, PIVOT_FINE) else (self.active_end,)
        if now - self.odom_time > self.p.odom_timeout or any(
                now - self.line_time[e] > self.p.line_timeout for e in ends):
            return SENSOR_STALE
        if self.red_hold:
            if self.p.red_release_after > 0 and now - self.last_red > self.p.red_release_after:
                self.red_hold = False
                self.on_event('semaphore no longer red: go')
            else:
                return STOP_RED
        if now < self.sign_stop_until:
            return SIGN_STOP
        if now - self.box_seen < self.p.box_clear_time:
            return STOP_OBSTACLE
        return None

    def step(self, now):
        """Advance to time `now`; returns (linear.x, angular.z)."""
        dt = 0.0 if self.last_step is None else max(0.0, min(now - self.last_step, 0.2))
        self.last_step = now
        self.dt = dt
        hold = self._hold(now)
        if hold != self.hold:
            self.hold = hold
            self.on_event(f'hold {hold}' if hold else f'resume {self.base}')
        if hold or self.base in (IDLE, DONE):
            return 0.0, 0.0
        if now > self.speed_factor_until:
            self.speed_factor = 1.0
        self.t += dt
        return self._handlers[self.base](now)

    def _wait_green(self, now):
        if self.green_count >= self.p.green_confirm:
            self.on_event('semaphore green: go')
            self._enter_follow()
        return 0.0, 0.0

    def _enter_follow(self):
        self.last_seen_path = self.path
        self.heading_ref = self.yaw_acc
        self.last_e = 0.0
        self.last_offset = None
        self.prev_e = None
        self.edge_exit_yaw = None
        self.junction_path = -math.inf
        self.wide_since = None
        self.pivot_hint = 0
        self.pivot_hint_kind = ''
        self.pivot_hint_path = -math.inf
        self.clean_offset = 0.0
        self.line_avg = 0.0
        self.line_avg_path = self.path
        self._go(FOLLOW)

    def _follow(self, now):
        p = self.p
        bits = self.line[self.active_end]
        offset, wide = track_line(bits, self.last_offset)
        wide = wide > p.line_max_channels
        n = len(bits)
        if wide:
            # a second tape joins ours: a corner or a crossing
            if self.wide_since is None:
                self.wide_since = self.path
            elif self.path - self.wide_since > p.junction_max_distance:
                # no junction is this long: the boards see "line" everywhere
                self._finish('all channels see a line: wrong *_line_is_high polarity, '
                             'boards too high above the floor, or a dark floor')
                return 0.0, 0.0
            self.junction_path = self.path
            # the joining tape pulled the position to its side just before
            shift = self.clean_offset - self.line_avg
            self._joined_from(shift if abs(shift) > 0.1 else offset - self.line_avg)
        else:
            self.wide_since = None
        junction = self.path - self.junction_path < p.junction_distance
        if junction and not wide and offset is not None and n > 2 \
                and abs(offset - self.line_avg) >= 1.5 / (n - 1):
            self._joined_from(offset - self.line_avg)
            offset = None               # a tape, but not ours: the one that joined
        seen = offset is not None
        if seen:
            self.last_seen_path = self.path
            self.last_offset = offset
            if junction or n == 1:
                pass                    # keep the heading of the leg so far
            else:
                self.clean_offset = offset
                # where our tape usually is under the board (averaged over ~5 cm)
                a = min(1.0, (self.path - self.line_avg_path) / p.junction_distance)
                self.line_avg += a * (offset - self.line_avg)
                self.line_avg_path = self.path
                if p.heading_filter_time > 0:
                    a = min(1.0, self.dt / p.heading_filter_time)
                    self.heading_ref += a * (self.yaw_acc - self.heading_ref)
                else:
                    self.heading_ref = self.yaw_acc
        elif self.path - self.last_seen_path > p.line_lost_distance \
                and (len(bits) > 1 or p.edge_swing_max <= 0):
            return self._line_end(now)
        speed = p.follow_speed * self.speed_factor
        if junction and n > 1:
            # go straight on over the junction, on the heading of the leg so far
            w = p.heading_hold_kp * (self.heading_ref - self.yaw_acc)
            v = speed * (1.0 - p.follow_slow)
        elif len(bits) == 1:
            return self._follow_edge(now, seen, speed)
        else:
            half_span = (len(bits) - 1) / 2.0 * p.channel_spacing
            if seen:
                e = offset * half_span * self._dir()    # m, + = line left of travel
                self.last_e = e
            elif abs(self.last_offset or 0.0) >= 0.99 \
                    and self.path - self.junction_path > p.pivot_hint_distance:
                # the line left the board sideways: it is just beyond that side
                e = math.copysign(half_span + p.channel_spacing / 2.0, self.last_e)
                self._pivot_hint(1 if e > 0 else -1, 'sideways')    # the leading end turns to it
            else:
                # the line vanished under the board: it ended (or has a gap).
                # (Right after a junction a tape leaving sideways is the one
                # that joined, i.e. the next leg, going back on that side.)
                if abs(self.last_offset or 0.0) >= 0.99 and self.prev_e is not None:
                    self._pivot_hint(-1 if self.last_e > 0 else 1)
                self.prev_e = None
                return (self._dir() * speed * (1.0 - p.follow_slow),
                        _clip(p.heading_hold_kp * (self.heading_ref - self.yaw_acc),
                              p.max_follow_rate))
            de = 0.0
            if self.prev_e is not None and self.dt > 0:
                de = (e - self.prev_e) / self.dt
            self.prev_e = e
            w = p.follow_kp * e + p.follow_kd * de
            v = speed * (1.0 - p.follow_slow * min(1.0, abs(e) / p.follow_slow_offset))
        return self._dir() * v, _clip(w, p.max_follow_rate)

    def _joined_from(self, shift):
        """A second tape joined ours on this side of the board (+ = car left):
        the next leg goes back on that side of travel, and the trailing end
        reaches it by turning the other way."""
        side = shift * self._dir()
        if abs(side) > 1e-6:
            self._pivot_hint(-1 if side > 0 else 1)

    def _pivot_hint(self, direction, kind='joined'):
        # the first sighting counts: what follows at a corner is its tip
        if self.path - self.pivot_hint_path > self.p.pivot_hint_distance:
            self.pivot_hint = direction
            self.pivot_hint_kind = kind
            self.pivot_hint_path = self.path

    def _follow_edge(self, now, seen, speed):
        """One binary sensor: ride a tape edge.

        On the tape: drive, drifting slowly towards the edge (edge_side).
        Off the tape: creep and swing back towards the tape; if it is not
        there within edge_swing_max, look the same angle to the other side;
        if it is not there either, the line has ended. The heading at which
        the sensor left the tape is the heading of the leg.
        """
        p = self.p
        if seen:
            self.edge_exit_yaw = None
            return (self._dir() * speed * p.edge_speed_factor,
                    p.edge_side * p.edge_rate_on)
        if self.edge_exit_yaw is None:
            self.edge_exit_yaw = self.heading_ref = self.yaw_acc
            self.edge_swing = -p.edge_side      # first towards the tape
        rel = (self.yaw_acc - self.edge_exit_yaw) * self.edge_swing
        if rel >= p.edge_swing_max:
            if self.edge_swing == p.edge_side:
                return self._line_end(now)
            self.edge_swing = p.edge_side
        return (self._dir() * speed * p.edge_speed_factor * p.edge_white_speed_factor,
                self.edge_swing * p.edge_rate)

    def _line_end(self, now):
        p = self.p
        self.corners += 1
        self.on_event(f'line ended (corner {self.corners})')
        if p.corner_mode == 'stop':
            self._finish('line ended')
            return 0.0, 0.0
        sensor = abs(p.front_sensor_x if self.active_end == FRONT else p.back_sensor_x)
        self.advance_from = self.path
        self.advance_dist = sensor * (1.0 - p.corner_stop_fraction) \
            - (self.path - self.last_seen_path)
        self.advance_deadline = self.t + p.corner_advance_timeout
        self._go(CORNER_ADVANCE)
        return self._corner_advance(now)

    def _corner_advance(self, now):
        p = self.p
        if self._seen(self.active_end, now):
            # a gap in the tape, not an end
            self.on_event('line found again')
            self._enter_follow()
            return self._follow(now)
        err = self.heading_ref - self.yaw_acc
        aligned = abs(err) <= p.heading_tolerance
        if aligned and self.path - self.advance_from >= self.advance_dist \
                or self.t >= self.advance_deadline:
            self.settle_until = self.t + p.settle_time
            self._go(CORNER_SETTLE)
            return 0.0, 0.0
        w = _clip(p.heading_hold_kp * err, p.pivot_rate)
        if not aligned and abs(w) < p.pivot_fine_rate:
            w = math.copysign(p.pivot_fine_rate, err)       # enough to actually turn
        # turn back onto the heading of the leg first, then drive
        v = p.corner_speed * self.speed_factor * max(0.0, 1.0 - abs(err) / (3 * p.heading_tolerance))
        if self.path - self.advance_from >= self.advance_dist:
            v = 0.0
        return self._dir() * v, w

    def _corner_settle(self, now):
        if self.t >= self.settle_until:
            self._enter_pivot()
        return 0.0, 0.0

    def _enter_pivot(self):
        p = self.p
        mode = p.corner_mode
        if mode == 'turn':
            self.pivot_ends = (self.active_end,)
            self.pivot_limit = p.pivot_max_angle_turn
        else:
            other = OTHER[self.active_end]
            self.pivot_ends = (other,) if mode == 'reverse' else (self.active_end, other)
            self.pivot_limit = p.pivot_max_angle
        if self.next_pivot_dir:
            first = self.next_pivot_dir
            self.next_pivot_dir = 0
        elif p.pivot_first_direction == 'alternate' and self.pivot_hint \
                and self.path - self.pivot_hint_path <= p.pivot_hint_distance:
            first = self.pivot_hint     # the board saw which way the next leg goes
        elif p.pivot_first_direction == 'alternate':
            first = -self.last_pivot_rot or (1 if p.pivot_initial_direction == 'left' else -1)
        else:
            first = 1 if p.pivot_first_direction == 'left' else -1
        self.pivot_first = self.pivot_rot = first
        # the line left the leading board sideways (a bend the car ran wide
        # on): the line we came on is somewhere behind, and the first line a
        # trailing board that is off it meets is that one
        self.pivot_bend = self.pivot_hint_kind == 'sideways' \
            and self.path - self.pivot_hint_path <= p.pivot_hint_distance
        self.pivot_yaw0 = self.yaw_acc
        # a board that stands on a line now stands on the one we came on
        self.pivot_started_on_line = {end: self._seen(end, centre=True)
                                      for end in self.pivot_ends}
        self.pivot_track = {end: 'old' if on else 'clear'
                            for end, on in self.pivot_started_on_line.items()}
        for end in self.pivot_ends:
            offset, _ = track_line(self.line[end] or ())
            if offset and not self.pivot_started_on_line[end]:
                # the old line is under the board but off its centre: the centre
                # meets it when turning this way (front board: towards the line)
                towards = math.copysign(1.0, offset) * (1.0 if end == FRONT else -1.0)
                self.pivot_started_on_line[end] = True
                if towards == first:
                    self.pivot_track[end] = 'await_old'
            elif self.pivot_bend and end != self.active_end \
                    and not self.pivot_started_on_line[end]:
                self.pivot_started_on_line[end] = True
                self.pivot_track[end] = 'await_old'
        self._go(PIVOT)

    def _pivot_sees_new_line(self, end, rel, now):
        """True when the middle of a board has reached a line that is not the
        one we came on.

        'old': on the old line; 'clear': off it; 'await_old': sweeping back,
        the old line is still to be crossed (the next line met is the old one).
        This needs no accurate angle, only the order of events.
        """
        dark = self._seen(end, centre=True)
        track = self.pivot_track[end]
        if track == 'old':
            if not dark:
                self.pivot_track[end] = 'clear'
            return False
        if track == 'old_await':        # on the old line now and due to cross it again
            if not dark:
                self.pivot_track[end] = 'await_old'
            return False
        if track == 'await_old':
            if dark:
                self.pivot_track[end] = 'old'
            return False
        if self.pivot_rot != self.pivot_first and rel * self.pivot_first > 0:
            return False                # sweeping back over ground already searched
        if end == self.active_end and self.p.corner_mode == 'auto' \
                and abs(rel) > self.p.pivot_lead_max_angle:
            return False                # that far round the trailing board is the one to ask
        if dark and end != self.active_end and abs(rel) < self.p.pivot_min_angle:
            # this close to the old heading it can only be the old line
            self.pivot_track[end] = 'old'
            self.pivot_started_on_line[end] = True
            return False
        return self._seen(end, now, centre=True)

    def _pivot(self, now):
        p = self.p
        rel = self.yaw_acc - self.pivot_yaw0
        for end in self.pivot_ends:
            if self._pivot_sees_new_line(end, rel, now):
                self.last_pivot_rot = self.pivot_rot
                self.on_event(f'{end} board found a line at {math.degrees(rel):+.0f} deg')
                self._set_active(end, 'corner')
                self.settle_until = self.t + p.settle_time
                self._go(PIVOT_SETTLE)
                return 0.0, 0.0
        if self.pivot_rot == self.pivot_first:
            if rel * self.pivot_first >= self.pivot_limit:
                return self._pivot_turn_back()      # nothing this way: sweep back
        elif rel * self.pivot_first <= -self.pivot_limit:
            return self._pivot_turn_back()
        return 0.0, self.pivot_rot * p.pivot_rate

    def _pivot_turn_back(self):
        """End of a sweep direction: sweep the other way, or give up."""
        if self.pivot_rot != self.pivot_first:
            self._finish('no line found at the line end')
            return 0.0, 0.0
        self.pivot_rot = -self.pivot_first
        for end, on in self.pivot_started_on_line.items():
            dark = self._seen(end, centre=True)
            if on:      # it will cross the old line again on the way back
                self.pivot_track[end] = 'old_await' if dark else 'await_old'
            else:
                self.pivot_track[end] = 'old' if dark else 'clear'
        self._go(PIVOT)
        return 0.0, self.pivot_rot * self.p.pivot_rate

    def _pivot_settle(self, now):
        if self.t >= self.settle_until:
            if self._seen(self.active_end):
                self._enter_follow()
                return 0.0, 0.0
            self.pivot_fine_yaw0 = self.yaw_acc
            self._go(PIVOT_FINE)
        return 0.0, 0.0

    def _pivot_fine(self, now):
        p = self.p
        if self._seen(self.active_end):
            self._enter_follow()
            return 0.0, 0.0
        if abs(self.yaw_acc - self.pivot_fine_yaw0) > p.pivot_fine_max_angle:
            self._finish('line lost after the pivot')
            return 0.0, 0.0
        return 0.0, -self.last_pivot_rot * p.pivot_fine_rate
