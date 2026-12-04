"""Motor command shaping: ramps, brake on reversal, watchdog, estop.

Pure Python, time is passed in (seconds, monotonic), so it is unit-testable.
"""
from dataclasses import dataclass
import math

from .kinematics import limit_wheels, twist_to_wheels, wheels_to_twist


@dataclass
class SideOutput:
    duty: float = 0.0       # signed, -1..1 (+ = forward)
    brake: bool = False     # True: short the motor (EN high, IN1 == IN2)
    speed: float = 0.0      # m/s, the wheel speed this output stands for


class SideRamp:
    """Acceleration-limited speed setpoint of one side.

    A reversal never jumps from + to -: the setpoint ramps down to zero,
    the motor is braked for brake_time, then it ramps up the other way.
    Stopping (target 0) ends with the same short brake.
    """

    def __init__(self, accel, decel, brake_time):
        self.accel, self.decel, self.brake_time = accel, decel, brake_time
        self.speed = 0.0
        self.brake_until = -math.inf

    def braking(self, now):
        return now < self.brake_until

    def hard_stop(self, now):
        if self.speed != 0.0:
            self.speed = 0.0
            self.brake_until = now + self.brake_time

    def update(self, target, now, dt):
        if self.braking(now):
            self.speed = 0.0
            return self.speed
        s = self.speed
        if s != 0.0 and (target == 0.0 or (target > 0.0) != (s > 0.0)):
            # stop or reversal: down to zero first, then brake
            step = self.decel * dt
            if abs(s) <= step + 1e-9:
                self.speed = 0.0
                self.brake_until = now + self.brake_time
            else:
                self.speed = s - math.copysign(step, s)
        elif abs(target) < abs(s):
            self.speed = math.copysign(max(abs(target), abs(s) - self.decel * dt), s)
        elif target != s:
            sign = math.copysign(1.0, target)
            self.speed = sign * min(abs(target), abs(s) + self.accel * dt)
        return self.speed


@dataclass
class MotorConfig:
    max_wheel_speed: float      # m/s, command clamp
    accel: float = 1.5          # m/s^2 at the wheel
    decel: float = 3.0          # m/s^2 at the wheel
    brake_time: float = 0.06    # s of active brake after reaching zero
    cmd_timeout: float = 0.2    # s without /cmd_vel -> stop
    max_dt: float = 0.1         # s, cap for a late timer


class MotorController:
    """cmd_vel -> per-side duty, with ramps, watchdog and estop."""

    LEFT, RIGHT = 0, 1

    def __init__(self, geom, left_map, right_map, cfg):
        self.geom, self.cfg = geom, cfg
        self.maps = (left_map, right_map)
        self.ramps = (SideRamp(cfg.accel, cfg.decel, cfg.brake_time),
                      SideRamp(cfg.accel, cfg.decel, cfg.brake_time))
        self.targets = (0.0, 0.0)
        self.last_cmd = -math.inf
        self.last_update = None
        self.estop = False
        self.status = 'timeout'

    def set_command(self, v, w, now):
        if not (math.isfinite(v) and math.isfinite(w)):
            return                      # ignored: the watchdog stops the car
        left, right = twist_to_wheels(self.geom, v, w)
        self.targets = limit_wheels(left, right, self.cfg.max_wheel_speed)
        self.last_cmd = now

    def set_estop(self, active):
        self.estop = bool(active)

    def update(self, now):
        """Advance to time `now`; returns (left, right) SideOutput."""
        dt = 0.0 if self.last_update is None else now - self.last_update
        dt = min(max(dt, 0.0), self.cfg.max_dt)
        self.last_update = now
        timed_out = now - self.last_cmd > self.cfg.cmd_timeout
        if self.estop or timed_out:
            self.status = 'estop' if self.estop else 'timeout'
            self.targets = (0.0, 0.0)   # a new command is needed to move again
            for ramp in self.ramps:
                ramp.hard_stop(now)
        else:
            self.status = 'ok'
        out = []
        for ramp, dmap, target in zip(self.ramps, self.maps, self.targets):
            speed = ramp.update(target, now, dt)
            duty = dmap.duty(speed)
            out.append(SideOutput(duty=duty, brake=ramp.braking(now),
                                  speed=dmap.speed(duty)))
        return tuple(out)

    def applied_twist(self):
        """(v, w) the current setpoints stand for (after ramps and clamps)."""
        left = self.maps[0].speed(self.maps[0].duty(self.ramps[0].speed))
        right = self.maps[1].speed(self.maps[1].duty(self.ramps[1].speed))
        return wheels_to_twist(self.geom, left, right)
