"""Controller + motor logic + odometry + simulator in one process, no ROS.

Stepped time, so a run is deterministic and takes a fraction of real time.
Used by the tests and for parameter tuning:
    python -m car_drive.closed_loop [course.yaml] [name=value ...]
    python -m car_drive.closed_loop --sweep 200 [--seed N] [name=value ...]    # robustness
"""
from dataclasses import dataclass, field
import math
import sys

from . import params as P
from .controller import DriveController
from .course import Course, route_progress
from .motor_logic import MotorController
from .odometry import Odometry
from .sim_core import sim_params, SimWorld


@dataclass
class RunResult:
    state: str
    time: float
    reached: int                # waypoints of the route passed in order
    waypoints: int
    end_distance: float         # m from the car centre to the last waypoint
    reversals: int
    corners: int
    max_off_line: float         # m, largest distance of the car centre from the tape
    events: list = field(default_factory=list)
    trace: list = field(default_factory=list)       # (t, x, y, yaw, state, active_end)

    @property
    def completed(self):
        return self.state == 'DONE' and self.reached == self.waypoints


def default_values(overrides=None, car_yaml=None):
    """The parameter dict of all groups: defaults <- config/car.yaml <- overrides."""
    values = {}
    for group in (P.CAR, P.MOTOR, P.SIM, P.CONTROLLER, P.CONTROLLER_NODE):
        values.update(group)
    files = [car_yaml or P.share_file('config', 'car.yaml'),
             P.share_file('config', 'controller.yaml')]
    values.update(P.load_yaml(*files, node='drive_controller'))
    values.update(overrides or {})
    return values


def run(course, values, duration=120.0, dt=0.005, control_dt=0.02, vision_dt=0.1,
        waypoint_tol=0.06, hook=None):
    """Drive the course; `hook(t, controller, world)` runs every control step."""
    world = SimWorld(course, sim_params(values))
    geom = P.geometry(values)
    motor = MotorController(geom, *P.duty_maps(values), P.motor_config(values))
    odom = Odometry(geom)
    cp = P.controller_params(values)
    events = []
    clock = [0.0]
    ctrl = DriveController(cp, on_event=lambda text: events.append((round(clock[0], 3), text)))
    trace, duty = [], (0.0, 0.0)
    max_off = 0.0
    next_control = next_vision = 0.0
    t, steps = 0.0, round(duration / dt)
    ctrl.start()
    for i in range(steps):
        t = i * dt
        clock[0] = t
        if t >= next_vision:
            next_vision += vision_dt
            ctrl.set_semaphore(course.semaphore(t), t)
            for end in ('front', 'back'):
                ctrl.set_detections(end, world.detect_boxes(end), t)
        if t >= next_control:
            next_control += control_dt
            for end in ('front', 'back'):
                ctrl.set_line(end, world.read_line(end), t)
            ctrl.set_odom(odom.x, odom.y, odom.yaw, t)
            if hook:
                hook(t, ctrl, world)
            v, w = ctrl.step(t)
            motor.set_command(v, w, t)
            left, right = motor.update(t)
            odom.update(left.speed, right.speed, control_dt)
            duty = (left.duty, right.duty)
            trace.append((t, world.x, world.y, world.yaw, ctrl.state, ctrl.active_end))
            if ctrl.base == 'FOLLOW':
                max_off = max(max_off, float(course.distance([(world.x, world.y)])[0]))
            if ctrl.base == 'DONE' and abs(world.v) < 1e-3 and abs(world.w) < 1e-3:
                break
        world.step(dt, *duty)
    wps = course.waypoints()
    return RunResult(
        state=ctrl.state, time=t,
        reached=route_progress([(p[1], p[2]) for p in trace], wps, waypoint_tol),
        waypoints=len(wps),
        end_distance=math.hypot(world.x - wps[-1][0], world.y - wps[-1][1]),
        reversals=ctrl.reversals, corners=ctrl.corners, max_off_line=max_off,
        events=events, trace=trace)


def speed_ratio(values, v=0.12):
    """True / calibrated speed of the simulated car at a commanded speed v."""
    duty = values['min_duty'] + (1 - values['min_duty']) * v / values['max_wheel_speed']
    dead = values['min_duty'] * values['sim_deadband_scale']
    true = max(0.0, duty - dead) / (1 - dead) * values['max_wheel_speed'] \
        * values['sim_speed_scale']
    return true / v


def sweep(course, runs, overrides=None, seed=7, verbose=False):
    """Randomised miscalibration sweep. Returns [(speed ratio, completed, overrides)].

    Speed scale 0.85..1.3, start-up duty 0.75..1.05 of min_duty, slip
    0.9..1.2, sides +-8 %, wheel noise, motor lag 0.04..0.15 s, either first
    pivot direction. The speed ratio at corner speed spans about 0.75..1.9.
    """
    import random
    rng = random.Random(seed)
    out = []
    for k in range(runs):
        ov = {
            'sim_speed_scale': rng.uniform(0.85, 1.3),
            'sim_skid_scale': rng.uniform(0.9, 1.2),
            'sim_deadband_scale': rng.uniform(0.75, 1.05),
            'sim_left_scale': rng.uniform(0.92, 1.08),
            'sim_right_scale': rng.uniform(0.92, 1.08),
            'sim_wheel_noise': rng.choice([0.0, 0.05, 0.15]),
            'sim_sensor_flip': rng.choice([0.0, 0.0, 0.002]),
            'sim_motor_tau': rng.uniform(0.04, 0.15), 'sim_seed': k,
            'pivot_initial_direction': rng.choice(['left', 'right']),
        }
        values = default_values({**ov, **(overrides or {})})
        result = run(course, values, duration=200.0, waypoint_tol=0.12)
        ok = result.completed and result.end_distance < 0.08
        out.append((speed_ratio(values), ok, ov))
        if verbose and not ok:
            print(f'FAIL run {k}: ratio {out[-1][0]:.2f} state {result.state} '
                  f'{result.reached}/{result.waypoints} corners {result.corners} '
                  f'reversals {result.reversals}', {a: round(b, 2) if isinstance(b, float)
                                                    else b for a, b in ov.items()})
    return out


def print_sweep(results):
    for lo, hi in ((0.0, 0.9), (0.9, 1.3), (1.3, 1.6), (1.6, 9.9)):
        group = [ok for ratio, ok, _ in results if lo <= ratio < hi]
        if group:
            print(f'true/calibrated speed {lo:.1f}..{hi:.1f}: '
                  f'{len(group) - sum(group)} failed of {len(group)}')
    print(f'total: {sum(1 for _, ok, _ in results if not ok)} failed of {len(results)}')


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    import yaml
    path = P.share_file('config', 'course_zigzag.yaml')
    overrides = {}
    runs = 0
    seed = 7
    if argv and argv[0] == '--sweep':
        runs = int(argv[1])
        argv = argv[2:]
    if argv and argv[0] == '--seed':
        seed = int(argv[1])
        argv = argv[2:]
    for arg in argv:
        if '=' in arg:
            name, value = arg.split('=', 1)
            overrides[name] = yaml.safe_load(value)
        else:
            path = arg
    if runs:
        results = sweep(Course.load(path), runs, overrides, seed=seed, verbose=True)
        print_sweep(results)
        return 0 if all(ok for _, ok, _ in results) else 1
    result = run(Course.load(path), default_values(overrides))
    for t, text in result.events:
        print(f'{t:7.2f}  {text}')
    print(f'state {result.state} after {result.time:.1f} s: {result.reached}/'
          f'{result.waypoints} waypoints, {result.corners} corners, '
          f'{result.reversals} reversals, end distance {result.end_distance * 100:.1f} cm, '
          f'max off line {result.max_off_line * 100:.1f} cm')
    return 0 if result.completed else 1


if __name__ == '__main__':
    sys.exit(main())
