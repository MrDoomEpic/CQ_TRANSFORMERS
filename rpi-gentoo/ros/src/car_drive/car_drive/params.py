"""Parameter names, defaults and builders shared by the nodes and the tests.

Each node declares the groups it needs; the YAML files in config/ use the
`/**` wildcard so that every node sees the same physical values.
Without ROS (tests, tuning scripts) `load_yaml` + the builders do the same.
"""
import dataclasses
import math
import os

from .controller import ControllerParams
from .kinematics import DriveGeometry, DutyMap
from .motor_logic import MotorConfig

# Physical car description. The values here are PLACEHOLDERS (see config/car.yaml).
CAR = {
    'track_width': 0.13,        # m, left to right wheel centre lines
    'wheelbase': 0.115,         # m, front to rear axle
    'wheel_radius': 0.03365,    # m (measured: 67.3 mm wheels)
    'skid_factor': 1.5,         # effective track / track_width
    'max_wheel_speed': 0.6,     # m/s at 100 % duty
    'min_duty': 0.35,           # duty at which the wheels start to turn
    'left_gain': 1.0,
    'right_gain': 1.0,
    'front_sensor_x': 0.10,     # m, IR boards along base_link x
    'back_sensor_x': -0.10,
    'channel_spacing': 0.015,   # m between channels of a board
    # two Funduino 3-channel TCRT5000 boards, BCM GPIO of L, C, R as seen on the
    # car: lists run from the car's left to its right for both boards
    'front_pins': [23, 24, 25],
    'back_pins': [17, 27, 22],
}

MOTOR = {
    'backend': 'sim',           # hardware | sim
    'rate': 50.0,               # Hz
    'pwm_frequency': 1000.0,    # Hz
    'max_duty': 1.0,
    'max_accel': 1.5,           # m/s^2 at the wheel
    'max_decel': 3.0,
    'brake_time': 0.06,         # s
    'brake_duty': 1.0,          # EN duty while braking (0: coast instead)
    'cmd_timeout': 0.2,         # s
    'invert_left': False,
    'invert_right': False,
    'sim_trace_file': '',
}

SIM = {
    'course_file': '',
    'sim_rate': 200.0,              # Hz, physics
    'sim_speed_scale': 1.0,         # true max wheel speed / nominal
    'sim_deadband_scale': 0.9,      # true start-up duty / min_duty
    'sim_skid_scale': 1.0,          # true skid factor / nominal
    'sim_left_scale': 1.0,          # true left side strength
    'sim_right_scale': 1.0,
    'sim_motor_tau': 0.08,          # s, first-order wheel speed lag
    'sim_wheel_noise': 0.0,         # relative std of the wheel speeds
    'sim_sensor_flip': 0.0,         # probability of a wrong IR sample
    'sim_seed': 1,
    'front_channels': 0,            # 0: len(front_pins)
    'back_channels': 0,
    'tape_width': 0.019,            # m (the course file overrides it)
    'simulate_vision': True,        # publish /vision/semaphore and box detections
    'camera_fov_deg': 66.0,
    'image_width': 640,
    'image_height': 480,
    'front_camera_x': 0.10,
    'back_camera_x': -0.10,
}

_ANGLE = ('pivot_min_angle', 'pivot_lead_max_angle', 'edge_swing_max', 'heading_tolerance', 'pivot_max_angle', 'pivot_max_angle_turn',
          'pivot_fine_max_angle')


def controller_defaults():
    """ControllerParams as ROS parameter defaults (angles in degrees, *_deg)."""
    out = {}
    for f in dataclasses.fields(ControllerParams):
        if f.name in ('front_sensor_x', 'back_sensor_x', 'channel_spacing'):
            continue                    # come from the car description
        value = getattr(ControllerParams(), f.name)
        if f.name in _ANGLE:
            out[f.name + '_deg'] = round(math.degrees(value), 6)
        elif f.name == 'sign_actions':
            out[f.name] = ['']          # entries "name=action[:arg]"
        else:
            out[f.name] = value
    return out


CONTROLLER = controller_defaults()
CONTROLLER_NODE = {
    'rate': 50.0,
    'autostart': False,
    'front_frame': 'camera_front_optical',
    'back_frame': 'camera_back_optical',
}


def declare(node, defaults):
    """Declare the parameters of a group on a node; returns name -> value."""
    out = {}
    for name, default in defaults.items():
        if node.has_parameter(name):
            out[name] = node.get_parameter(name).value
        else:
            out[name] = node.declare_parameter(name, default).value
    return out


def load_yaml(*paths, node=None):
    """Merge the `/**` (and `node`) ros__parameters of YAML files into a dict."""
    import yaml
    out = {}
    for path in paths:
        with open(path) as f:
            doc = yaml.safe_load(f) or {}
        for key in ('/**', node, f'/{node}'):
            out.update((doc.get(key) or {}).get('ros__parameters') or {})
    return out


def with_defaults(values, *groups):
    out = {}
    for g in groups:
        out.update(g)
    out.update({k: v for k, v in values.items() if k in out})
    return out


def geometry(d):
    return DriveGeometry(d['track_width'], d['wheel_radius'], d['skid_factor'])


def duty_maps(d):
    max_duty = d.get('max_duty', 1.0)
    return tuple(DutyMap(d['max_wheel_speed'], d['min_duty'], d[g], max_duty)
                 for g in ('left_gain', 'right_gain'))


def motor_config(d):
    return MotorConfig(max_wheel_speed=d['max_wheel_speed'], accel=d['max_accel'],
                       decel=d['max_decel'], brake_time=d['brake_time'],
                       cmd_timeout=d['cmd_timeout'])


def controller_params(d):
    kw = {}
    for f in dataclasses.fields(ControllerParams):
        if f.name in _ANGLE:
            if f.name + '_deg' in d:
                kw[f.name] = math.radians(d[f.name + '_deg'])
        elif f.name == 'sign_actions':
            actions = {}
            for item in d.get(f.name) or []:
                name, sep, action = item.partition('=')
                if sep and name.strip():
                    actions[name.strip()] = action.strip()
            kw[f.name] = actions
        elif f.name in d:
            kw[f.name] = d[f.name]
    return ControllerParams(**kw)


def share_file(*parts):
    """A file of this package: installed share directory, else the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('car_drive'), *parts)
        if os.path.exists(path):
            return path
    except Exception:       # noqa: B902 - not installed: fall back to the source tree
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), *parts)
