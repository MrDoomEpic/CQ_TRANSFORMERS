"""2D kinematic simulation of the car on a tape course (pure Python + numpy)."""
from dataclasses import dataclass
import math
import random

from .line_logic import channel_positions


@dataclass
class SimParams:
    track_width: float = 0.13
    skid_factor: float = 1.5        # true turn slip
    max_wheel_speed: float = 0.6    # true speed at 100 % duty
    deadband: float = 0.3           # true duty below which the wheels stand still
    left_scale: float = 1.0
    right_scale: float = 1.0
    motor_tau: float = 0.08         # s
    wheel_noise: float = 0.0        # relative std per step
    sensor_flip: float = 0.0        # probability of a wrong IR sample
    front_sensor_x: float = 0.10
    back_sensor_x: float = -0.10
    front_channels: int = 3
    back_channels: int = 3
    channel_spacing: float = 0.015
    front_camera_x: float = 0.10
    back_camera_x: float = -0.10
    camera_fov: float = math.radians(66.0)
    image_width: int = 640
    image_height: int = 480
    seed: int = 1


def sim_params(d):
    """SimParams from the parameter dict of the car + sim groups."""
    return SimParams(
        track_width=d['track_width'],
        skid_factor=d['skid_factor'] * d['sim_skid_scale'],
        max_wheel_speed=d['max_wheel_speed'] * d['sim_speed_scale'],
        deadband=d['min_duty'] * d['sim_deadband_scale'],
        left_scale=d['sim_left_scale'], right_scale=d['sim_right_scale'],
        motor_tau=d['sim_motor_tau'], wheel_noise=d['sim_wheel_noise'],
        sensor_flip=d['sim_sensor_flip'],
        front_sensor_x=d['front_sensor_x'], back_sensor_x=d['back_sensor_x'],
        front_channels=d['front_channels'] or len(d['front_pins']),
        back_channels=d['back_channels'] or len(d['back_pins']),
        channel_spacing=d['channel_spacing'],
        front_camera_x=d['front_camera_x'], back_camera_x=d['back_camera_x'],
        camera_fov=math.radians(d['camera_fov_deg']),
        image_width=d['image_width'], image_height=d['image_height'],
        seed=d['sim_seed'])


class SimWorld:
    def __init__(self, course, params):
        self.course, self.p = course, params
        self.rng = random.Random(params.seed)
        self.x, self.y, self.yaw = course.start
        self.wheel = [0.0, 0.0]         # true wheel speeds, m/s
        self.v = self.w = 0.0
        self.t = 0.0
        self.sensors = {
            'front': [(params.front_sensor_x, y) for y in
                      channel_positions(params.front_channels, params.channel_spacing)],
            'back': [(params.back_sensor_x, y) for y in
                     channel_positions(params.back_channels, params.channel_spacing)],
        }

    def step(self, dt, duty_left, duty_right):
        p = self.p
        for i, (duty, scale) in enumerate(((duty_left, p.left_scale),
                                           (duty_right, p.right_scale))):
            mag = max(0.0, abs(duty) - p.deadband) / (1.0 - p.deadband)
            target = math.copysign(mag * p.max_wheel_speed * scale, duty)
            if p.wheel_noise and target:
                target *= 1.0 + self.rng.gauss(0.0, p.wheel_noise)
            self.wheel[i] += (target - self.wheel[i]) * min(1.0, dt / p.motor_tau)
        left, right = self.wheel
        self.v = (left + right) / 2.0
        self.w = (right - left) / (p.track_width * p.skid_factor)
        mid = self.yaw + self.w * dt / 2.0
        self.x += self.v * math.cos(mid) * dt
        self.y += self.v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt),
                              math.cos(self.yaw + self.w * dt))
        self.t += dt

    def to_world(self, bx, by):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * bx - s * by, self.y + s * bx + c * by

    def sensor_points(self, end):
        return [self.to_world(bx, by) for bx, by in self.sensors[end]]

    def read_line(self, end):
        """Line bits of a board, left to right (1 = tape)."""
        bits = [int(b) for b in self.course.on_tape(self.sensor_points(end))]
        if self.p.sensor_flip:
            bits = [b ^ (self.rng.random() < self.p.sensor_flip) for b in bits]
        return bits

    def detect_boxes(self, end):
        """Pinhole view of the boxes: list of ('box', cx, cy, w, h) in pixels."""
        p = self.p
        cam_x = p.front_camera_x if end == 'front' else p.back_camera_x
        cx0, cy0 = self.to_world(cam_x, 0.0)
        heading = self.yaw if end == 'front' else self.yaw + math.pi
        focal = (p.image_width / 2.0) / math.tan(p.camera_fov / 2.0)
        out = []
        for box in self.course.boxes:
            if self.t >= box.until:
                continue
            dx, dy = box.x - cx0, box.y - cy0
            depth = dx * math.cos(heading) + dy * math.sin(heading)
            lateral = -dx * math.sin(heading) + dy * math.cos(heading)     # + = left
            if depth < 0.03:
                continue
            u = p.image_width / 2.0 - focal * lateral / depth
            size = focal * box.size / depth
            if -size / 2 <= u <= p.image_width + size / 2:
                out.append(('box', u, p.image_height / 2.0, size, size))
        return out
