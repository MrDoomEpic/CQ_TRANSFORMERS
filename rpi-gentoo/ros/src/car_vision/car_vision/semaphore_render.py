"""Write synthetic photographs of the FPGA semaphore into a folder, to feed the
camera node's folder backend on the laptop:

    ros2 run car_vision semaphore_render --out /tmp/sem --frames 90
    ros2 launch car_camera camera.launch.py backend:=folder front_source:=/tmp/sem

The sequence cycles red -> green -> yellow while the camera approaches the
monitor. File names carry the true state: 0007_red.jpg.
"""
import argparse
import os

import cv2
import numpy as np

from . import semaphore_scene as sc


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--frames', type=int, default=90)
    ap.add_argument('--per-state', type=int, default=15, help='frames per colour')
    ap.add_argument('--size', default='640x360')
    ap.add_argument('--random', choices=['easy', 'normal', 'hard'], help='independent random views instead of an approach')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    size = tuple(int(v) for v in a.size.split('x'))
    os.makedirs(a.out, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    order = ('red', 'green', 'yellow')
    scenes = {s: sc.render_scene(s) for s in order}
    for i in range(a.frames):
        state = order[(i // a.per_state) % 3]
        if a.random:
            p = sc.random_view(rng, a.random, size)
        else:
            t = i / max(a.frames - 1, 1)
            p = sc.ViewParams(out_size=size, screen_w=size[0] * (0.25 + 0.6 * t), yaw=20 - 30 * t, pitch=-6,
                              center=(0.6 - 0.1 * t, 0.45), exposure=1.3, bloom=0.15, moire=0.05, bands=0.05,
                              ambient=0.3, room='clutter', distractors=3, noise=2.5, stretch=1.0)
            rng = np.random.default_rng(a.seed)  # same room in every frame
        img, _ = sc.render_camera_view(scenes[state], state, p, rng)
        cv2.imwrite(os.path.join(a.out, f'{i:04d}_{state}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    print(f'{a.frames} frames in {a.out}')


if __name__ == '__main__':
    main()
