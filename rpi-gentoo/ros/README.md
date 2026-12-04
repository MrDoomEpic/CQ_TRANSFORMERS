# ROS 2 workspace (Jazzy)

The car's application: ROS 2 Jazzy nodes in `src/`, built with colcon.
Packages come from RoboStack + conda-forge through pixi, one lock file
(`pixi.lock`) for both machines:

| pixi environment | platform | where | what for |
|---|---|---|---|
| `dev` | linux-64 (`laptop`) | this laptop | development, tests, RViz/rqt, teleop |
| `car` | linux-aarch64 (`pi`) | the Pi | runtime: libcamera (Raspberry Pi fork) + picamera2, gpiod |

Both: Python 3.14, rclpy, rmw_zenoh, cv_bridge, vision_msgs, image_transport
(+compressed), numpy, OpenCV 5, ONNX Runtime (CPU), gpiod (PyPI), colcon,
pytest, C/C++ compilers, cmake.

```sh
cd ros
pixi run -e dev <command>          # or: pixi shell -e dev
pixi run -e dev colcon build     # not --symlink-install: fails in this environment
pixi run -e dev colcon test && pixi run -e dev colcon test-result --verbose
```

`ros/.pixi` is a symlink to `/opt/extra/rpi-gentoo/ros-pixi` (the root
filesystem is nearly full); the pixi download cache is on `/opt/extra` too.
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` is set by the environment.

## On the car

The system image (read-only) carries the `car` environment and a built-in copy
of this workspace. The application (this workspace) is updated over the air
into a slot on the app partition, see the top-level README (`car-deploy`).
The `car` service runs `ros2 launch car_bringup car.launch.py`, which
includes `car_camera/launch/camera.launch.py`, `car_vision/launch/vision.launch.py`
and `car_drive/launch/drive.launch.py` when present. A Zenoh router
(`rmw_zenohd`) runs on the car, so the car works without the laptop; laptop
nodes join it as Zenoh clients: `sh tools/car-ros.sh <ros2 command>`.

## Packages and owners

All packages are `ament_python` and use standard message types only (no
custom `.msg`), so nothing needs compiling.

| package | contents |
|---|---|
| `car_bringup` | top-level launch files, per-car parameter YAML |
| `car_camera` | picamera2 node for the front and back cameras |
| `car_vision` | semaphore detector, sign/box detector (ONNX), its models |
| `car_drive` | L298N motor node, IR line sensors, kinematics, odometry, drive controller, simulator |

Training code and datasets for `car_vision` live outside the workspace, in
`../vision/` (not shipped to the car).

## Interfaces

Conventions: REP-103 (x forward, y left, z up, angles CCW positive), SI
units. "Front" is the end with the front camera; the car drives both ways and
the controller says which end currently leads.

| topic | type | publisher | notes |
|---|---|---|---|
| `/camera/front/image_raw`, `/camera/back/image_raw` | `sensor_msgs/Image` (`bgr8`) | car_camera | frame_id `camera_front_optical` / `camera_back_optical` |
| `/camera/front/image_raw/compressed`, `.../back/...` | `sensor_msgs/CompressedImage` (jpeg) | car_camera | for viewing/recording on the laptop |
| `/camera/front/camera_info`, `.../back/...` | `sensor_msgs/CameraInfo` | car_camera | when calibrated |
| `/vision/semaphore` | `std_msgs/String` | car_vision | `red`, `yellow`, `green` or `none`; every processed frame, at least 5 Hz |
| `/vision/detections` | `vision_msgs/Detection2DArray` | car_vision | header = source image header; `results[0].hypothesis.class_id` is the class name (`box`, `sign_<name>`, `semaphore_<colour>`), bbox in pixels of the published image |
| `/drive/active_end` | `std_msgs/String` | car_drive | `front` or `back`: the leading end; vision gives that camera priority |
| `/cmd_vel` | `geometry_msgs/Twist` | car_drive controller, teleop | `linear.x` m/s (+ toward the front camera), `angular.z` rad/s |
| `/drive/estop` | `std_msgs/Bool` | anyone | `true` stops the motors until `false` |
| `/drive/state` | `std_msgs/String` | car_drive | controller state, for debugging |
| `/line/front`, `/line/back` | `std_msgs/UInt8MultiArray` | car_drive | `data[i]` = 1 when channel i sees the line (polarity applied), channels from the car's left to right; on change and at 20 Hz |
| `/drive/wheel_speeds` | `sensor_msgs/JointState` | car_drive | `[left_wheel, right_wheel]`, velocity rad/s, effort = signed duty; `/drive/wheel_speeds_measured` from encoders |
| `/odom` + TF `odom -> base_link` | `nav_msgs/Odometry` | car_drive | dead reckoning |
| `/car/status` | `std_msgs/String` | car_bringup | running application version and directory, every 2 s |

Services: `/drive/start`, `/drive/stop` (`std_srvs/Trigger`, car_drive): the
controller idles until started (or `autostart:=true`) and publishes
`/cmd_vel` only while driving, so teleop can use it when idle. Simulator only:
`/sim/ground_truth`, `/sim/markers`, TF `map -> odom` (`ros2 launch car_drive sim.launch.py`).

## Hardware (40-pin header, BCM numbering)

| part | GPIO |
|---|---|
| L298N left motors: ENA (PWM), IN1, IN2 | 12 (RP1 pwm0 ch0), 16, 20 |
| L298N right motors: ENB (PWM), IN3, IN4 | 13 (RP1 pwm0 ch1), 21, 26 |
| IR boards (Funduino 3-channel TCRT5000, 3.3 V): front L, C, R | 23, 24, 25 |
| back L, C, R | 17, 27, 22 |
| HC-SR04 ultrasonic front left, centre, right, back: TRIG / ECHO (ECHO through a 5 V -> 3.3 V divider) | 14, 15, 18, 4 / 7, 8, 9, 10 |
| encoders, if fitted: left A/B, right A/B | 5, 6 / 19, 11 |
| I2C (IMU, ADC) | 2, 3 (`/dev/i2c-1`) |

PWM is the sysfs PWM chip whose device is `1f00098000.pwm`; GPIO lines are on
`/dev/gpiochip0` (pinctrl-rp1). `config/overlay/usr/local/bin/car-motor-test`
is a verified minimal example of both. Cameras: two Camera Module 3 (imx708)
on the CAM/DISP connectors; which one faces forward is a parameter.

## Testing on the laptop

Hardware modules (`picamera2`, `gpiod` line requests, sysfs PWM) are imported
or opened only by the hardware backends, so every node also runs on the
laptop with a simulated or file backend. When several people test at once,
give each their own `ROS_DOMAIN_ID` (default RMW, localhost discovery).
