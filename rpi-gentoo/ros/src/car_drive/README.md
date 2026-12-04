# car_drive

Movement of the model car: L298N motor node, IR line sensors, odometry, the
drive controller (state machine) and a 2D simulator for the laptop.
`ament_python`, standard messages only. All logic is plain Python with the
time passed in (`kinematics`, `motor_logic`, `controller`, `odometry`,
`line_logic`, `sim_core`), wrapped by thin ROS nodes; hardware modules
(`gpiod`, sysfs PWM) are opened only by `backends.Rp1L298nBackend` and
`gpio_inputs.GpioEdgeReader`.

## Nodes and topics

| node (executable) | subscribes | publishes |
|---|---|---|
| `motor_node` | `/cmd_vel`, `/drive/estop` | `/drive/wheel_speeds` |
| `line_sensor_node` (car only) | GPIO edge events | `/line/front`, `/line/back` |
| `odometry_node` | `/drive/wheel_speeds` (or `..._measured`), optionally `/imu/data` | `/odom`, TF `odom -> base_link` |
| `drive_controller` (`controller_node`) | `/line/*`, `/odom`, `/vision/semaphore`, `/vision/detections`, `/drive/estop` | `/cmd_vel`, `/drive/active_end`, `/drive/state`; services `/drive/start`, `/drive/stop` (`std_srvs/Trigger`) |
| `sim_node` (laptop only) | `/drive/wheel_speeds`, `/odom` | `/line/front`, `/line/back`, `/vision/semaphore`, `/vision/detections`, `/sim/ground_truth`, `/sim/markers`, TF `map -> odom` |
| `encoder_node` (optional, untested) | GPIO edge events, `/drive/wheel_speeds` | `/drive/wheel_speeds_measured` |

Message definitions owned by this package:

- **`/line/front`, `/line/back`: `std_msgs/UInt8MultiArray`.** `data[i]` is 1
  when channel `i` of that board sees the line (dark tape) and 0 otherwise;
  the board polarity is already applied. Channels are ordered from the car's
  left (+y of `base_link`) to its right, for both boards (not relative to the
  driving direction). `layout.dim[0]` = (`channel`, size n). Published on
  every debounced change and at 20 Hz as a heartbeat; the controller stops
  (`SENSOR_STALE`) if the leading board is silent for 0.5 s.
- **`/drive/wheel_speeds`: `sensor_msgs/JointState`**, `name = [left_wheel,
  right_wheel]`, `velocity` = wheel speed in rad/s that the applied duty
  stands for (after ramps, limits, deadband), `effort` = signed PWM duty
  -1..1. 50 Hz. `/drive/wheel_speeds_measured` has the same layout with
  `position` (rad) and measured `velocity`.
- `/drive/state`: the hold name if the controller is held, else the base
  state (lists below). `/drive/active_end`: `front` or `back`. Both on change
  and at 5 Hz.

IR hardware: two Funduino 3-channel TCRT5000 boards (pins VCC GND L C R,
digital comparator outputs, powered from 3.3 V), one at each end.

| board | L | C | R | topic, `data[0..2]` |
|---|---|---|---|---|
| front | GPIO 23 | GPIO 24 | GPIO 25 | `/line/front` = [car-left, centre, car-right] |
| back | GPIO 17 | GPIO 27 | GPIO 22 | `/line/back` = [car-left, centre, car-right] |

`front_pins` / `back_pins` list the GPIOs **from the car's left to its
right** (seen from above, front camera pointing away from you); `data[i]` is
the pin at index `i`. The lists above assume that each board's L is on the
car's left. A board mounted turned round (typically the back one, if it is
fitted as a mirror image of the front one) has its L on the car's right:
reverse that list (`back_pins: [22, 27, 17]`). The controller needs no other
change for the back end: with the back end leading, "left of travel" is the
car's right, and it accounts for that itself (`controller.py`, `_follow`).

Frames: `base_link` is the centre of the four wheels (the point the car
turns about), x toward the front camera.

## Running

```sh
cd ros
pixi run -e dev colcon build --packages-select car_drive
pixi run -e dev bash -c 'source install/setup.bash && ros2 launch car_drive sim.launch.py rviz:=true'
```

`sim.launch.py` arguments: `channels:=N` (IR channels per board; default 0 =
as many as pins in `car.yaml`, i.e. the car's two 3-channel boards), `course:=file.yaml`, `controller:=false`,
`autostart:=false`, `rviz:=true`, `car_params:=`, `controller_params:=`,
`sim_params:=`. The simulated semaphore turns green 2 s after the start.

On the car: `ros2 launch car_drive drive.launch.py` (`autostart:=true` to
drive without `/drive/start`, `controller:=false` for teleop only,
`encoders:=true` if encoders are fitted). The controller starts in `IDLE`:

```sh
ros2 service call /drive/start std_srvs/srv/Trigger     # -> WAIT_GREEN -> FOLLOW
ros2 service call /drive/stop std_srvs/srv/Trigger      # -> IDLE
ros2 topic pub -1 /drive/estop std_msgs/msg/Bool '{data: true}'
```

Teleop (laptop, connected to the car's Zenoh router or to the simulation):

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=1.0
```

In `IDLE` and `DONE` the controller does not publish `/cmd_vel`, so teleop
has the topic to itself (or launch with `controller:=false`). The motor node
stops 0.2 s after the last command, so keep a key pressed (`k` stops).
teleop's defaults (0.5 m/s, 1 rad/s) are close to the car's top speed: start
with the values above.

Without ROS: `python -m car_drive.closed_loop [course.yaml] [name=value ...]`
runs controller + motor logic + odometry + simulator with stepped time and
prints the event log (for tuning; any parameter can be overridden).

Hardware checks on the car, no ROS needed, the motors cannot move (EN duty is
clamped to 0): `python3 backends.py [--hold 20]` exercises the direction
lines and the PWM set-up, `python3 gpio_inputs.py 24 25` prints the IR levels
and edges.

## Parameters

`config/car.yaml` (`/**`, read by every node): the physical car. **All values
are placeholders** until measured, see "Measuring the car".

| parameter | placeholder | meaning |
|---|---|---|
| `track_width` | 0.13 m | left to right wheel centre lines |
| `wheelbase` | 0.115 m | front to rear axle (simulator markers only) |
| `wheel_radius` | 0.03365 m | measured (67.3 mm wheels) |
| `skid_factor` | 1.5 | effective track / `track_width`: turn slip of the skid-steer car, used by the kinematics and the odometry |
| `max_wheel_speed` | 0.6 m/s | ground speed at 100 % duty |
| `min_duty` | 0.35 | duty at which the car just starts to move (deadband compensation) |
| `left_gain`, `right_gain` | 1.0 | per-side trim, > 1 for the weaker side |
| `invert_left`, `invert_right` | false | swap a side's direction pins |
| `front_sensor_x`, `back_sensor_x` | +0.10, -0.10 m | IR boards along `base_link` x |
| `channel_spacing` | 0.015 m | centre to centre of neighbouring TCRT5000s (MEASURE) |
| `front_pins`, `back_pins` | [23, 24, 25], [17, 27, 22] | BCM GPIOs of each board, car left to right (not a placeholder) |
| `front_line_is_high`, `back_line_is_high` | true | board OUT level over the dark line. **VERIFY**: sellers disagree |

Motor node (`config/controller.yaml`, defaults in `params.py`): `backend`
(`hardware`/`sim`), `rate` 50 Hz, `pwm_frequency` 1000 Hz, `max_duty` 1.0,
`max_accel` 1.5 and `max_decel` 3.0 m/s^2 (at the wheel), `brake_time` 0.06 s,
`brake_duty` 1.0 (0: coast instead of braking), `cmd_timeout` 0.2 s.

duty = `min_duty` + (1 - `min_duty`) x gain x |wheel speed| / `max_wheel_speed`;
wheel speeds = v -/+ w x `track_width` x `skid_factor` / 2, scaled down together
if one exceeds `max_wheel_speed`. Each side ramps with `max_accel`/`max_decel`.
A stop or a reversal ramps down to zero, brakes for `brake_time` (EN high,
IN1 = IN2 = low) and only then ramps up the other way. Watchdog (no
`/cmd_vel` for `cmd_timeout`) and `/drive/estop` cut the duty at once, brake,
then coast. `backend.close()` (EN duty 0, PWM disabled and unexported, IN low,
lines released) runs on normal exit, exceptions, SIGINT, SIGTERM and SIGHUP.

Line sensor node: `debounce_ms` 3, `bias` `as_is`, `publish_rate` 20,
`resync_period` 0.5 s (re-reads the levels in case an edge event was lost),
`polarity_warn_after` 3 s. Polarity help: a tape is narrower than a board, so
no tape makes a board read "line" on all three channels for long, or on both
outer channels with the centre clear. The line sensor node warns when a
board does (inverted `*_line_is_high`, board too far from the floor, dark
floor, trimmers); the controller refuses `/drive/start` in that case
(`check_polarity`) and aborts a run after `junction_max_distance` (0.10 m)
of "all dark".

Odometry: `wheel_speed_topic`, `use_imu` + `imu_topic`, `publish_tf`,
`odom_frame`, `base_frame`.

Controller: every field of `ControllerParams` in `controller.py` is a
parameter of the same name (angles as `<name>_deg`), with a comment there.
The ones to tune first: `follow_speed`, `follow_kp`, `edge_rate`,
`line_lost_distance`, `corner_mode`, `corner_stop_fraction`, `pivot_rate`,
`pivot_max_angle_deg`, `pivot_lead_max_angle_deg`, `pivot_initial_direction`,
`wait_for_green`, `stop_on_red`, `box_action`, `box_stop_height_px`,
`sign_actions`, `image_width`.

Simulator (`config/sim.yaml`): `sim_*_scale` make the simulated car differ
from `car.yaml` (speed, start-up duty, slip, left/right strength),
`sim_motor_tau`, `sim_wheel_noise`, `sim_sensor_flip`, `simulate_vision`.
Course format: `car_drive/course.py`.

## Controller

Base states: `IDLE` -> (`/drive/start`) -> `WAIT_GREEN` -> (green) ->
`FOLLOW` -> (line ended) -> `CORNER_ADVANCE` -> `CORNER_SETTLE` -> `PIVOT`
-> `PIVOT_SETTLE` (-> `PIVOT_FINE`) -> `FOLLOW` ...; `DONE` when no further
line is found or a `finish` sign is seen.
Holds freeze the base state, command zero and resume it afterwards:
`ESTOP`, `SENSOR_STALE`, `STOP_RED`, `SIGN_STOP`, `STOP_OBSTACLE`.

**Line following** uses the board of the leading end only. `angular.z > 0`
steers left of the direction of travel whichever end leads; only `linear.x`
changes sign.
- Boards with 3 or more channels (this car: 3): proportional control on the
  position of the tape under the board. If more than `line_max_channels` neighbouring
  channels are dark, a second tape has joined (corner or crossing): the car
  keeps its heading for `junction_distance` and ignores the joining tape.
- Single-channel boards (still supported, `front_pins: [24]`): edge following. On the tape
  the car drives and drifts slowly to the tape's left edge; off the tape it
  creeps and swings back. If the tape is not found within `edge_swing_max`
  to either side, the line has ended.
- Two-channel boards work but resolve sharp corners poorly (see Limits).

**Corners / zig-zag.** When the line ends under the leading board, the car
drives on until its centre is `corner_stop_fraction` (0.55) of the sensor
distance short of the line end, stops and turns in place. While it turns, both boards
are watched (`corner_mode: auto`): the first board whose middle reaches a
line that is not the line the car came on wins, and its end becomes the
leading end. At a sharp zig-zag corner that is the trailing board after a
turn of roughly the corner angle, so the car leaves the corner driving the
other way round (`/drive/active_end` flips) instead of turning by 180
degrees minus that angle. At a shallow bend the leading board wins and the
car has simply turned in place. The search sweeps `pivot_max_angle` (130 degrees of
odometry) one way, then the other; the leading board may take a line only
within `pivot_lead_max_angle` (75 degrees) of the old heading, because a
line further round is behind the car (the leg it came on, or one the
trailing board reaches sooner); the first direction is what a multi-channel board saw of the
next leg just before the corner, else the opposite of the previous corner
(zig-zags alternate), else `pivot_initial_direction`. The old line is
recognised by the order of events (the trailing board stands on it when the
turn starts and meets it first on the way back; after a bend the car ran
wide on, the first line the trailing board meets is the old one), not by an
accurate angle.
`corner_mode: reverse` allows only the trailing end to take over, `turn` only
the leading end, `stop` ends the run at the first line end.

**Semaphore.** `WAIT_GREEN` needs `green_confirm` consecutive `green`
messages. While driving, `red` (and `yellow` if `yellow_stops`) holds the car
until green, or until no red has been seen for `red_release_after` seconds.

**Vision hooks** (`/vision/detections`, by default only from the camera of
the leading end; the camera is taken from `header.frame_id`):
- `box`: "near" if the bbox is at least `box_stop_height_px` high and its
  centre is within the middle `box_lane_fraction` of the image. `box_action`:
  `stop` (wait until it is gone for `box_clear_time`), `reverse` (swap the
  leading end and follow the line back), `ignore`.
- `sign_<name>`: `sign_actions` maps names to actions, e.g.
  `['stop=stop:3', 'slow=speed:0.5:5', 'left=left', 'finish=finish']`:
  `stop:SECONDS`, `speed:FACTOR[:SECONDS]`, `reverse`, `left`/`right` (first
  direction of the next pivot), `finish`, `ignore`. A sign triggers at
  `sign_trigger_height_px`, once per `sign_cooldown`.
- New behaviours: add a method and register it in `sign_handlers` /
  `box_handlers` of `DriveController`; new states go into `_handlers`.

## Measuring the car

| parameter | how |
|---|---|
| `track_width` | ruler, centre of a left tyre to centre of the right tyre |
| `wheelbase` | ruler, front axle to rear axle |
| `wheel_radius` | wheel diameter / 2; better: roll the car 10 wheel turns, distance / (20 pi) |
| `front_sensor_x`, `back_sensor_x` | ruler, from the centre of the four wheels to the sensor LEDs, along the car (back is negative) |
| `channel_spacing` | centre to centre of two neighbouring TCRT5000s on a board |
| `front_pins`, `back_pins` order | car on the floor, `ros2 topic echo /line/front`: slide a strip of tape under the sensor on the car's LEFT of the front board: `data` must be `[1, 0, 0]`; under the right one `[0, 0, 1]`. The same for `/line/back`, again with the car's left (not the board's L). If a board shows the mirror image, reverse its pin list |
| `*_line_is_high` | car on the tape: `/line/front` and `/line/back` must read `[0, 1, 0]`, on the bare floor `[0, 0, 0]`, lifted off the floor `[1, 1, 1]`. `[1, 0, 1]` on the tape and `[1, 1, 1]` on the floor mean inverted: set the parameter to false. Adjust the three trimmers so that each LED switches cleanly at the tape edge, at the mounted height |
| `min_duty` | wheels on the ground, `car-motor-test both N 1` with rising N until the car reliably moves: `min_duty` = N / 100. Repeat for a pivot (one side negative) and use the larger |
| `max_wheel_speed` | drive straight at a known duty D (e.g. 70 %) for T seconds, measure the distance: speed / ((D - `min_duty`) / (1 - `min_duty`)) |
| `left_gain`, `right_gain` | drive straight 2 m by teleop: if the car curves left, the left side is weaker: raise `left_gain` until it runs straight |
| `skid_factor` | teleop turn in place at `angular.z` = 1.5 rad/s for the time of 10 commanded turns (41.9 s), count the real turns N: multiply `skid_factor` by 10 / N |
| `invert_*` | `car-motor-test left 40 1`: the left wheels must roll forward (toward the front camera) |
| camera, vision: `image_width`, `box_stop_height_px`, `sign_trigger_height_px` | put a box / sign at the distance where the car should react and read the bbox height from `/vision/detections` |

## Tests

`pixi run -e dev colcon test --packages-select car_drive` (use a free
`ROS_DOMAIN_ID`): unit tests of kinematics, duty map, ramps/brake/reversal,
watchdog, estop, backends (fake sysfs and GPIO), debounce, odometry, encoder
decoding, the state machine; the pin assignment (3-channel boards, nothing on
the pins reserved for the ultrasonic sensors), channel order of both boards
and steering with either end leading; closed-loop runs of the zig-zag course
with the 3-channel boards (and 1 and 5 channels) and a miscalibrated
simulated car, plus a 60-run sample of the robustness sweep; ROS tests that
launch `sim.launch.py` and check the course is completed, that the line
sensor node (on a fake `gpiod`) maps GPIO 23/24/25 and 17/27/22 to
`data[0..2]`, and that the motor node switches off on SIGINT/SIGTERM/SIGHUP,
on the watchdog and on estop.

`python -m car_drive.closed_loop --sweep 300` runs the robustness sweep
(random speed, start-up duty, slip, side imbalance, noise, motor lag) and
reports failures by the ratio of true to calibrated speed.

## Limits and assumptions

- No encoders, no IMU: distances and angles are dead reckoning from the duty,
  only as good as `max_wheel_speed`, `min_duty` and `skid_factor`. The
  controller therefore ends every manoeuvre on a sensor event and uses
  odometry only for short distances and sweep limits. In the simulator sweep
  (600 randomised cars) the 3-channel car failed the course in 3 of 508 runs
  with the real speed between 0.9 and 1.6 times the calibrated one (two of
  them at the 63 degree bend, not at a zig-zag corner) and in 10 of 70 runs
  beyond 1.6 x, where it can overshoot a sharp corner and miss the next leg.
- Corners where the legs are closer than about 20 degrees cannot be told
  from the line the car came on. Two-channel boards need about 40 degrees.
- The "middle" of a board, which decides when a pivot has found a line, is
  its middle channel; with an even number of channels either of the two
  middle channels.
- After a corner the car is off the new leg by a few centimetres and up to
  about 30 degrees (it stops short of the corner on purpose); the follower
  pulls it in within the first 10-15 cm of the leg.
- A line end with nothing within the sweep is the end of the course (`DONE`).
- SIGKILL cannot be handled: `drive.launch.py` respawns the motor node, and
  opening the backend resets the PWM to duty 0.
