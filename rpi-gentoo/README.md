# rpi-gentoo: Raspberry Pi 5 model car image

Minimal Gentoo (glibc, OpenRC, busybox) for a Raspberry Pi 5 running a ROS 2
Jazzy car application: camera image recognition and motor control. Build:
`make all` (see CLAUDE.md). Output: `_build/output/arm64/rpi5-car.img`.

The card holds a read-only system and an application store:

| Partition | Contents | Written |
|-----------|----------|---------|
| 1 `CARBOOT` (FAT) | firmware, kernel, initramfs, `config.txt`, `wpa_supplicant.conf`, `authorized_keys` | never by the car; edit from a PC |
| 2 system (squashfs) | Gentoo + the ROS 2 environment + a built-in copy of the application | never; replaced by flashing |
| 3 `CARAPP` (ext4) | application versions installed over the air | only during `car-deploy`, seconds |

Everything else the running car writes goes to RAM and is gone at the next
boot, so pulling the battery cannot damage the card.

## Flash and first boot

1. Write the image (replace the device; this erases the card):

       sudo dd if=_build/output/arm64/rpi5-car.img of=/dev/sdX bs=4M conv=fsync status=progress

2. Optionally, on the FAT partition (label `CARBOOT`) edit
   - `wpa_supplicant.conf`: WiFi name, password, country code
   - `authorized_keys`: more SSH public keys (the development laptop's
     `~/.ssh/rpi-car` key is built in)
   - `config.txt`: only if your wiring differs from [Wiring](#wiring)

3. Boot the Pi. `car-selftest` checks the ROS environment, cameras, GPIO,
   I2C and PWM. HDMI and the debug UART connector give a root shell without
   a password.

Updating the system (OS, ROS packages, drivers) means rebuilding and
flashing again; the application is updated over the air (below).

## Over the USB-C cable

Powered from a computer through its USB-C port, the Pi is also a USB device
for that computer (gadget mode): a serial console with a root shell
(`/dev/serial/by-id/usb-rpi-gentoo_rpi-car-if02`, i.e. `/dev/ttyACM0`) and a
network link (car `10.55.0.1`, computer `10.55.0.2` by DHCP). No WiFi or
monitor needed:

    ssh -F tools/ssh_config car                    # root shell (bash, ROS environment)
    python3 -I tools/car-run.py 'car-selftest'     # a command over the serial console

The same works over WiFi with the car's address (`--host ADDR` for the
tools below, `ssh -F tools/ssh_config -o HostName=ADDR car`).

## The application (ROS 2)

The application is the colcon workspace in `ros/src` (see `ros/README.md`
for packages, topics and the pixi environments). On the car the `car`
service runs `ros2 launch car_bringup car.launch.py` from the active
application, and a Zenoh router (`zenohd` service, tcp/7447) connects the
nodes, on the car and from the laptop.

    sh tools/car-deploy.sh               # build ros/src on the car, switch to it
    sh tools/car-deploy.sh --try         # same, in RAM only (back at the next reboot)
    sh tools/car-deploy.sh --status      # what runs, installed versions
    sh tools/car-deploy.sh --rollback    # back to the previous version
    sh tools/car-ros.sh ros2 topic list  # ROS on the laptop, joined to the car
    sh tools/car-ros.sh ros2 topic echo /car/status

A deploy builds into a new slot on the application partition and switches
to it with one rename, then restarts the application; a new version whose
launch keeps exiting within a minute is rolled back automatically. Without a
working installed version the car runs the copy built into the image. On the
car, `car-app status|rollback|use <slot>|builtin|prune` does the same by
hand; output goes to syslog (`logread | grep car`).

## Wiring

40-pin header, BCM GPIO numbers. The Pi's GPIOs are 3.3 V only: power the
sensors from 3.3 V so their outputs never put 5 V on a GPIO.

| Part | Signal | GPIO | Header pin |
|------|--------|------|------------|
| Regulator (5.1-5.2 V, 5 A) | +5 V in, GND | | 2 and 4, 6 and 9 |
| L298N, left motors (OUT1/OUT2) | ENA (PWM), IN1, IN2 | 12, 16, 20 | 32, 36, 38 |
| L298N, right motors (OUT3/OUT4) | ENB (PWM), IN3, IN4 | 13, 21, 26 | 33, 40, 37 |
| L298N | GND | | 34 |
| IR board, front (3 channels) | L, C, R | 23, 24, 25 | 16, 18, 22 |
| IR board, front | VCC (3.3 V!), GND | | 17, 20 |
| IR board, back (3 channels) | L, C, R | 17, 27, 22 | 11, 13, 15 |
| IR board, back | VCC (3.3 V!), GND | | 1, 14 |
| HC-SR04 front left / centre / right, back | TRIG | 14 / 15 / 18, 4 | 8 / 10 / 12, 7 |
| HC-SR04 front left / centre / right, back | ECHO via 4.7k/6.8k divider | 7 / 8 / 9, 10 | 26 / 24 / 21, 19 |
| HC-SR04 | VCC 5 V from the regulator, GND | | -, 25 and 30 |
| I2C (IMU, ADC, expander) | SDA, SCL | 2, 3 | 3, 5 |
| Encoders, if fitted | left A/B, right A/B | 5, 6 / 19, 11 | 29, 31 / 35, 23 |
| Reserved (HAT EEPROM) | ID_SD, ID_SC | 0, 1 | 27, 28 |

The same, drawn as the header: `docs/wiring.html`. Every GPIO is in use once the
optional encoders are fitted.

- L298N: remove the ENA/ENB jumpers (the Pi drives them with PWM). Battery +
  to `12V`, battery - to `GND`, and that `GND` also to the Pi. Keep the 5V-EN
  jumper if the battery is 12 V or less; never connect the L298N `5V` pin
  to the Pi. Both motors of a side go in parallel on its OUT pair.
- The motors stay off while the Pi boots: ENA/ENB are pulled low until
  software enables PWM (`config.txt`: `dtoverlay=pwm-2chan,pin=12,...`), and
  `car-motors-off` zeroes the PWM whenever the application stops.
- IR boards: Funduino 3-channel TCRT5000 trackers (VCC, GND, L, C, R;
  digital outputs). They are sold for 5 V, but powered from 5 V their
  outputs carry 5 V: power them from 3.3 V (pin 1 or 17). If they misread at
  3.3 V, power them from 5 V and put a divider on each output (10 kOhm
  series, 20 kOhm to GND). L/C/R in the table assume each board's L is on
  the car's left; if the back board is mounted turned round, reverse
  `back_pins` in `ros/src/car_drive/config/car.yaml` instead of rewiring.
- HC-SR04: powered from 5 V, so their ECHO outputs swing to 5 V: each ECHO
  goes through a divider: 4.7 kOhm in series, 6.8 kOhm from the GPIO to GND
  (about 2.96 V at the pin; never the other way round, that gives only 2 V).
  TRIG works directly from 3.3 V. HC-SR04P modules can run from 3.3 V
  without dividers.
- Cameras: CAM/DISP 1 front (I2C bus 80000), CAM/DISP 0 back (I2C bus
  88000); verified on the car. Swap `front_camera` and `back_camera` in
  `ros/src/car_camera/config/camera.yaml` if they are ever re-plugged.
  Active Cooler on the FAN connector.
- Check the motor wiring with the wheels off the ground:
  `car-motor-test left 40 1`, `car-motor-test right -40 1`, `car-motor-test`
  (both sides). Forward = IN1/IN3 high; if a side runs backwards, swap its
  OUT wires; if one motor of a side fights the other, swap that motor's wires.

## Time

The Pi has no battery-backed clock. `ntpd` asks `10.55.0.2` (the computer on
the USB-C cable) and then `pool.ntp.org`. For the first to work, the
computer must serve NTP; with chrony add `allow 10.55.0.0/24` to
`/etc/chrony/chrony.conf` and restart it.
