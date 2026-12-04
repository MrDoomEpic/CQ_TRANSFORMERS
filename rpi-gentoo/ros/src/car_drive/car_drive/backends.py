"""Motor backends: the L298N on the Pi 5 (sysfs PWM + gpiod) and a simulated one.

No ROS and no package-relative imports here, so this file also runs on its
own on the car (`python3 backends.py --help`): a pin-level check at duty 0.
The hardware modules are imported/opened only by Rp1L298nBackend.
"""
import os
import sys
import time

LEFT, RIGHT = 0, 1
SIDE_NAMES = ('left', 'right')

GPIOCHIP = '/dev/gpiochip0'         # pinctrl-rp1: the 40-pin header
PWM_DEVICE = '1f00098000.pwm'       # RP1 pwm0 (dtoverlay=pwm-2chan,pin=12,...)
# side: (pwm channel, IN forward, IN reverse); EN = GPIO12 / GPIO13
DEFAULT_PINS = ((0, 16, 20), (1, 21, 26))


def l298n_levels(duty, brake, brake_duty=1.0):
    """(IN forward, IN reverse, EN duty 0..1) for a signed duty and brake flag.

    EN low = coast; EN high with IN1 == IN2 = brake (motor shorted).
    """
    if duty > 0.0:
        return 1, 0, min(duty, 1.0)
    if duty < 0.0:
        return 0, 1, min(-duty, 1.0)
    if brake:
        return 0, 0, brake_duty
    return 0, 0, 0.0


class MotorBackend:
    """Interface: set(side, duty, brake) and close(); close() is idempotent."""

    def set(self, side, duty, brake=False):
        raise NotImplementedError

    def stop(self):
        for side in (LEFT, RIGHT):
            self.set(side, 0.0, False)

    def close(self):
        raise NotImplementedError


class SimBackend(MotorBackend):
    """Keeps the last command; optionally appends every change to a trace file."""

    def __init__(self, trace_file=''):
        self.duty = [0.0, 0.0]
        self.brake = [False, False]
        self.closed = False
        self._trace = open(trace_file, 'a', buffering=1) if trace_file else None
        self._log('open')

    def _log(self, what):
        if self._trace:
            self._trace.write(f'{what} {self.duty[0]:+.4f} {self.duty[1]:+.4f} '
                              f'{int(self.brake[0])} {int(self.brake[1])}\n')

    def set(self, side, duty, brake=False):
        if self.closed:
            raise RuntimeError('backend is closed')
        if (duty, brake) != (self.duty[side], self.brake[side]):
            self.duty[side], self.brake[side] = duty, brake
            self._log('set')

    def close(self):
        if self.closed:
            return
        self.duty, self.brake, self.closed = [0.0, 0.0], [False, False], True
        self._log('close')
        if self._trace:
            self._trace.close()


def _write(path, value):
    with open(path, 'w') as f:
        f.write(str(value))


def find_pwmchip(sysfs_pwm='/sys/class/pwm', device=PWM_DEVICE):
    for name in sorted(os.listdir(sysfs_pwm)):
        chip = f'{sysfs_pwm}/{name}'
        if os.path.realpath(f'{chip}/device').endswith(device):
            return chip
    raise RuntimeError(
        f'PWM chip {device} not found: is dtoverlay=pwm-2chan,pin=12,func=4,'
        'pin2=13,func2=4 in /boot/config.txt?')


class SysfsPwm:
    def __init__(self, chip, channel, period_ns):
        self.chip, self.channel, self.period = chip, channel, period_ns
        self.path = f'{chip}/pwm{channel}'
        self.duty_ns = None
        if not os.path.isdir(self.path):
            _write(f'{chip}/export', channel)
            for _ in range(200):       # udev/mdev may need a moment
                if os.access(f'{self.path}/enable', os.W_OK):
                    break
                time.sleep(0.01)
        _write(f'{self.path}/enable', 0)
        _write(f'{self.path}/duty_cycle', 0)
        _write(f'{self.path}/period', period_ns)
        self.duty_ns = 0
        _write(f'{self.path}/enable', 1)

    def set(self, fraction):
        duty_ns = round(self.period * min(max(fraction, 0.0), 1.0))
        if duty_ns != self.duty_ns:
            _write(f'{self.path}/duty_cycle', duty_ns)
            self.duty_ns = duty_ns

    def close(self):
        errors = []
        for name, value in (('duty_cycle', 0), ('enable', 0)):
            try:
                _write(f'{self.path}/{name}', value)
            except OSError as e:
                errors.append(e)
        self.duty_ns = 0
        try:
            _write(f'{self.chip}/unexport', self.channel)
        except OSError as e:
            errors.append(e)
        if errors:
            raise errors[0]


class Rp1L298nBackend(MotorBackend):
    """L298N on the Pi 5: EN on the RP1 PWM (sysfs), IN lines through gpiod.

    duty_limit clips every EN duty (drive and brake): 0.0 makes the backend
    unable to power the motors, for pin-level checks.
    `request_lines` and `sysfs_pwm` are injectable for tests.
    """

    def __init__(self, pwm_frequency=1000.0, pins=DEFAULT_PINS, invert=(False, False),
                 brake_duty=1.0, duty_limit=1.0, gpiochip=GPIOCHIP,
                 pwm_device=PWM_DEVICE, sysfs_pwm='/sys/class/pwm',
                 request_lines=None, consumer='car_drive'):
        self.brake_duty, self.duty_limit = brake_duty, duty_limit
        self.closed = False
        self.pwms = [None, None]
        self.request = None
        self._state = [None, None]
        # side -> (IN forward, IN reverse)
        self.in_pins = [(rev, fwd) if inv else (fwd, rev)
                        for (_, fwd, rev), inv in zip(pins, invert)]
        self.all_pins = [p for pair in self.in_pins for p in pair]
        if request_lines is None:
            import gpiod
            from gpiod.line import Direction, Value
            self._hi, self._lo = Value.ACTIVE, Value.INACTIVE
            settings = gpiod.LineSettings(direction=Direction.OUTPUT,
                                          output_value=Value.INACTIVE)
            request_lines = gpiod.request_lines
        else:
            self._hi, self._lo = 1, 0
            settings = 'output-low'
        try:
            chip = find_pwmchip(sysfs_pwm, pwm_device)
            self.request = request_lines(gpiochip, consumer=consumer,
                                         config={tuple(self.all_pins): settings})
            period = round(1e9 / pwm_frequency)
            for side in (LEFT, RIGHT):
                self.pwms[side] = SysfsPwm(chip, pins[side][0], period)
                self._state[side] = (0, 0, 0.0)
        except BaseException:
            self.close()
            raise

    def write_raw(self, side, fwd, rev, en_duty):
        """Set the IN levels and the EN duty of a side (EN first to 0 on a change)."""
        if self.closed:
            raise RuntimeError('backend is closed')
        en_duty = min(en_duty, self.duty_limit)
        state = (fwd, rev, en_duty)
        if state == self._state[side]:
            return
        pwm = self.pwms[side]
        if (fwd, rev) != self._state[side][:2]:
            pwm.set(0.0)        # never switch the bridge under power
            pf, pr = self.in_pins[side]
            self.request.set_values({pf: self._hi if fwd else self._lo,
                                     pr: self._hi if rev else self._lo})
        pwm.set(en_duty)
        self._state[side] = state

    def set(self, side, duty, brake=False):
        self.write_raw(side, *l298n_levels(duty, brake, self.brake_duty))

    def close(self):
        """Motors off: EN duty 0 and PWM disabled, IN lines low, lines released."""
        if self.closed:
            return
        self.closed = True
        first = None
        for pwm in self.pwms:           # power off first, on both sides
            if pwm is not None:
                try:
                    pwm.close()
                except OSError as e:
                    first = first or e
        if self.request is not None:
            try:
                self.request.set_values({p: self._lo for p in self.all_pins})
            except Exception as e:      # noqa: B902 - keep releasing
                first = first or e
            try:
                self.request.release()
            except Exception as e:      # noqa: B902
                first = first or e
        if first:
            raise first


def main(argv=None):
    """Pin-level check of the hardware backend. The motors cannot move:
    the backend is opened with duty_limit 0, so EN stays low throughout."""
    import argparse
    import signal
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument('--hold', type=float, default=0.0,
                    help='after the check, hold "both forward" lines for N s '
                         '(to test kill/Ctrl-C cleanup from another shell)')
    ap.add_argument('--freq', type=float, default=1000.0)
    args = ap.parse_args(argv)
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: sys.exit(1))
    backend = Rp1L298nBackend(pwm_frequency=args.freq, duty_limit=0.0,
                              consumer='car_drive-hw_check')
    ok = True
    try:
        steps = [('coast', 0.0, False, (0, 0)), ('forward', 0.5, False, (1, 0)),
                 ('reverse', -0.5, False, (0, 1)), ('brake', 0.0, True, (0, 0))]
        for side in (LEFT, RIGHT):
            pf, pr = backend.in_pins[side]
            pwm = backend.pwms[side]
            for name, duty, brake, want in steps:
                backend.set(side, duty, brake)
                time.sleep(0.02)
                got = tuple(int(v == backend._hi)
                            for v in backend.request.get_values([pf, pr]))
                with open(f'{pwm.path}/duty_cycle') as f:
                    duty_ns = int(f.read())
                with open(f'{pwm.path}/period') as f:
                    period = int(f.read())
                good = got == want and duty_ns == 0 and period == round(1e9 / args.freq)
                ok &= good
                print(f'{SIDE_NAMES[side]:5} {name:8} IN(fwd GPIO{pf}, rev GPIO{pr})={got} '
                      f'want {want}  EN duty_cycle={duty_ns} ns period={period} ns  '
                      f'{"ok" if good else "FAIL"}', flush=True)
            backend.set(side, 0.0, False)
        if args.hold > 0:
            backend.set(LEFT, 0.5, False)
            backend.set(RIGHT, 0.5, False)
            print(f'holding forward lines (EN duty 0) for {args.hold:g} s', flush=True)
            time.sleep(args.hold)
    finally:
        backend.close()
        print('closed', flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
