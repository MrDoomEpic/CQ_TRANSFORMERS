"""Edge-event reader for GPIO inputs (gpiod). Hardware only, no ROS imports.

Runs on its own on the car for a wiring check (reads only, changes nothing):
    python3 gpio_inputs.py 24 25 [--seconds 10]
"""
import sys
import threading
import time

GPIOCHIP = '/dev/gpiochip0'


class GpioEdgeReader:
    """Requests input lines with edge detection and reports every edge.

    callback(index, level, t): index into `pins`, level 0/1 after the edge,
    t = kernel time stamp of the edge in seconds (CLOCK_MONOTONIC, as
    time.monotonic()). idle(t) is called at least every `tick` seconds and
    may return the next time it wants to be called (monotonic seconds).
    Both run in the reader thread.
    """

    def __init__(self, pins, callback, idle=None, bias='as_is', tick=0.25,
                 gpiochip=GPIOCHIP, consumer='car_drive'):
        import gpiod
        from gpiod.line import Bias, Direction, Edge
        self._rising = gpiod.EdgeEvent.Type.RISING_EDGE
        self._active = gpiod.line.Value.ACTIVE
        self.pins = list(pins)
        self.callback, self.idle, self.tick = callback, idle, tick
        bias = {'as_is': Bias.AS_IS, 'disabled': Bias.DISABLED,
                'pull_up': Bias.PULL_UP, 'pull_down': Bias.PULL_DOWN}[bias]
        self.request = gpiod.request_lines(gpiochip, consumer=consumer, config={
            tuple(self.pins): gpiod.LineSettings(direction=Direction.INPUT,
                                                 edge_detection=Edge.BOTH, bias=bias)})
        self._index = {pin: i for i, pin in enumerate(self.pins)}
        self._stop = threading.Event()
        self._thread = None

    def levels(self):
        return [int(v == self._active) for v in self.request.get_values(self.pins)]

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        wake = None
        while not self._stop.is_set():
            timeout = self.tick
            if wake is not None:
                timeout = min(timeout, max(0.0, wake - time.monotonic()))
            if self.request.wait_edge_events(timeout):
                for ev in self.request.read_edge_events():
                    self.callback(self._index[ev.line_offset],
                                  int(ev.event_type == self._rising),
                                  ev.timestamp_ns / 1e9)
            if self.idle is not None:
                wake = self.idle(time.monotonic())

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self.request.release()


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description='Print the levels and edges of GPIO inputs.')
    ap.add_argument('pins', type=int, nargs='+')
    ap.add_argument('--seconds', type=float, default=5.0)
    ap.add_argument('--bias', default='as_is')
    args = ap.parse_args(argv)
    t0 = time.monotonic()
    count = [0]

    def edge(index, level, t):
        count[0] += 1
        print(f'{t - t0:8.4f} s  GPIO{args.pins[index]} -> {level}', flush=True)

    reader = GpioEdgeReader(args.pins, edge, bias=args.bias, consumer='car_drive-check')
    try:
        print('levels:', dict(zip(args.pins, reader.levels())), flush=True)
        reader.start()
        time.sleep(args.seconds)
    finally:
        reader.close()
    print(f'{count[0]} edges in {args.seconds:g} s')
    return 0


if __name__ == '__main__':
    sys.exit(main())
