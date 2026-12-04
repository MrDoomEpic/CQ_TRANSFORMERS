"""Run a shell command on the car over its USB serial console.

The Pi, powered from this computer through its USB-C port, shows up as a
serial port (/dev/serial/by-id/*rpi-car*) with a root shell (see
config/overlay/etc/inittab). Prints the command output; exits 1 on failure.

usage: python3 -I tools/car-run.py [--dev /dev/ttyACMx] [--timeout S] '<command>'
"""
import glob, os, select, sys, termios, time, uuid

args = sys.argv[1:]
dev, timeout = None, 20.0
while args and args[0].startswith("--"):
    opt = args.pop(0)
    if opt == "--dev":
        dev = args.pop(0)
    elif opt == "--timeout":
        timeout = float(args.pop(0))
if not args:
    sys.exit(__doc__)
cmd = args[0]
if dev is None:
    ports = sorted(glob.glob("/dev/serial/by-id/*rpi-car*"))
    if not ports:
        sys.exit("no rpi-car serial port (/dev/serial/by-id/*rpi-car*)")
    dev = ports[0]

fd = os.open(dev, os.O_RDWR | os.O_NOCTTY)
attrs = termios.tcgetattr(fd)
attrs[0] = 0                                   # iflag
attrs[1] = 0                                   # oflag
attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
attrs[3] = 0                                   # lflag: raw
attrs[4] = attrs[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, attrs)

def read_for(seconds):
    out, end = b"", time.time() + seconds
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.1)
        if r:
            out += os.read(fd, 65536)
    return out

os.write(fd, b"\x03")                          # drop a half-typed line
read_for(0.3)                                  # drain
tag = uuid.uuid4().hex[:8]
# The gadget console loses bytes when a long line arrives in one burst
# (the shell never sees the final newline): send it in small pieces.
line = f"echo BEGIN{tag}; {cmd}; echo END{tag} rc=$?\r".encode()
for i in range(0, len(line), 16):
    os.write(fd, line[i:i + 16])
    time.sleep(0.01)
buf, end = b"", time.time() + timeout
while time.time() < end and f"END{tag}".encode() not in buf.split(f"echo END{tag}".encode())[-1]:
    r, _, _ = select.select([fd], [], [], 0.2)
    if r:
        buf += os.read(fd, 65536)
text = buf.decode(errors="replace").replace("\r", "")
start = text.rfind(f"\nBEGIN{tag}")
if start < 0:
    print(text)
    sys.exit("no answer from the shell (timeout)")
body = text[start + len(f"\nBEGIN{tag}"):]
body, _, tail = body.partition(f"END{tag}")
print(body.strip("\n"))
rc = tail.split("rc=")[-1].split()[0] if "rc=" in tail else "?"
sys.exit(0 if rc == "0" else 1)
