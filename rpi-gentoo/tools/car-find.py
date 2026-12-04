"""Find the car on the local network(s) of this laptop (e.g. a phone
hotspot): every host with SSH open whose ed25519 host key is the car's.

usage: python3 -I tools/car-find.py          prints the car's address(es)
The car's host key is read from the build tree (_build/.../secrets/ssh);
then use: ssh -F tools/ssh_config -o HostName=ADDR car
"""
import concurrent.futures, ipaddress, os, socket, subprocess, sys

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
pub = os.path.join(root, "_build/buildenv/work/arm64/secrets/ssh/ssh_host_ed25519_key.pub")
want = open(pub).read().split()[1]

nets = []
for line in subprocess.run(["ip", "-4", "-o", "addr", "show", "scope", "global"],
                           capture_output=True, text=True).stdout.splitlines():
    f = line.split()
    iface, cidr = f[1], f[3]
    if iface.startswith(("wg", "docker", "virbr", "pitun")):
        continue
    net = ipaddress.ip_network(cidr, strict=False)
    if net.prefixlen < 22:          # large networks (e.g. eduroam): skip
        print(f"skipping {iface} {net} (too large to scan)", file=sys.stderr)
        continue
    nets.append((iface, net))

def ssh_open(ip):
    try:
        with socket.create_connection((str(ip), 22), timeout=0.6):
            return ip
    except OSError:
        return None

found = []
for iface, net in nets:
    print(f"scanning {iface} {net}", file=sys.stderr)
    with concurrent.futures.ThreadPoolExecutor(128) as pool:
        hosts = [ip for ip in pool.map(ssh_open, net.hosts()) if ip]
    for ip in hosts:
        keys = subprocess.run(["ssh-keyscan", "-T", "3", "-t", "ed25519", str(ip)],
                              capture_output=True, text=True).stdout
        if want in keys:
            found.append(str(ip))
            print(ip)
if not found:
    sys.exit("car not found (same network? car booted and on WiFi?)")
