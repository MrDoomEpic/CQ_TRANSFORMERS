#!/bin/sh
# Run a command inside the build namespace
# Usage: ns-run.sh command [args...]
#
# The namespace is already pivot_root'd into the buildenv (_build/buildenv).
#
# Fixed mount points available:
#   /mnt/project   - project source tree (read-only)
#   /mnt/output    - build output directory (_build/output)
#   /mnt/stage3    - stage3 archives (_build/stage3, read-only)
#   /target/<arch> - per-arch target root filesystem
#   /work/<arch>   - per-arch intermediates (chroot, initramfs, image)

set -eu

if [ $# -eq 0 ]; then
    echo "Usage: $0 command [args...]" >&2
    exit 1
fi

# Skip leading -- argument separator if present
if [ "$1" = "--" ]; then
    shift
fi

# Check if namespace is running: the recorded pid must still be the holder
# (pid 1 of the build pid namespace, parked on "sleep infinity").
if [ ! -f "${NS_DIR}/pid" ]; then
    echo "Error: Build namespace not running. Run 'make buildenv' first." >&2
    exit 1
fi

PID=$(cat "${NS_DIR}/pid")
if [ "$(tr '\0' ' ' < "/proc/$PID/cmdline" 2>/dev/null)" != "sleep infinity " ]; then
    echo "Error: Build namespace not running (stale PID). Run 'make buildenv' first." >&2
    rm -rf "$NS_DIR"
    exit 1
fi

# Enter the namespace and run command
# -p enters PID namespace so /proc/self works
exec nsenter -t "$PID" -U -m -p env -i TERM="${TERM:-linux}" /bin/sh -l -c 'exec "$@"' -- "$@"
