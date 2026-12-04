#!/bin/sh
# Stop the persistent build namespace
#
# The holder is pid 1 of the build pid namespace: killing it takes every
# process inside with it. Only SIGKILL works from outside (an init without
# handlers ignores SIGTERM). The buildenv itself stays on disk.

set -eu

if [ ! -d "$NS_DIR" ]; then
    echo "No build namespace found"
    exit 0
fi

if [ -f "${NS_DIR}/pid" ]; then
    PID=$(cat "${NS_DIR}/pid")
    if [ "$(tr '\0' ' ' < "/proc/$PID/cmdline" 2>/dev/null)" = "sleep infinity " ]; then
        echo "Stopping build namespace (PID $PID)..."
        kill -9 "$PID" 2>/dev/null || true
        i=0
        while [ $i -lt 50 ] && kill -0 "$PID" 2>/dev/null; do
            sleep 0.1
            i=$((i + 1))
        done
    fi
fi

# Clean up namespace directory (keeps init.log of the last start elsewhere)
rm -rf "$NS_DIR"

echo "Build namespace stopped"
