#!/bin/sh
# Install the application (ros/src) on the car over the air, while it runs.
#
# usage: sh tools/car-deploy.sh [--try] [--host ADDR]   build ros/src on the car, run it
#        sh tools/car-deploy.sh --status [--host ADDR]  what runs, what is installed
#        sh tools/car-deploy.sh --rollback [--host ADDR]
#
# The car builds the packages with colcon into a new slot on its application
# partition and switches to it with one rename; a power cut never leaves it
# without a working application, and a new version that keeps crashing at
# start is rolled back automatically. --try builds into RAM instead: nothing
# is written to the card, the car returns to the installed version at the
# next reboot. ADDR: default 10.55.0.1 (USB-C link), or the car's WiFi
# address. On the car: car-app status|rollback|use|prune.

set -eu
TOOLS=$(cd "$(dirname "$0")" && pwd)
PROJECT=$(dirname "$TOOLS")
mode=install
try=
host=
while [ $# -gt 0 ]; do
    case "$1" in
        --try) try=--try ;;
        --status) mode=status ;;
        --rollback) mode=rollback ;;
        --host) host=$2; shift ;;
        *) sed -n '2,/^$/s/^# \{0,1\}//p' "$0"; exit 1 ;;
    esac
    shift
done

ssh_car() {
    if [ -n "$host" ]; then
        ssh -F "$TOOLS/ssh_config" -o HostName="$host" car "$@"
    else
        ssh -F "$TOOLS/ssh_config" car "$@"
    fi
}

case "$mode" in
    status) ssh_car car-app status; exit ;;
    rollback) ssh_car car-app rollback; exit ;;
esac

src=$PROJECT/ros/src
ls "$src"/*/package.xml >/dev/null 2>&1 || { echo "no packages in $src" >&2; exit 1; }
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Version: time, content hash, and who deployed from where.
hash=$(cd "$src" && find . -type f ! -path '*/__pycache__/*' ! -name '*.pyc' -print0 \
    | sort -z | xargs -0 cat | sha256sum | cut -c1-12)
echo "$(date -u +%Y%m%dT%H%M%SZ) src:$hash from $(hostname)" > "$tmp/VERSION"
tar -c -f "$tmp/app.tar" --exclude=__pycache__ --exclude='*.pyc' \
    --exclude='*.egg-info' --exclude=.pytest_cache \
    -C "$tmp" VERSION -C "$PROJECT/ros" src
echo "deploying $(cat "$tmp/VERSION") ($(du -h "$tmp/app.tar" | cut -f1))${try:+, try only}"
ssh_car car-app install $try < "$tmp/app.tar"
