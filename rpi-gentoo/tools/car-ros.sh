#!/bin/sh
# Run a ROS 2 command on this laptop, connected to the car: the laptop's
# nodes are Zenoh clients of the router on the car (rmw_zenoh), so they see
# the car's topics and the car sees theirs; all traffic goes through the
# car's router (the car's own nodes only accept local connections).
#
# usage: sh tools/car-ros.sh [--host ADDR] <command...>
#   sh tools/car-ros.sh ros2 topic list
#   sh tools/car-ros.sh ros2 topic echo /car/status
#   sh tools/car-ros.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard
#   sh tools/car-ros.sh rqt_image_view /camera/front/image_raw/compressed
# ADDR: the car's address, default 10.55.0.1 (the USB-C link); its WiFi
# address once it is on a network.

set -eu
host=10.55.0.1
if [ "${1:-}" = --host ]; then
    host=$2
    shift 2
fi
[ $# -gt 0 ] || { sed -n '2,/^$/s/^# \{0,1\}//p' "$0"; exit 1; }
ROS=$(cd "$(dirname "$0")/../ros" && pwd)
PIXI=${PIXI:-$HOME/.pixi/bin/pixi}
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"tcp/$host:7447\"]"
# The ros2 CLI daemon caches the graph of the Zenoh session it started with
# and goes stale when the car reboots or its address changes: start fresh.
"$PIXI" run --manifest-path "$ROS/pixi.toml" -e dev --frozen ros2 daemon stop >/dev/null 2>&1 || true
exec "$PIXI" run --manifest-path "$ROS/pixi.toml" -e dev --frozen "$@"
