# Car ROS 2 environment, for bash: the pixi "car" environment (ROS 2 Jazzy,
# libcamera, picamera2, ...), Zenoh as the ROS middleware, and the active
# application's colcon install (unless sourced with --no-app).
# Sourced by car-launch, car-app, car-zenohd and interactive login shells.

# The active application: a try run in RAM, the current slot on /app, or
# the one built into the image.
car_app_dir() {
    if [ -f /run/car/try/install/setup.bash ]; then
        echo /run/car/try
    elif [ -f /app/current/install/setup.bash ]; then
        readlink -f /app/current
    elif [ -f /opt/car/app/install/setup.bash ]; then
        echo /opt/car/app
    fi
}

# Activation scripts are not written for "set -e" or "set -u": relax both
# while sourcing, restore them at the end.
_car_flags=$-
set +eu

# The car tools (car-app, car-selftest, ...): sshd's default PATH for
# commands lacks /usr/local.
case ":$PATH:" in
    *:/usr/local/sbin:*) ;;
    *) PATH=/usr/local/sbin:/usr/local/bin:$PATH ;;
esac

. /opt/car/activate.sh
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_LOG_DIR=/tmp/ros-log
# The pixi environment limits DDS discovery to localhost; Zenoh does not
# use it, the router on this machine connects the laptop.
unset ROS_AUTOMATIC_DISCOVERY_RANGE

if [ "${1:-}" != --no-app ]; then
    _car_app=$(car_app_dir)
    if [ -n "$_car_app" ]; then
        . "$_car_app/install/setup.bash"
    fi
    unset _car_app
fi

export CAR_ENV_LOADED=1

case $_car_flags in *e*) set -e ;; esac
case $_car_flags in *u*) set -u ;; esac
unset _car_flags
