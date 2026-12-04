# Interactive login shells (bash) get the ROS 2 environment: ros2, the car
# application packages, Zenoh. car-app status shows which application runs.
if [ -n "${BASH_VERSION:-}" ] && [ -z "${CAR_ENV_LOADED:-}" ] && [ -f /opt/car/activate.sh ]; then
    . /usr/local/lib/car/env.sh
fi
