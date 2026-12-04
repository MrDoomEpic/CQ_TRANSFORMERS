# bash reads this for commands run over ssh (ssh car 'ros2 topic list'):
# give them the ROS 2 environment as login shells get it (profile.d).
if [ -z "${CAR_ENV_LOADED:-}" ] && [ -f /usr/local/lib/car/env.sh ]; then
    . /usr/local/lib/car/env.sh
fi
