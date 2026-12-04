"""Top-level launch of the car: status, drive, and on request cameras and
vision.

Each subsystem's own launch file is included when its package is installed
and its argument is true. Cameras and vision are heavy (both sensors
streaming, inference on all cores) and are off by default: start them by
hand (car-part start camera|vision), or at boot with camera:=true
vision:=true in /boot/car-launch.args.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# (launch argument, default, package, launch file in <share>/launch)
SUBSYSTEMS = [
    ("camera", "false", "car_camera", "camera.launch.py"),
    ("vision", "false", "car_vision", "vision.launch.py"),
    ("drive", "true", "car_drive", "drive.launch.py"),
]


def generate_launch_description():
    actions = [Node(package="car_bringup", executable="status", name="car_status")]
    for arg, default, pkg, name in SUBSYSTEMS:
        actions.append(DeclareLaunchArgument(arg, default_value=default,
                                             description=f"start {pkg}"))
        try:
            share = get_package_share_directory(pkg)
        except PackageNotFoundError:
            actions.append(LogInfo(msg=f"{pkg} is not installed: skipped"))
            continue
        path = os.path.join(share, "launch", name)
        if not os.path.exists(path):
            actions.append(LogInfo(msg=f"{pkg} has no launch/{name}: skipped"))
            continue
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            condition=IfCondition(LaunchConfiguration(arg))))
    return LaunchDescription(actions)
