"""Real car: motor node (hardware backend), IR line sensors, odometry, controller.

    ros2 launch car_drive drive.launch.py                    # controller waits for /drive/start
    ros2 launch car_drive drive.launch.py autostart:=true
    ros2 launch car_drive drive.launch.py controller:=false  # teleop only
    ros2 launch car_drive drive.launch.py encoders:=true     # if encoders are fitted
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('car_drive'), 'config')
    car = LaunchConfiguration('car_params')
    ctl = LaunchConfiguration('controller_params')
    encoders = LaunchConfiguration('encoders')
    wheel_topic = PythonExpression([
        "'/drive/wheel_speeds_measured' if '", encoders,
        "'.lower() == 'true' else '/drive/wheel_speeds'"])
    return LaunchDescription([
        DeclareLaunchArgument('car_params', default_value=os.path.join(config, 'car.yaml'),
                              description='physical description of the car'),
        DeclareLaunchArgument('controller_params',
                              default_value=os.path.join(config, 'controller.yaml')),
        DeclareLaunchArgument('controller', default_value='true',
                              description='start the drive controller'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='controller starts driving without /drive/start'),
        DeclareLaunchArgument('encoders', default_value='false',
                              description='wheel encoders are fitted'),
        # respawn: if the motor node dies without cleaning up (SIGKILL), the
        # new instance resets the PWM to duty 0 when it opens the hardware
        Node(package='car_drive', executable='motor_node', name='motor_node',
             parameters=[car, ctl, {'backend': 'hardware'}],
             respawn=True, respawn_delay=2.0, output='screen'),
        Node(package='car_drive', executable='line_sensor_node', name='line_sensor_node',
             parameters=[car, ctl], respawn=True, respawn_delay=2.0, output='screen'),
        Node(package='car_drive', executable='encoder_node', name='encoder_node',
             parameters=[car, ctl], condition=IfCondition(encoders), output='screen'),
        Node(package='car_drive', executable='odometry_node', name='odometry_node',
             parameters=[car, ctl, {'wheel_speed_topic': wheel_topic}], output='screen'),
        Node(package='car_drive', executable='controller_node', name='drive_controller',
             parameters=[car, ctl, {'autostart': ParameterValue(
                 LaunchConfiguration('autostart'), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('controller')), output='screen'),
    ])
