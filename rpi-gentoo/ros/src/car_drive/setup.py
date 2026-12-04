from glob import glob

from setuptools import find_packages, setup

package_name = 'car_drive'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='car',
    maintainer_email='car@example.org',
    description='Model car drive stack',
    license='MIT',
    entry_points={
        'console_scripts': [
            'motor_node = car_drive.motor_node:main',
            'line_sensor_node = car_drive.line_sensor_node:main',
            'encoder_node = car_drive.encoder_node:main',
            'odometry_node = car_drive.odometry_node:main',
            'controller_node = car_drive.controller_node:main',
            'sim_node = car_drive.sim_node:main',
            'hw_check = car_drive.backends:main',
        ],
    },
)
