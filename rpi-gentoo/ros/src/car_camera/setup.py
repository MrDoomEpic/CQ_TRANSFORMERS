from glob import glob

from setuptools import find_packages, setup

package_name = 'car_camera'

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
    zip_safe=True,
    maintainer='car',
    maintainer_email='car@example.org',
    description='Front and back camera node',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = car_camera.camera_node:main',
            'camera_check = car_camera.picamera2_backend:main',
        ],
    },
)
