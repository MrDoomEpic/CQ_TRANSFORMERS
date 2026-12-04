from glob import glob

from setuptools import find_packages, setup

package_name = 'car_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['data/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='car',
    maintainer_email='car@example.org',
    description='Semaphore detector and ONNX sign/box detector',
    license='MIT',
    entry_points={
        'console_scripts': [
            'semaphore_node = car_vision.semaphore_node:main',
            'detector_node = car_vision.detector_node:main',
            'semaphore_render = car_vision.semaphore_render:main',
        ],
    },
)
