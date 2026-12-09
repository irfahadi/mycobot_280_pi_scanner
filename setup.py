import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mycobot_280_pi_scanner'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'urdf'),
            glob(os.path.join('urdf', '*.urdf')) + glob(os.path.join('urdf', '*.dae')) + glob(os.path.join('urdf', '*.png'))),
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
        (os.path.join('share', package_name, 'udev'),
            glob(os.path.join('udev', '*.rules'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='robotics@example.com',
    description='ROS 2 upright + downward scanning controller for Elephant Robotics myCobot 280 M5 (and Pi).',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'rviz_scanner_node = mycobot_280_pi_scanner.rviz_scanner_node:main',
            'device_scanner_node = mycobot_280_pi_scanner.device_scanner_node:main',
            'check_m5_connection = mycobot_280_pi_scanner.check_m5:main',
            'agv_executor_node = mycobot_280_pi_scanner.agv_executor_node:main',
        ],
    },
)
