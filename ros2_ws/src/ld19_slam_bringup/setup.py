from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'ld19_slam_bringup'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*'))),
        (os.path.join('share', package_name, 'web_ui'), glob(os.path.join('web_ui', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@example.com',
    description='2D SLAM bringup for LDRobot LD19 LiDAR on Raspberry Pi 4 (8GB).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scan_normalizer = ld19_slam_bringup.scan_normalizer:main',
            'uno_motor_bridge = ld19_slam_bringup.uno_motor_bridge:main',
            'amr_web_portal = ld19_slam_bringup.web_portal_node:main',
            'esp32_cam_node = ld19_slam_bringup.esp32_cam_node:main',
        ],
    },
)
