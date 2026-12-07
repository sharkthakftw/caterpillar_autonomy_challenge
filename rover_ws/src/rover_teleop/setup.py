import os
from glob import glob

from setuptools import setup

package_name = 'rover_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='aviralshastri01042005@gmail.com',
    description='Low-latency UDP teleop bridge: operator state packets -> ROS topics, with watchdog',
    license='BSD',
    entry_points={
        'console_scripts': [
            'teleop_bridge = rover_teleop.node:main'
        ],
    },
)
