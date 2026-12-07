import os
from glob import glob

from setuptools import setup

package_name = 'arm_controller'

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
    description='N-joint arm controller: jog + configurable smooth sequences (hardware independent)',
    license='BSD',
    entry_points={
        'console_scripts': [
            'arm_controller = arm_controller.node:main'
        ],
    },
)
