import os
from glob import glob

from setuptools import setup

package_name = 'drive_controller'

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
    description='Differential-drive mixer: /cmd_vel -> left/right ESC pulse widths',
    license='BSD',
    entry_points={
        'console_scripts': [
            'drive_controller = drive_controller.node:main'
        ],
    },
)
