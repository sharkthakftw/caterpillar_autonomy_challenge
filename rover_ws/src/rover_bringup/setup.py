import os
from glob import glob

from setuptools import setup

package_name = 'rover_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='aviralshastri01042005@gmail.com',
    description='Launch file and parameter files for the rover control stack',
    license='BSD',
    entry_points={
        'console_scripts': [
            
        ],
    },
)
