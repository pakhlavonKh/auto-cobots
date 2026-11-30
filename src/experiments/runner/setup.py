import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_runner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AutoCobots Team',
    maintainer_email='autocobots@example.com',
    description='Repeatable scenario execution and run verification for AutoCobots.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'waypoint_drive = autocobots_runner.waypoint_drive:main',
            'nav_route = autocobots_runner.nav_route:main',
            'slice_check = autocobots_runner.slice_check:main',
            'map_stats = autocobots_runner.map_stats:main',
        ],
    },
)
