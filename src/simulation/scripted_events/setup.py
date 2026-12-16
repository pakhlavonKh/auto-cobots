import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_scenarios'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'scenarios'), glob('scenarios/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AutoCobots Team',
    maintainer_email='autocobots@example.com',
    description='Scripted dynamic warehouse scenarios and the scenario event node.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'scenario_events = autocobots_scenarios.scenario_events:main',
            'build_world = autocobots_scenarios.world_builder:main',
        ],
    },
)
