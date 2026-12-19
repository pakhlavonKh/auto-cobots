import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_human_aware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AutoCobots Team',
    maintainer_email='autocobots@example.com',
    description='Human-aware adaptive navigation: role-aware speed limits, yielding and social costmap.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'human_aware_navigation = autocobots_human_aware.node:main',
        ],
    },
)
