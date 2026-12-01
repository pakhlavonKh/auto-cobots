import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_human_avatars'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AutoCobots Team',
    maintainer_email='autocobots@example.com',
    description='Worker, visitor and child avatars with scripted walking trajectories.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'avatar_driver = autocobots_human_avatars.avatar_driver:main',
        ],
    },
)
