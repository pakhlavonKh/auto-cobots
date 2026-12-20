import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_rl_navigation'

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
    description='Gymnasium environment, SB3 RL policies, and safety-gated RL controller (AC-50).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'rl_navigation = autocobots_rl_navigation.node:main',
            'train_rl_nav = autocobots_rl_navigation.train:main',
            'benchmark_rl_nav = autocobots_rl_navigation.benchmark:main',
        ],
    },
)
