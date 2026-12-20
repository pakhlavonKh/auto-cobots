import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_baselines'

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
    description='Static-map and reactive stop-and-wait navigation baselines (issue #56).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'stop_and_wait = autocobots_baselines.stop_and_wait_node:main',
            'baseline_info = autocobots_baselines.registry:main',
        ],
    },
)
