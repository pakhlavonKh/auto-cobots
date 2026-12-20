import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_dataset'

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
    description='Synthetic pedestrian dataset capture and rosbag2 run recording/replay '
                'for AutoCobots.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dataset_capture = autocobots_dataset.capture:main',
            'build_person_dataset = autocobots_dataset.build:main',
            'preview_person_dataset = autocobots_dataset.preview:main',
            'bag_record = autocobots_dataset.bag_record:main',
            'bag_to_run = autocobots_dataset.bag_to_run:main',
            'tf_filter = autocobots_dataset.tf_filter:main',
        ],
    },
)
