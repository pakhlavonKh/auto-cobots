import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'autocobots_detection'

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
    description='2D RGB person detector (exported YOLO, ONNX Runtime) publishing '
                'PersonDetection2DArray.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'person_detector = autocobots_detection.detector_node:main',
            'evaluate_person_detector = autocobots_detection.evaluate:main',
            'train_person_detector = autocobots_detection.train:main',
        ],
    },
)
