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
    description='Person detection: 2D RGB detector (exported YOLO, ONNX Runtime) and '
                'metric 3D detection from depth + LiDAR legs with camera/LiDAR fusion.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'person_detector = autocobots_detection.detector_node:main',
            'evaluate_person_detector = autocobots_detection.evaluate:main',
            'train_person_detector = autocobots_detection.train:main',
            'person_detector_3d = autocobots_detection.detector3d_node:main',
            'evaluate_detections_3d = autocobots_detection.evaluate3d:main',
        ],
    },
)
