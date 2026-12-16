import os

from setuptools import find_packages, setup

package_name = 'autocobots_metrics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AutoCobots Team',
    maintainer_email='autocobots@example.com',
    description='Trajectory recording and ATE/RPE metrics for AutoCobots.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'trajectory_recorder = autocobots_metrics.trajectory_recorder:main',
            'evaluate_run = autocobots_metrics.evaluate_run:main',
            'map_ghosting = autocobots_metrics.map_ghosting:main',
            'summarize_baseline = autocobots_metrics.summarize_baseline:main',
            'perception_recorder = autocobots_metrics.perception_recorder:main',
            'evaluate_perception = autocobots_metrics.evaluate_perception:main',
        ],
    },
)
