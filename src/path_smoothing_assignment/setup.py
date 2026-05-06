from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'path_smoothing_assignment'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Path Smoothing and Trajectory Control with Obstacle Avoidance',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_publisher_node = path_smoothing_assignment.waypoint_publisher:main',
            'trajectory_controller_node = path_smoothing_assignment.trajectory_controller:main',
            'obstacle_publisher = path_smoothing_assignment.obstacle_publisher:main',
        ],
    },
)
