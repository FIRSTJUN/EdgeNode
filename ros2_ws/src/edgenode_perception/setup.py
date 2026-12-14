from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'edgenode_perception'


setup(
    name=package_name,
    version='0.2.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],

    install_requires=[
        'setuptools',
    ],

    zip_safe=True,

    maintainer='EdgeNode Team',
    maintainer_email='poj285895@gmail.com',

    description=(
        'Minimal ROS2 camera perception development package for EdgeNode.'
    ),

    license='MIT',

    entry_points={
        'console_scripts': [
            'person_detector_node = edgenode_perception.person_detector_node:main',
            'perception_node = '
            'edgenode_perception.perception_node:main',
            'school_zone_yolo_node = '
            'edgenode_perception.school_zone_yolo_node:main',
            'school_zone_road_node = '
            'edgenode_perception.school_zone_road_node:main',

            'road_transition_detector = '
            'edgenode_perception.road_transition_detector:main',

            'school_zone_manager = '
            'edgenode_perception.school_zone_manager:main',
        ],
    },
)
