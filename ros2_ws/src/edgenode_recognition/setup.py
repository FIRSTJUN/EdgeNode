from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'edgenode_recognition'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='EdgeNode Team',
    maintainer_email='poj285895@gmail.com',
    description='Independent latest-frame MORAI camera recognition.',
    license='MIT',
    entry_points={'console_scripts': [
        'sign_cone_yolo_live = edgenode_recognition.sign_cone_yolo_live:main',
        'shared_camera_perception = edgenode_recognition.shared_camera_perception:main',
        'school_zone_manager = edgenode_recognition.school_zone_manager:main',
        'person_safety_node = edgenode_recognition.person_safety_node:main',
        'traffic_light_detector = edgenode_recognition.traffic_light_detector:main',
    ]},
)
