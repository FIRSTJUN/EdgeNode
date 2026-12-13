from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'edgenode_dynamic_behavior'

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
    zip_safe=False,
    maintainer='EdgeNode Team',
    maintainer_email='poj285895@gmail.com',
    description='Independent live-state dynamic overtaking behavior.',
    license='MIT',
    entry_points={'console_scripts': [
        'dynamic_behavior_node = edgenode_dynamic_behavior.node:main',
        'abcd_behavior_manager_node = edgenode_dynamic_behavior.manager:main',
    ]},
)
