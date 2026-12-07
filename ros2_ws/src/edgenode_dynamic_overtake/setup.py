from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'edgenode_dynamic_overtake'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='EdgeNode Team',
    maintainer_email='poj285895@gmail.com',
    description='Independent Phase D dynamic following and overtaking.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'dynamic_overtake_node = edgenode_dynamic_overtake.node:main',
        ],
    },
)
