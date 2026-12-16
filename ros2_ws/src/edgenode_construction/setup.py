from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'edgenode_construction'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='EdgeNode Team',
    maintainer_email='poj285895@gmail.com',
    description='Independent camera-confirmed construction speed-cap provider.',
    license='MIT',
    entry_points={'console_scripts': [
        'construction_node = edgenode_construction.construction_node:main',
    ]},
)
