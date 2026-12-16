from setuptools import find_packages, setup


package_name = 'edgenode_diagnostics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='EdgeNode Team',
    maintainer_email='poj285895@gmail.com',
    description='Opt-in bounded event diagnostics without sensor payload recording.',
    license='MIT',
    entry_points={'console_scripts': [
        'overload_diagnostics_node = edgenode_diagnostics.node:main',
    ]},
)
