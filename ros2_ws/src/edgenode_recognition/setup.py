from setuptools import setup

package_name = 'edgenode_recognition'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/traffic_light_recognition_only.yaml',
                                                       'config/obstacle_fusion.kcity.yaml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'obstacle_fusion = edgenode_recognition.obstacle_fusion_node:main',
        'obstacle_live_viewer = edgenode_recognition.obstacle_live_viewer:main',
        'school_zone_yolo_node = edgenode_recognition.school_zone_yolo_node:main',
        'school_zone_road_node = edgenode_recognition.school_zone_road_node:main',
        'school_zone_manager = edgenode_recognition.school_zone_manager:main',
        'sign_cone_yolo_live = edgenode_recognition.sign_cone_yolo_live:main',
        'traffic_light_detector = edgenode_recognition.traffic_light_detector:main',
    ]},
)
