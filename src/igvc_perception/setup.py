from setuptools import find_packages, setup

package_name = 'igvc_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Perception nodes for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'visual_odometry_node = igvc_perception.visual_odometry_node:main',
            'lidar_obstacle_node = igvc_perception.lidar_obstacle_node:main',
            'camera_node = igvc_perception.camera_node:main',
            'dynamic_obstacle_node = igvc_perception.dynamic_obstacle_node:main',
            'lane_estimator_node = igvc_perception.lane_estimator_node:main',
            'zone_edge_node = igvc_perception.zone_edge_node:main',
        ],
    },
)
