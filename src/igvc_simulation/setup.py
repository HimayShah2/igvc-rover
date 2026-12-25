import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'igvc_simulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'textures'), glob('textures/*.png')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Gazebo Harmonic simulation package for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'simulated_mega_bridge = igvc_simulation.simulated_mega_bridge:main',
            'visual_telemetry_node = igvc_simulation.visual_telemetry_node:main',
            'live_vision_dashboard = igvc_simulation.live_vision_dashboard:main',
            'sim_flow_sensor_node = igvc_simulation.sim_flow_sensor_node:main',
            'mover_driver = igvc_simulation.mover_driver:main',
            'sim_sensor_noise = igvc_simulation.sim_noise:main',
        ],
    },
)
