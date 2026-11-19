from setuptools import find_packages, setup

package_name = 'igvc_control'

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
    description='Control nodes and serial interfaces for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge_node = igvc_control.serial_bridge_node:main',
            'arm_ik_solver_node = igvc_control.arm_ik_solver_node:main',
            'arm_manipulator_node = igvc_control.arm_manipulator_node:main',
        ],
    },
)
