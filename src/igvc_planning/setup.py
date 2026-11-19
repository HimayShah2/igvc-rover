from setuptools import find_packages, setup

package_name = 'igvc_planning'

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
    description='Planning algorithms and state machines for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'local_planner_node = igvc_planning.local_planner_node:main',
            'task_state_machine_node = igvc_planning.task_state_machine_node:main',
        ],
    },
)
