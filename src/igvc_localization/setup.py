from setuptools import find_packages, setup

package_name = 'igvc_localization'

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
    description='Pose estimation and localization for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_estimator_node = igvc_localization.pose_estimator_node:main',
            'occupancy_grid_mapping_node = igvc_localization.occupancy_grid_mapping_node:main',
            'checkpoint_correction_node = igvc_localization.checkpoint_correction_node:main',
            'slip_detector_node = igvc_localization.slip_detector_node:main',
            'pose_fix_node = igvc_localization.pose_fix_node:main',
            'bno085_i2c_node = igvc_localization.bno085_i2c_node:main',
        ],
    },
)
