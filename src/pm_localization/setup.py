from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'pm_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'README_vio_adapter_audit.md', 'README_vio_adapter_runtime.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mujin',
    maintainer_email='kazuho.kobayashi.ynu@gmail.com',
    description='localization for patasmonkey UGV',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wheel_odometry_node = pm_localization.wheel_odometry_node:main',
            'odom_to_path_node = pm_localization.odom_to_path_node:main',
            'planar_twist_covariance_node = pm_localization.planar_twist_covariance_node:main',
            'vio_odom_adapter_node = pm_localization.vio_odom_adapter_node:main',
            'vio_odom_adapter_legacy_node = pm_localization.vio_legacy_transform:main',
            'vio_vertical_gate_node = pm_localization.vio_vertical_gate_node:main',
            'vio_twist_gate_node = pm_localization.vio_twist_gate_node:main',
            'horizontal_velocity_projection_node = pm_localization.horizontal_velocity_projection_node:main',
            'local_odometry_composer_node = pm_localization.local_odometry_composer_node:main',
            'global_odometry_composer_node = pm_localization.global_odometry_composer_node:main',
            'local_odometry_pair = pm_localization.local_odometry_pair:main',
            'attitude_height_observer_node = pm_localization.attitude_height_observer_node:main',
            'heading_initializer_node = pm_localization.heading_initializer_node:main',
            'gnss_fix_gate_node = pm_localization.gnss_fix_gate_node:main',
        ],
    },
)
