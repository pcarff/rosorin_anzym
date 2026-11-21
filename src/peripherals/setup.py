import os
from glob import glob
from setuptools import setup

package_name = 'peripherals'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'launch/include'), glob(os.path.join('launch/include', '*.*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.*'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joystick_control = peripherals.joystick_control:main',
            'tf_broadcaster_imu = peripherals.tf_broadcaster_imu:main',
            'teleop_key_control = peripherals.teleop_key_control:main',
            'teleop_mode_switcher = peripherals.teleop_mode_switcher:main',
            'scan_normalizer = peripherals.scan_normalizer:main',
            'imu_bias_relay = peripherals.imu_bias_relay:main',
            'depth_obstacle_filter = peripherals.depth_obstacle_filter:main',
        ],
    },
)
