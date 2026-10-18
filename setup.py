from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'power_logger'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kariko',
    maintainer_email='igarashi.jetson@gmail.com',
    description='ESP32 current/voltage/power logger publishing bme_common_msgs/Ina228Measurement',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'power_logger_node = power_logger.power_logger_node:main',
        ],
    },
)
