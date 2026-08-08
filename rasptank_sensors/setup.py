import os
from glob import glob

from setuptools import setup

package_name = 'rasptank_sensors'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.py')),
        (os.path.join('share', package_name, 'param'), glob('param/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alexander Gomez',
    maintainer_email='alexander.gomez.contact@gmail.com',
    description='RaspTank sensors: MPU6050 node on the I2C seam, occlusion '
                'filter chain, lidar launch [implemented, UNVERIFIED on hw].',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mpu6050_node = rasptank_sensors.mpu6050_node:main',
        ],
    },
)
