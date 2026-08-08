import os
from glob import glob

from setuptools import setup

package_name = 'rasptank_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alexander Gomez',
    maintainer_email='alexander.gomez.contact@gmail.com',
    description='RaspTank motor bridge on the motor_hw seam '
                '[implemented, UNVERIFIED on hardware]; arm bridge stub.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_bridge = rasptank_base.motor_bridge_node:main',
            'arm_bridge = rasptank_base.arm_bridge_node:main',
        ],
    },
)
