import os
from glob import glob

from setuptools import setup

package_name = 'rasptank_safety'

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
    description='RaspTank governor + deadman — FUNCTIONAL, 54 tests '
                '[measured, sim]; failsafe verdict parity with the '
                'Yahboom suite.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cmd_vel_governor = rasptank_safety.cmd_vel_governor:main',
            'cmd_vel_deadman = rasptank_safety.cmd_vel_deadman:main',
        ],
    },
)
