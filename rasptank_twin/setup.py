import os
from glob import glob

from setuptools import setup

package_name = 'rasptank_twin'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alexander Gomez',
    maintainer_email='alexander.gomez.contact@gmail.com',
    description='RaspTank Isaac twin: URDF variant + scan conditioner.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'twin_scan_conditioner = rasptank_twin.twin_scan_conditioner:main',
            'twin_arm_agent = rasptank_twin.twin_arm_agent:main',
        ],
    },
)
