import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'arm_project'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'trajectory_publisher = arm_project.trajectory_publisher:main',
            'arduino_bridge = arm_project.arduino_bridge:main',
            'pick_and_place_server = arm_project.pick_and_place_server:main',
        ],
    },
)
