import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yash',
    maintainer_email='Yash-05082006@users.noreply.github.com',
    description='Finite state machine mission coordinator for autonomous mobile manipulation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_node = robot_mission.mission_node:main',
        ],
    },
)

