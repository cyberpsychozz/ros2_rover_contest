from glob import glob

from setuptools import find_packages, setup

setup(
    name='rover_contest',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rover_contest']),
        ('share/rover_contest', ['package.xml']),
        ('share/rover_contest/launch', glob('launch/*.launch.py')),
        ('share/rover_contest/config', glob('config/*.yaml')),
    ],
    entry_points={
        'console_scripts': [
            'race = rover_contest.race_node:main',
            'mavlink_bridge = rover_contest.mavlink_bridge:main',
            'lane_follower = rover_contest.lane_follower:main',
        ]
    },
)
