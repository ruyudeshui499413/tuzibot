from glob import glob

from setuptools import setup

package = 'tuzibot_simulation'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/' + package + '/launch', glob('launch/*.launch.py')),
        ('share/' + package + '/worlds', ['worlds/rabbit_barn.sdf.xacro']),
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'barn_mission = tuzibot_simulation.mission_node:main',
    ]},
)
