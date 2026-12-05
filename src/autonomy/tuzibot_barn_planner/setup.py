from setuptools import setup

package = 'tuzibot_barn_planner'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/launch', ['launch/barn_planner.launch.py']),
    ],
    entry_points={'console_scripts': [
        'barn_planner = tuzibot_barn_planner.ros_node:main',
        'barn_planner_gui = tuzibot_barn_planner.gui:main',
    ]},
)
