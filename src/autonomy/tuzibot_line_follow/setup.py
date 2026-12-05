from setuptools import setup

package = 'tuzibot_line_follow'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'line_follow = tuzibot_line_follow.node:main',
    ]},
)
