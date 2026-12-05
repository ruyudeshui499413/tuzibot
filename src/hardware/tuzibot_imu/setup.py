from setuptools import setup

package = 'tuzibot_imu'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    entry_points={'console_scripts': ['wit_imu = tuzibot_imu.serial_node:main']},
)
