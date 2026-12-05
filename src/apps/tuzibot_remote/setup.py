from setuptools import setup

package = 'tuzibot_remote'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'gateway = tuzibot_remote.gateway:main',
        'relay = tuzibot_remote.relay:main',
        'pair = tuzibot_remote.pair:main',
    ]},
)
