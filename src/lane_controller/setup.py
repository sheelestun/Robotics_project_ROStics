from glob import glob

from setuptools import setup


package_name = 'lane_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    description='AutoRace lane detection and diagnostics',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lane_controller = lane_controller.node:main',
            'race = lane_controller.race_node:main',
            'inspect_frame = lane_controller.inspect_frame:main',
        ],
    },
)
