from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'amr_fleet'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/graphs', glob('graphs/*.json')),
        ('share/' + package_name + '/web', glob('amr_fleet/web/*')),
        ('share/' + package_name + '/deploy', glob('deploy/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ADAM Robotics',
    maintainer_email='chidanand@adam-robotics.local',
    description='VDA5050 fleet bridge, hybrid room-graph router, safety mux, and web dashboard.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vda5050_bridge = amr_fleet.vda5050_bridge_node:main',
            'cmd_vel_mux = amr_fleet.cmd_vel_mux_node:main',
            'dashboard_server = amr_fleet.dashboard_server:main',
            'map_raycast_sim = amr_fleet.map_raycast_sim_node:main',
        ],
    },
)
