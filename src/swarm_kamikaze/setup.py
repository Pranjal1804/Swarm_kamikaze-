import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'swarm_kamikaze'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('swarm_kamikaze/launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pranjal',
    maintainer_email='mitrapranjal2004@gmail.com',
    description='Kamikaze Drone Swarm — ROS 2 / Gazebo Harmonic simulation '
                'with FSM, Boids, aerodynamics, and telemetry logging.',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            # Main swarm controller (FSM + Boids + Physics)
            'swarm_node = swarm_kamikaze.swarm_node:main',
            # Telemetry CSV logger + live status
            'telemetry_node = swarm_kamikaze.telemetry_node:main',
            # Post-mission trajectory/speed plotter
            'plot_mission = swarm_kamikaze.plot_mission:main',
            # Dynamic Target Assignment CLI
            'target_commander = swarm_kamikaze.target_commander:main',
            # Real-time console UI
            'console_ui = swarm_kamikaze.console_ui:main',
        ],
    },
)
