# ----- [Step 8] setup.py: the ROS 2 package, so that "ros2 run m3d mission" works on the laptop -----
# Build from the workspace root:  colcon build --packages-select m3d && source install/setup.bash
# The mission finds provided/ and worlds/ next to its source file when run as python3 m3d/mission.py, and in
# share/m3d (installed below) when run as ros2 run m3d mission.
import glob

from setuptools import setup

setup(
    name='m3d',
    version='1.0.0',
    packages=['m3d'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/m3d']),
        ('share/m3d', ['package.xml']),
        ('share/m3d/provided', glob.glob('provided/*.py')),
        ('share/m3d/worlds', glob.glob('worlds/*.csv') + glob.glob('worlds/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Milestone 3D: reach the door of room 206 on the known map with a particle filter and POMCP',
    license='MIT',
    entry_points={'console_scripts': ['mission = m3d.mission:main']},
)
