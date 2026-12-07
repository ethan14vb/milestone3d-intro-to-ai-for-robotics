"""Milestone 3D: the official iRobot Create 3 simulator (irobot_create_gz) in one of the provided worlds.

    ros2 launch sim_c3.launch.py world:=room206_v0 x:=7.9 y:=8.9 yaw:=3.1416 [gui:=false] [gui_config:=file.config] [worlds:=/ws/src/m3d/worlds]

The Create 3 nodes publish the same topics as the real robot (/odom, /imu, /mouse, /ir_intensity,
/hazard_detection, /wheel_ticks, /wheel_vels, /wheel_status, ...) and take /cmd_vel as TwistStamped.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def setup(context):
    world = LaunchConfiguration('world').perform(context)
    worlds = LaunchConfiguration('worlds').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    gui_config = LaunchConfiguration('gui_config').perform(context)
    bringup = get_package_share_directory('irobot_create_gz_bringup')
    desc = get_package_share_directory('irobot_create_description')
    sdf = os.path.join(worlds, world + '.sdf')
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ':'.join(
            [worlds, os.path.join(bringup, 'worlds'), str(Path(desc).parent.resolve())])),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-v', '1'] + ([] if gui else ['-s'])
                       + (['--gui-config', gui_config] if gui and gui_config else []) + [sdf], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        # the packaged simulator does not bridge the IMU; the real robot publishes it on /imu
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='imu_bridge', output='screen',
             arguments=[f'/world/{world}/model/create3/link/imu_link/sensor/imu/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'],
             remappings=[(f'/world/{world}/model/create3/link/imu_link/sensor/imu/imu', '/imu')]),
        ExecuteProcess(cmd=['python3', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ir_vector_sim.py'),
                            '--ros-args', '-p', 'use_sim_time:=true'], output='screen'),
        # the packaged /ir_intensity is broken in Jazzy (one unnamed reading per message): move it aside and
        # publish the real robot's message from the ray scans with ir_vector_sim.py
        GroupAction([
            SetRemap(src='/ir_intensity', dst='/_internal/ir_intensity_packaged'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'create3_spawn.launch.py')),
                launch_arguments={'world': world, 'use_rviz': 'false', 'spawn_dock': 'false',
                                  'x': LaunchConfiguration('x').perform(context),
                                  'y': LaunchConfiguration('y').perform(context),
                                  'yaw': LaunchConfiguration('yaw').perform(context), 'z': '0.0'}.items()),
        ], scoped=False),    # scoped=True loses the include's 'namespace' configuration; this group is last
    ]


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='room206_v0'),
        DeclareLaunchArgument('worlds', default_value=os.path.join(here, '..', 'worlds')),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('gui_config', default_value=''),    # a Gazebo GUI .config (camera pose, panels)
        DeclareLaunchArgument('x', default_value='7.9'),
        DeclareLaunchArgument('y', default_value='8.9'),
        DeclareLaunchArgument('yaw', default_value='3.1416'),
        OpaqueFunction(function=setup),
    ])
