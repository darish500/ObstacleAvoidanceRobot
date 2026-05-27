import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def spawn_robot(context, *args, **kwargs):
    pkg = get_package_share_directory('obstacle_avoider')
    urdf_file = os.path.join(pkg, 'urdf', 'avoider_bot.urdf.xacro')

    # Process xacro into URDF string right now (not lazily)
    robot_description = xacro.process_file(urdf_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }]
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_avoider_bot',
        arguments=[
            '-name',  'avoider_bot',
            '-topic', 'robot_description',
            '-x', '-8.0',
            '-y',  '0.0',
            '-z',  '0.15',
            '-Y',  '0.0',
        ],
        output='screen'
    )

    return [robot_state_publisher, spawn]


def generate_launch_description():

    pkg = get_package_share_directory('obstacle_avoider')
    world_file = os.path.join(pkg, 'worlds', 'obstacle_world.sdf')
    bridge_cfg = os.path.join(pkg, 'config', 'ros_gz_bridge.yaml')

    # 1. Gazebo — runs immediately
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    # 2. RSP + Spawn — wait 5s for Gazebo to be fully ready
    rsp_and_spawn = TimerAction(
        period=5.0,
        actions=[OpaqueFunction(function=spawn_robot)]
    )

    # 3. Bridge — wait 8s so robot is spawned and sensors are live
    bridge = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='ros_gz_bridge',
                output='screen',
                parameters=[{
                    'config_file': bridge_cfg,
                    'use_sim_time': True,
                }]
            )
        ]
    )

    # 4. Avoider node — wait 11s for bridge + first scan messages
    avoider = TimerAction(
        period=11.0,
        actions=[
            Node(
                package='obstacle_avoider',
                executable='avoider_node.py',
                name='obstacle_avoider',
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gz_sim,
        rsp_and_spawn,
        bridge,
        avoider,
    ])
