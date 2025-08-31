#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command

def generate_launch_description():
    pkg_line_follower_robot = FindPackageShare('line_follower_robot')
    package_name = 'line_follower_robot'
    
    urdf_file = PathJoinSubstitution([pkg_line_follower_robot, 'urdf', 'robot.urdf'])
    world_file = PathJoinSubstitution([pkg_line_follower_robot, 'worlds', 'world.sdf'])

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')
    
    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to start RVIZ')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': Command(['xacro ', urdf_file])
        }]
    )

    gazebo_harmonic = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ]),
        launch_arguments={'gz_args': ['-r ', world_file]}.items()
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'mobile_robot',
            '-x', '0.0',
            '-y', '2.6',
            '-z', '0.0'
        ],
        output='screen'
    )
    
    bridge_params = os.path.join(get_package_share_directory(package_name), 'config', 'gz_bridge.yaml')
    
    gz_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen'
    )

    image_compress_node = Node(
        package='image_transport',
        executable='republish',
        name='camera_image_compressor',
        arguments=['raw', 'compressed'],
        remappings=[
            ('in', 'camera/image_raw'),
            ('out/compressed', 'camera/image_raw/compressed')
        ],
        parameters=[{'use_sim_time': use_sim_time}]
    )



    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_use_sim_time_cmd,
        declare_use_rviz_cmd,
        robot_state_publisher_node,
        gazebo_harmonic,
        spawn_robot,
        gz_bridge_node,
        image_compress_node,  
        joint_state_publisher_node,
        
    ])