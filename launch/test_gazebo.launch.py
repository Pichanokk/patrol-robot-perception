#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    set_turtlebot_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle')
    
    turtlebot3_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_gazebo'),
                'launch',
                'empty_world.launch.py'
            ])
        ])
    )
    
    person_detector = Node(
        package='perception_pkg',
        executable='person_detector_rgb_only',
        name='person_detector_rgb',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'color_topic': '/camera/image_raw',
            'camera_frame': 'camera_rgb_optical_frame'
        }]
    )
    
    return LaunchDescription([
        set_turtlebot_model,
        turtlebot3_world,
        person_detector,
    ])