#!/usr/bin/env python3
"""
Launch File: Perception Module
1. RealSense Camera Driver
2. Person Detector
3. Obstacle Detector
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Launch Arguments
    enable_depth_arg = DeclareLaunchArgument(
        'enable_depth',
        default_value='true',
        description='Enable depth stream'
    )
    
    align_depth_arg = DeclareLaunchArgument(
        'align_depth',
        default_value='true',
        description='Align depth to color'
    )
    
    # Node 1: RealSense Camera
    realsense_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera',
        parameters=[{
            'enable_color': True,
            'enable_depth': LaunchConfiguration('enable_depth'),
            'align_depth.enable': LaunchConfiguration('align_depth'),
            'depth_module.profile': '640x480x30',   # depth resolution
            'rgb_camera.profile': '640x480x30',     # RGB resolution
            'clip_distance': 5.0,                   # Cutoff far objects beyond 5 meters
        }],
        output='screen',
        emulate_tty=True
    )
    
    # Node 2: Person Detector
    person_detector_node = Node(
        package='perception_pkg', 
        executable='person_detector',
        name='person_detector',
        output='screen',
        emulate_tty=True
    )
    
    # Node 3: Obstacle Detector
    obstacle_detector_node = Node(
        package='perception_pkg', 
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        emulate_tty=True
    )
    
    return LaunchDescription([
        enable_depth_arg,
        align_depth_arg,
        realsense_node,
        person_detector_node,
        obstacle_detector_node
    ])