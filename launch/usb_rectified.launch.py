# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Keep native raw streams and add calibration-based image_proc rectification."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('require_camera_calibration', default_value='true'),
        DeclareLaunchArgument('publish_rectified_images', default_value='true'),
        DeclareLaunchArgument('left_rect_image_topic', default_value='/cam0/image_rect'),
        DeclareLaunchArgument('right_rect_image_topic', default_value='/cam1/image_rect'),
        DeclareLaunchArgument(
            'left_color_rect_image_topic', default_value='/cam0/image_rect_color'
        ),
    ]
    driver = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('stereo_v4l2_camera'), 'launch', 'usb.launch.py',
    ])))
    rectifiers = []
    for eye in ('left', 'right'):
        rectifiers.append(Node(
            package='image_proc', executable='rectify_node',
            name=f'camera_{eye}_rectify', output='screen',
            parameters=[{'queue_size': 10, 'image_transport': 'raw'}],
            remappings=[
                ('image', LaunchConfiguration(f'{eye}_image_topic')),
                ('camera_info', LaunchConfiguration(f'{eye}_info_topic')),
                ('image_rect', LaunchConfiguration(f'{eye}_rect_image_topic')),
            ],
        ))
    rectifiers.append(Node(
        package='image_proc', executable='rectify_node',
        name='camera_left_color_rectify', output='screen',
        condition=IfCondition(LaunchConfiguration('publish_left_color')),
        parameters=[{'queue_size': 10, 'image_transport': 'raw'}],
        remappings=[
            ('image', LaunchConfiguration('left_color_image_topic')),
            ('camera_info', LaunchConfiguration('left_info_topic')),
            ('image_rect', LaunchConfiguration('left_color_rect_image_topic')),
        ],
    ))
    return LaunchDescription(arguments + [driver, GroupAction(
        actions=rectifiers, condition=IfCondition(LaunchConfiguration('publish_rectified_images')),
    )])
