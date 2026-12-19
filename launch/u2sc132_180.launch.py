# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Capture a synchronized rotated U2SC132 stereo pair and left color image."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Use UVC without writing exposure, white balance or other camera controls."""
    defaults = {
        'video_device': '/dev/v4l/by-id/usb-Camera_Vendor_U2SC132_00.00.01-video-index0',
        'image_width': '1280',
        'image_height': '480',
        'pixel_format': 'YUYV',
        'framerate': '15',
        'publish_framerate': '0',
        'swap_left_right': 'true',
        'rotate_180': 'true',
        'publish_left_color': 'true',
        'skip_unsubscribed_images': 'true',
        'apply_camera_controls': 'false',
        'usb_stop_on_error': 'true',
        'reliable_qos': 'true',
        'qos_depth': '6',
    }
    arguments = [DeclareLaunchArgument(key, default_value=value)
                 for key, value in defaults.items()]
    driver = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('stereo_v4l2_camera'), 'launch', 'v4l2.launch.py',
    ])))
    return LaunchDescription(arguments + [driver])
