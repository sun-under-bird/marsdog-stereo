"""USB3 VMware entry: stop on the first error, preserve UVC and fusion guards."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from pathlib import Path


def generate_launch_description():
    """Reuse the original launch with explicit conservative USB settings."""
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(__file__).with_name('usb.launch.py'))),
        launch_arguments={
            'usb_stop_on_error': 'true',
            'usb_require_usb3': 'true',
            'usb_trace_lifecycle': 'true',
            'usb_startup_timeout_ms': '15000',
            'usb_idle_timeout_ms': '3000',
            'usb_shutdown_timeout_ms': '3000',
            'usb_transfer_count': '16',
            'use_composition': 'false',
        }.items(),
    )])
