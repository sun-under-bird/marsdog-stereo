# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Resolve launch defaults and include overrides without launching any node."""

import importlib.util
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument


LAUNCH = Path(__file__).resolve().parents[1] / 'launch'


def description(filename):
    """Import a launch description; no execute action or camera is started."""
    spec = importlib.util.spec_from_file_location('usb', LAUNCH.parent / 'config' / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


class UsbLaunchTests(unittest.TestCase):
    """Keep legacy defaults separate from the explicit USB3 safe entry."""

    def test_legacy_defaults_are_preserved(self):
        """Existing USB2 callers still have their original entry and defaults."""
        context = LaunchContext()
        for action in description('usb_driver.py').entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        self.assertEqual(context.launch_configurations['usb_stop_on_error'], 'false')
        self.assertEqual(context.launch_configurations['usb_require_usb3'], 'false')
        self.assertEqual(context.launch_configurations['usb_startup_timeout_ms'], '3000')
        self.assertEqual(context.launch_configurations['pixel_format'], 'MJPEG')
        self.assertEqual(context.launch_configurations['image_width'], '2560')
        self.assertEqual(context.launch_configurations['enable_imu'], 'false')

    def test_usb333_entries(self):
        names = {p.name for p in LAUNCH.glob('*.launch.*')}
        self.assertEqual(names, {'usb333_image.launch.xml', 'usb333_imu.launch.xml'})
        root = ET.parse(LAUNCH / 'usb333_imu.launch.xml').getroot()
        include = root.find('include')
        self.assertTrue(include.get('file').endswith('/config/usb_driver.py'))
        args = {a.get('name'): a.get('value') for a in include.findall('arg')}
        for name in ('enable_imu', 'independent_images', 'usb_stop_on_error',
                     'usb_require_usb3', 'require_camera_calibration', 'rotate_180'):
            self.assertEqual(args[name], 'true')
        self.assertEqual(args['stop_on_imu_gap'], 'false')
        self.assertEqual(args['usb_transfer_count'], '4')
        self.assertEqual(args['pixel_format'], 'YUYV')
        self.assertEqual(args['framerate'], '15')
        for eye in ('left', 'right'):
            name = eye + '_camera_info_file'
            self.assertEqual(args[name], '$(var ' + name + ')')
            self.assertIsNotNone(root.find("arg[@name='" + name + "']"))


if __name__ == '__main__':
    unittest.main()
