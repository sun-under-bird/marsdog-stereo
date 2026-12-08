# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Resolve launch defaults and include overrides without launching any node."""

import importlib.util
from pathlib import Path
import unittest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration


LAUNCH = Path(__file__).resolve().parents[1] / 'launch'


def description(filename):
    """Import a launch description; no execute action or camera is started."""
    spec = importlib.util.spec_from_file_location('usb_launch', LAUNCH / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


class UsbLaunchTests(unittest.TestCase):
    """Keep legacy defaults separate from the explicit USB3 safe entry."""

    def test_legacy_defaults_are_preserved(self):
        """Existing USB2 callers still have their original entry and defaults."""
        context = LaunchContext()
        for action in description('usb.launch.py').entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        self.assertEqual(context.launch_configurations['usb_stop_on_error'], 'false')
        self.assertEqual(context.launch_configurations['usb_require_usb3'], 'false')
        self.assertEqual(context.launch_configurations['usb_startup_timeout_ms'], '3000')
        self.assertEqual(context.launch_configurations['pixel_format'], 'MJPEG')
        self.assertEqual(context.launch_configurations['image_width'], '2560')
        self.assertEqual(context.launch_configurations['enable_imu'], 'false')

    def test_safe_entry_includes_original_with_explicit_guards(self):
        """The user entry keeps fusion protections and fixes USB guard choices."""
        actions = description('usb_vmware.launch.py').entities
        self.assertEqual(len(actions), 1)
        self.assertIsInstance(actions[0], IncludeLaunchDescription)
        arguments = dict(actions[0].launch_arguments)
        self.assertEqual(arguments['usb_stop_on_error'], 'true')
        self.assertEqual(arguments['usb_require_usb3'], 'true')
        self.assertEqual(arguments['usb_startup_timeout_ms'], '15000')
        self.assertEqual(arguments['usb_idle_timeout_ms'], '3000')
        self.assertEqual(arguments['usb_shutdown_timeout_ms'], '3000')
        self.assertEqual(arguments['usb_transfer_count'], '16')
        self.assertEqual(arguments['use_composition'], 'false')
        self.assertNotIn('stop_on_imu_gap', arguments)
        self.assertNotIn('apply_camera_controls', arguments)

    def test_included_guards_override_unsafe_cli_values_without_starting_nodes(self):
        """Exercise actual include configuration actions, leaving process actions idle."""
        context = LaunchContext()
        context.launch_configurations.update(
            usb_stop_on_error='false', usb_require_usb3='false', usb_transfer_count='0',
            use_composition='true', image_width='1280', stop_on_imu_gap='false')
        include = description('usb_vmware.launch.py').entities[0]
        actions = include.execute(context)
        for action in actions:
            if isinstance(action, SetLaunchConfiguration):
                action.execute(context)
        for action in actions[-1].entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        values = context.launch_configurations
        self.assertEqual(values['usb_stop_on_error'], 'true')
        self.assertEqual(values['usb_require_usb3'], 'true')
        self.assertEqual(values['usb_transfer_count'], '16')
        self.assertEqual(values['use_composition'], 'false')
        self.assertEqual(values['image_width'], '1280')
        self.assertEqual(values['stop_on_imu_gap'], 'false')


if __name__ == '__main__':
    unittest.main()
