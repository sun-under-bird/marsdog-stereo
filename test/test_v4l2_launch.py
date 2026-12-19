# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Verify V4L2 launch forwarding without opening a device or creating ROS nodes."""

import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument


FILENAME = Path(__file__).resolve().parents[1] / 'launch' / 'v4l2.launch.py'
SPEC = importlib.util.spec_from_file_location('v4l2_launch', FILENAME)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class V4l2LaunchTests(unittest.TestCase):
    """Preserve old defaults and explicitly forward the opt-in error stop flag."""

    def node(self, **overrides):
        context = LaunchContext()
        for action in MODULE.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        context.launch_configurations.update(overrides)
        with patch.object(MODULE, 'Node', side_effect=lambda **values: values):
            return MODULE._launch_setup(context)[0]

    def test_original_camera_defaults_are_unchanged(self):
        parameters = self.node()['parameters'][0]
        self.assertEqual(parameters['image_width'], 1280)
        self.assertEqual(parameters['image_height'], 480)
        self.assertEqual(parameters['pixel_format'], 'YUYV')
        self.assertEqual(parameters['framerate'], 15)
        self.assertEqual(parameters['reconnect_delay_ms'], 1000)
        self.assertTrue(parameters['swap_left_right'])
        self.assertTrue(parameters['apply_camera_controls'])
        self.assertFalse(parameters['usb_stop_on_error'])
        self.assertFalse(parameters['rotate_180'])
        self.assertFalse(parameters['publish_left_color'])

    def test_rotated_color_is_opt_in_and_remappable(self):
        node = self.node(rotate_180='true', publish_left_color='true',
                         left_color_image_topic='/left/bgr')
        self.assertTrue(node['parameters'][0]['rotate_180'])
        self.assertTrue(node['parameters'][0]['publish_left_color'])
        self.assertIn(('/cam0/image_color', '/left/bgr'), node['remappings'])

    def test_u2sc132_profile_defaults_and_manual_eye_order(self):
        path = FILENAME.with_name('u2sc132_180.launch.py')
        spec = importlib.util.spec_from_file_location('u2sc132_launch', path)
        profile = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(profile)
        for swap in ('true', 'false'):
            context = LaunchContext()
            context.launch_configurations['swap_left_right'] = swap
            for action in profile.generate_launch_description().entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            params = self.node(**context.launch_configurations)['parameters'][0]
            self.assertEqual((params['image_width'], params['image_height']), (1280, 480))
            self.assertEqual((params['pixel_format'], params['framerate']), ('YUYV', 15))
            self.assertEqual(params['swap_left_right'], swap == 'true')
            self.assertTrue(params['rotate_180'] and params['publish_left_color'])
            self.assertTrue(params['reliable_qos'])
            self.assertFalse(params['apply_camera_controls'])
            self.assertEqual(params['left_camera_info_file'], '')
            self.assertEqual(params['right_camera_info_file'], '')

    def test_error_stop_is_forwarded_as_a_boolean(self):
        self.assertIs(self.node(usb_stop_on_error='true')['parameters'][0]['usb_stop_on_error'],
                      True)
        self.assertIs(self.node(usb_stop_on_error='false')['parameters'][0]['usb_stop_on_error'],
                      False)

    def test_new_camera_overrides_do_not_enable_native_usb_or_imu(self):
        node = self.node(video_device='/synthetic/missing-camera', framerate='10',
                         apply_camera_controls='false', swap_left_right='false',
                         usb_stop_on_error='true')
        parameters = node['parameters'][0]
        self.assertEqual(parameters['video_device'], '/synthetic/missing-camera')
        self.assertEqual(parameters['framerate'], 10)
        self.assertFalse(parameters['apply_camera_controls'])
        self.assertFalse(parameters['swap_left_right'])
        self.assertNotIn('capture_backend', parameters)
        self.assertNotIn('enable_imu', parameters)
        self.assertEqual(node['executable'], 'stereo_v4l2_direct_node')

    def test_calibration_frames_and_image_topics_are_preserved(self):
        node = self.node(left_camera_info_file='/synthetic/left.yaml',
                         right_camera_info_file='/synthetic/right.yaml')
        parameters = node['parameters'][0]
        self.assertEqual(parameters['left_frame_id'], 'cam0')
        self.assertEqual(parameters['right_frame_id'], 'cam1')
        self.assertEqual(parameters['left_camera_info_file'], '/synthetic/left.yaml')
        self.assertEqual(parameters['right_camera_info_file'], '/synthetic/right.yaml')
        self.assertEqual(node['remappings'], [
            ('/cam0/image_raw', '/cam0/image_raw'),
            ('/cam1/image_raw', '/cam1/image_raw'),
            ('/cam0/camera_info', '/cam0/camera_info'),
            ('/cam1/camera_info', '/cam1/camera_info'),
        ])


if __name__ == '__main__':
    unittest.main()
