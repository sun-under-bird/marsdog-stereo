# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Check routing and optional rectification without starting ROS or USB nodes."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.substitutions import TextSubstitution


SHARE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    'rectified_launch', SHARE/'launch/usb_rectified.launch.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class RectifiedLaunchTests(unittest.TestCase):
    def configuration(self, **overrides):
        context = LaunchContext()
        context.launch_configurations.update(overrides)
        with patch.object(
            MODULE, 'FindPackageShare', return_value=TextSubstitution(text=str(SHARE))
        ), patch.object(
            MODULE,
            'Node',
            side_effect=lambda **kw: OpaqueFunction(function=lambda context: []),
        ) as node:
            description = MODULE.generate_launch_description()
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        include = next(a for a in description.entities if isinstance(a, IncludeLaunchDescription))
        # Only declarations from the original driver description are executed.
        for action in include.execute(context)[-1].entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        group = next(a for a in description.entities if isinstance(a, GroupAction))
        return context, group, [call.kwargs for call in node.call_args_list]

    def test_new_entry_requires_calibration_and_preserves_native_capture_defaults(self):
        context, group, nodes = self.configuration()
        values = context.launch_configurations
        self.assertEqual(values['require_camera_calibration'], 'true')
        self.assertEqual(values['pixel_format'], 'MJPEG')
        self.assertEqual(values['image_width'], '2560')
        self.assertEqual(values['enable_imu'], 'false')
        self.assertTrue(group.condition.evaluate(context))
        self.assertEqual(len(nodes), 3)

    def test_custom_raw_info_and_rectified_topics_are_forwarded_without_aliasing(self):
        values = {
            'left_image_topic': '/test/left/raw',
            'right_image_topic': '/test/right/raw',
            'left_color_image_topic': '/test/left/color',
            'left_info_topic': '/test/left/info',
            'right_info_topic': '/test/right/info',
            'left_rect_image_topic': '/test/left/rect',
            'right_rect_image_topic': '/test/right/rect',
            'left_color_rect_image_topic': '/test/left/rect_color',
            'publish_left_color': 'true',
        }
        context, _, nodes = self.configuration(**values)
        expected = [
            ('/test/left/raw', '/test/left/info', '/test/left/rect'),
            ('/test/right/raw', '/test/right/info', '/test/right/rect'),
            ('/test/left/color', '/test/left/info', '/test/left/rect_color'),
        ]
        for node, topics in zip(nodes, expected):
            actual = tuple(target.perform(context) for _, target in node['remappings'])
            self.assertEqual(actual, topics)
            self.assertNotEqual(actual[0], actual[2])
        self.assertTrue(nodes[-1]['condition'].evaluate(context))

    def test_disabling_color_does_not_disable_mono_rectification(self):
        context, group, nodes = self.configuration(publish_left_color='false')
        self.assertTrue(group.condition.evaluate(context))
        self.assertFalse(nodes[-1]['condition'].evaluate(context))
        self.assertTrue(all('condition' not in node for node in nodes[:2]))

    def test_disabling_rectification_keeps_native_driver_arguments(self):
        context, group, _ = self.configuration(
            publish_rectified_images='false', image_width='1280', image_height='480',
            framerate='15', left_camera_info_file='/fixture/left.yaml',
            right_camera_info_file='/fixture/right.yaml', swap_left_right='true')
        self.assertFalse(group.condition.evaluate(context))
        for key, expected in [('image_width', '1280'), ('image_height', '480'),
                              ('left_camera_info_file', '/fixture/left.yaml'),
                              ('right_camera_info_file', '/fixture/right.yaml'),
                              ('swap_left_right', 'true')]:
            self.assertEqual(context.launch_configurations[key], expected)


if __name__ == '__main__':
    unittest.main()
