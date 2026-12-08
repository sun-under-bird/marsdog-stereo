# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Pure local-file tests; never import ROS or access camera hardware."""

import contextlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'camera_calibration_profile.py'
SPEC = importlib.util.spec_from_file_location('camera_calibration_profile', SCRIPT)
profile = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(profile)


class CameraCalibrationProfileTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.manifest = self.root / 'profiles.json'
        self.files = {}
        for size in ('640x480', '1280x960'):
            self.files[size] = []
            for eye in ('left', 'right'):
                path = self.root / f'{size} {eye}.yaml'
                path.write_text('synthetic CameraInfo; matrices validated by the driver\n')
                self.files[size].append(str(path))
        self.config = {'version': 1, 'profiles': {
            size: {'left_camera_info_file': paths[0], 'right_camera_info_file': paths[1],
                   'swap_left_right': True} for size, paths in self.files.items()}}
        self.write_manifest()

    def write_manifest(self):
        self.manifest.write_text(json.dumps(self.config))

    def select(self, arguments=()):
        with contextlib.redirect_stderr(io.StringIO()):
            return profile.select_arguments(arguments, self.manifest)

    def test_current_default_selects_high_resolution_pair(self):
        self.assertEqual(self.select(), [
            'left_camera_info_file:=' + self.files['1280x960'][0],
            'right_camera_info_file:=' + self.files['1280x960'][1],
            'require_camera_calibration:=true'])

    def test_low_resolution_uses_per_eye_half_of_combined_width(self):
        selected = self.select(['image_width:=1280', 'image_height:=480'])
        self.assertEqual(selected[:2], [
            'left_camera_info_file:=' + self.files['640x480'][0],
            'right_camera_info_file:=' + self.files['640x480'][1]])

    def test_last_dimension_and_swap_override_wins(self):
        selected = self.select(['image_width:=1280', 'image_height:=480',
                                'swap_left_right:=false', 'image_width:=2560',
                                'image_height:=960', 'swap_left_right:=true'])
        self.assertIn('left_camera_info_file:=' + self.files['1280x960'][0], selected)

    def test_explicit_pair_preserved_even_without_manifest(self):
        self.manifest.unlink()
        selected = self.select(['left_camera_info_file:=' + self.files['640x480'][0],
                                'right_camera_info_file:=' + self.files['640x480'][1]])
        self.assertEqual(selected, ['require_camera_calibration:=true'])

    def test_explicit_require_false_is_preserved_for_auto_selection(self):
        selected = self.select(['require_camera_calibration:=false'])
        self.assertEqual(len(selected), 2)

    def test_explicit_require_false_is_preserved_for_manual_selection(self):
        self.assertEqual(self.select([
            'left_camera_info_file:=' + self.files['640x480'][0],
            'right_camera_info_file:=' + self.files['640x480'][1],
            'require_camera_calibration:=false']), [])

    def test_manual_uncalibrated_recording_bypasses_profile(self):
        self.config['profiles'] = {}
        self.write_manifest()
        self.assertEqual(self.select(['left_camera_info_file:=',
                                      'right_camera_info_file:=',
                                      'require_camera_calibration:=false']), [])

    def test_manual_file_last_override_wins(self):
        self.assertEqual(self.select([
            'left_camera_info_file:=/missing.yaml',
            'right_camera_info_file:=/missing.yaml',
            'left_camera_info_file:=' + self.files['640x480'][0],
            'right_camera_info_file:=' + self.files['640x480'][1]]),
            ['require_camera_calibration:=true'])

    def test_single_eye_override_is_rejected(self):
        for argument in ('left_camera_info_file:=', 'right_camera_info_file:=' +
                         self.files['640x480'][1]):
            with self.subTest(argument=argument), self.assertRaises(ValueError):
                self.select([argument])

    def test_only_one_nonempty_file_is_rejected(self):
        with self.assertRaises(ValueError):
            self.select(['left_camera_info_file:=' + self.files['640x480'][0],
                         'right_camera_info_file:='])

    def test_missing_manifest_preserves_unconfigured_behavior(self):
        self.manifest.unlink()
        self.assertEqual(self.select(), [])

    def test_unregistered_resolution_is_rejected(self):
        with self.assertRaisesRegex(ValueError, '800x600'):
            self.select(['image_width:=1600', 'image_height:=600'])

    def test_wrong_stereo_order_is_rejected(self):
        with self.assertRaisesRegex(ValueError, '左右顺序'):
            self.select(['swap_left_right:=false'])

    def test_missing_calibration_file_is_rejected(self):
        Path(self.files['1280x960'][1]).unlink()
        with self.assertRaisesRegex(ValueError, 'right_camera_info_file'):
            self.select()

    def test_relative_paths_and_line_separators_are_rejected(self):
        for value in ('relative.yaml', self.files['640x480'][0] + '\nnext',
                      self.files['640x480'][0] + '\rnext'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.select(['left_camera_info_file:=' + value,
                             'right_camera_info_file:=' + self.files['640x480'][1]])

    def test_invalid_dimensions_fail_before_profile_selection(self):
        for argument in ('image_width:=0', 'image_width:=1279', 'image_width:=-2',
                         'image_width:=1_280', 'image_height:=0', 'image_height:=bad'):
            with self.subTest(argument=argument), self.assertRaises(ValueError):
                self.select([argument])

    def test_malformed_manifest_is_rejected(self):
        self.manifest.write_text('{broken')
        with self.assertRaises(ValueError):
            self.select()

    def test_invalid_manifest_schema_is_rejected(self):
        for config in ([], {'version': True, 'profiles': {}}, {'version': 2, 'profiles': {}},
                       {'version': 1, 'profiles': []}):
            self.manifest.write_text(json.dumps(config))
            with self.subTest(config=config), self.assertRaises(ValueError):
                self.select()

    def test_invalid_profile_schema_is_rejected(self):
        for entry in (None, {}, {'swap_left_right': 'true'}, {'swap_left_right': True}):
            self.config['profiles']['1280x960'] = entry
            self.write_manifest()
            with self.subTest(entry=entry), self.assertRaises(ValueError):
                self.select()

    def test_cli_outputs_one_argument_per_line_with_space_paths(self):
        stdout, stderr = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            status = profile.main(['--profiles', str(self.manifest), '--',
                                   'image_width:=1280', 'image_height:=480'])
        self.assertEqual(status, 0)
        self.assertEqual(stdout.getvalue().splitlines(), [
            'left_camera_info_file:=' + self.files['640x480'][0],
            'right_camera_info_file:=' + self.files['640x480'][1],
            'require_camera_calibration:=true'])
        self.assertIn('640x480', stderr.getvalue())

    def test_cli_failure_has_no_partial_stdout(self):
        stdout, stderr = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            status = profile.main(['--profiles', str(self.manifest), '--',
                                   'image_width:=1600', 'image_height:=600'])
        self.assertEqual(status, 1)
        self.assertEqual(stdout.getvalue(), '')
        self.assertIn('[标定失败]', stderr.getvalue())


if __name__ == '__main__':
    unittest.main()
