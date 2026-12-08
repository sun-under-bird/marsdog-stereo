# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Pure fault cases for sensor timing analysis; no ROS discovery or hardware."""

import importlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
stability = importlib.import_module('u2sc132_data_stability')


def image(side, stamp, digest='a', width=2):
    return dict(side=side, stamp_ns=stamp, received_ns=stamp + 1000000,
                frame_id='cam0' if side in ('left', 'color') else 'cam1',
                width=width, height=1, step=width, encoding='mono8',
                data_size=width, blake2b=digest)


def info(side, stamp, width=2):
    return dict(side=side, stamp_ns=stamp, received_ns=stamp + 1000000,
                frame_id='cam0' if side == 'left' else 'cam1', width=width, height=1,
                distortion_model='plumb_bob', k=[1.] * 9, d=[], r=[1.] * 9, p=[1.] * 12)


class StabilityTests(unittest.TestCase):
    def test_regression_and_nonadjacent_repeated_record_are_both_visible(self):
        stream = stability.Stream(5)
        for stamp, value in [(1000000, 'a'), (2000000, 'b'), (1000000, 'a')]:
            stream.observe(stamp, value)
        self.assertEqual(stream.counts['timestamp_regressions'], 1)
        self.assertEqual(stream.counts['repeated_record'], 1)
        self.assertEqual(stream.counts['adjacent_equal_timestamp'], 0)

    def test_same_timestamp_different_measurements_is_a_conflict(self):
        stream = stability.Stream(5)
        stream.observe(1000000, 'a')
        stream.observe(1000000, 'b')
        self.assertEqual(stream.counts['same_time_conflict'], 1)
        self.assertEqual(stream.counts['repeated_record'], 0)

    def test_static_payload_with_new_timestamp_is_not_a_repeated_record(self):
        stream = stability.Stream(5)
        stream.observe(1000000, 'a')
        stream.observe(2000000, 'a')
        self.assertEqual(stream.counts['same_adjacent_payload'], 1)
        self.assertEqual(stream.counts['repeated_record'], 0)

    def test_six_point_six_ms_gap_is_detected_below_driver_twenty_ms_threshold(self):
        stream = stability.Stream(5)
        for stamp in (1000000, 4300000, 10900000):
            stream.observe(stamp, 'a')
        self.assertEqual(stream.counts['gap_over_threshold'], 1)
        self.assertEqual(stream.counts['gap_over_20ms'], 0)
        self.assertAlmostEqual(stream.interval.summary()['max'], 6.6)

    def test_future_header_is_recorded_without_timestamp_repair(self):
        stream = stability.Stream(5)
        stream.observe(3000000000, 'a', 1000000000)
        self.assertEqual(stream.previous, 3000000000)
        self.assertEqual(stream.counts['header_over_100ms_in_future'], 1)
        self.assertEqual(stream.age.summary()['min'], -2000)

    def test_histogram_and_duplicate_history_stay_bounded(self):
        stream = stability.Stream(5, history_limit=8)
        for stamp in range(100):
            stream.observe(stamp, stamp)
        self.assertEqual(len(stream.recent), 8)
        distribution = stability.Distribution()
        for value in range(5000):
            distribution.add(value)
        self.assertEqual(len(distribution.histogram), 4096)
        self.assertIsNone(distribution.summary()['p99'])
        self.assertEqual(distribution.summary()['max'], 4999)

    def test_raw_duplicate_includes_temperature(self):
        analysis = stability.Analysis()
        analysis.raw('$FID-1 expTime-100 PTS-1.000000$1.000000,1,2,3,4,5,6,10$')
        analysis.raw('$FID-2 expTime-100 PTS-1.066666$1.000000,1,2,3,4,5,6,11$')
        self.assertEqual(analysis.streams['raw_imu'].counts['same_time_conflict'], 1)
        self.assertEqual(analysis.streams['raw_imu'].counts['repeated_record'], 0)

    def test_bad_batch_does_not_partially_commit_valid_prefix(self):
        analysis = stability.Analysis()
        analysis.raw('$FID-1 expTime-0 PTS-1.000000$1.000000,1,2,3,4,5,6,10$bad$')
        self.assertEqual(analysis.counts['raw_parse_errors'], 1)
        self.assertNotIn('raw_imu', analysis.streams)

    def test_invalid_exposure_and_missing_fid_are_independent(self):
        analysis = stability.Analysis()
        for fid in (1, 3):
            analysis.raw(f'$FID-{fid} expTime-0 PTS-{fid}.000000${fid}.000000,1,2,3,4,5,6,10$')
        self.assertEqual(analysis.counts['zero_exposure'], 2)
        self.assertEqual(analysis.counts['fid_missing'], 1)

    def test_delayed_color_and_info_pair_by_stamp_not_callback_order(self):
        analysis = stability.Analysis()
        for side in ('right', 'left'):
            analysis.image(image(side, 1000000000))
            analysis.info(info(side, 1000000000))
        analysis.image(image('color', 1000000000))
        pairs = analysis.summary()['pairing']
        self.assertEqual(pairs['exact_four_way_groups'], 1)
        self.assertEqual(pairs['color_matches_left'], 1)

    def test_missing_interior_info_is_distinct_from_end_boundary(self):
        analysis = stability.Analysis()
        for stamp in (1000000000, 2000000000, 3000000000):
            for side in ('left', 'right'):
                analysis.image(image(side, stamp))
                if not (stamp == 2000000000 and side == 'right'):
                    analysis.info(info(side, stamp))
        analysis.image(image('left', 4000000000))
        pairs = analysis.summary()['pairing']
        self.assertEqual(pairs['interior_partial_groups'], 1)
        self.assertEqual(pairs['missing_right_info'], 1)
        self.assertEqual(pairs['boundary_partial_groups'], 1)

    def test_pair_state_stays_bounded_and_status_read_does_not_double_count(self):
        analysis = stability.Analysis(pair_limit=2)
        for stamp in range(1, 20):
            for side in ('left', 'right'):
                analysis.image(image(side, stamp))
                analysis.info(info(side, stamp))
        self.assertEqual(len(analysis.pending), 2)
        first = analysis.summary()['pairing']
        self.assertEqual(first, analysis.summary()['pairing'])
        self.assertEqual(first['exact_four_way_groups'], 19)

    def test_legacy_bag_without_info_reports_missing_coverage(self):
        analysis = stability.Analysis()
        for side in ('left', 'right'):
            analysis.image(image(side, 1000000000))
        summary = analysis.summary()
        self.assertEqual(summary['pairing']['four_way_unchecked_groups'], 1)
        self.assertNotIn('interior_partial_groups', summary['pairing'])
        self.assertIn('left_info', summary['missing_required_streams'])

    def test_invalid_shape_and_info_mismatch(self):
        analysis = stability.Analysis()
        record = image('left', 1000000000)
        record['data_size'] = 1
        analysis.image(record)
        analysis.info(info('left', 1000000000, width=3))
        self.assertEqual(analysis.counts['invalid_image_layout'], 1)
        self.assertEqual(analysis.summary()['pairing']['image_info_shape_or_frame_mismatch'], 1)

    def test_report_can_be_generated_without_ros(self):
        analysis = stability.Analysis()
        analysis.image(image('left', 1000000000))
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            stability.write_report(output, analysis, dict(state='completed', reason='test'))
            summary = json.loads((output / 'summary.json').read_text())
            self.assertEqual(summary['state'], 'completed')
            self.assertIn('left', (output / 'report.md').read_text())


if __name__ == '__main__':
    unittest.main()
