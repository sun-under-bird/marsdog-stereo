# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Allan input acceptance tests; no Docker, ROS discovery or hardware."""

import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np


SPEC = importlib.util.spec_from_file_location(
    'allan_calibrate', Path(__file__).resolve().parents[1] / 'scripts/allan_calibrate.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class AllanAcceptanceTests(unittest.TestCase):
    def stamps(self):
        # Exactly three hours, 10 Hz, fixed future offset is irrelevant to tau.
        return 1700000002300000000 + np.arange(108001, dtype=np.int64) * 100000000

    def test_uniform_static_recording_can_advance(self):
        report = MODULE.quality(self.stamps())
        self.assertTrue(report['ready_for_compute'])
        self.assertEqual(report['actual_rate_hz'], 10)
        self.assertEqual(report['duration_sec'], 10800)

    def test_header_regression_is_not_sorted_away(self):
        stamps = self.stamps()
        stamps[1000], stamps[1001] = stamps[1001], stamps[1000]
        report = MODULE.quality(stamps)
        self.assertFalse(report['ready_for_compute'])
        self.assertEqual(report['regressions'], 1)
        self.assertEqual(stamps[1000] - stamps[1001], 100000000)

    def test_nonadjacent_duplicate_timestamp_is_detected(self):
        stamps = self.stamps()
        stamps[3000] = stamps[1000]
        report = MODULE.quality(stamps)
        self.assertFalse(report['ready_for_compute'])
        self.assertEqual(report['duplicate_header_stamps'], 1)

    def test_single_missing_sample_rejects_uniform_assumption(self):
        report = MODULE.quality(np.delete(self.stamps(), 1000))
        self.assertFalse(report['ready_for_compute'])
        self.assertEqual(report['gaps_over_1_5_median'], 1)

    def test_compressed_time_interval_rejects_uniform_assumption(self):
        stamps = self.stamps()
        stamps[1000] = stamps[999] + 10000000
        report = MODULE.quality(stamps)
        self.assertFalse(report['ready_for_compute'])
        self.assertEqual(report['intervals_under_0_5_median'], 1)

    def test_empty_short_nonfinite_inputs_do_not_advance(self):
        for stamps, nonfinite in (([], 0), (self.stamps()[:100], 0), (self.stamps(), 1)):
            with self.subTest(nonfinite=nonfinite, count=len(stamps)):
                self.assertFalse(MODULE.quality(stamps, nonfinite)['ready_for_compute'])

    def test_invalid_header_is_rejected(self):
        stamps = self.stamps()
        stamps[0] = 0
        self.assertFalse(MODULE.quality(stamps)['ready_for_compute'])

    def test_decimation_uses_integer_nominal_rate_not_rounded_down_ratio(self):
        report = dict(count=3240000, nominal_rate_hz=300, actual_rate_hz=299.99)
        config = MODULE.config_text(report, MODULE.TOPIC)
        self.assertIn('imu_rate: 300\nmeasure_rate: 100\n', config)
        self.assertIn('sequence_time: 10801\n', config)

    def test_nondivisible_rate_keeps_all_samples(self):
        config = MODULE.config_text(dict(count=3010000, nominal_rate_hz=301), MODULE.TOPIC)
        self.assertIn('measure_rate: 301\n', config)

    def test_csv_requires_finite_positive_axes_and_tau_10(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'allan_variance.csv'
            valid = np.ones((100, 7))
            valid[:, 0] = np.arange(1, 101) / 10
            np.savetxt(path, valid)
            self.assertEqual(MODULE.validate_csv(path)['tau_max_sec'], 10)
            for bad in (0, -1, float('nan'), float('inf')):
                changed = valid.copy()
                changed[1, 2] = bad
                np.savetxt(path, changed)
                with self.subTest(bad=bad), self.assertRaises(MODULE.WorkflowError):
                    MODULE.validate_csv(path)
            np.savetxt(path, valid[:-1])
            with self.assertRaises(MODULE.WorkflowError):
                MODULE.validate_csv(path)


if __name__ == '__main__':
    unittest.main()
