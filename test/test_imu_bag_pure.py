# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Raw parsing and unit conversions without importing ROS or touching hardware."""

import importlib.util
import math
from pathlib import Path
import unittest

SPEC = importlib.util.spec_from_file_location(
    'imu_bag', Path(__file__).resolve().parents[1] / 'scripts/u2sc132_bag.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class BagConversionTests(unittest.TestCase):
    """Keep timing evidence and standard units independent of the ROS transport."""

    def test_raw_timestamps_and_duplicates_are_preserved(self):
        """Do not resample or silently deduplicate sensor measurements."""
        text = ('$FID-1 expTime-0 PTS-1.000000 $$1.000001,82,0,-82,0,0,1024,20$\n'
                '$1.000001,82,0,-82,0,0,1024,20$\n')
        samples = MODULE.imu_rows(text)
        self.assertEqual([sample[0] for sample in samples], [1_000_001, 1_000_001])
        self.assertEqual(samples[0][1], [82, 0, -82, 0, 0, 1024])

    def test_selected_reset_profile_produces_si_units(self):
        """Use the datasheet nominal sensitivity for the user-selected profile."""
        gyro, accel = MODULE.si_axes([82, 0, -82, 0, 0, 1024], 8.2, 1024)
        self.assertAlmostEqual(gyro[0], math.pi / 18)
        self.assertAlmostEqual(gyro[2], -math.pi / 18)
        self.assertAlmostEqual(accel[2], 9.80665)

    def test_extended_twenty_sample_batch_keeps_every_timestamp(self):
        """Accept the new batch length without truncating at ten samples."""
        text = '$FID-1 expTime-1 PTS-1.000000 $'
        text += ''.join(f'$1.{index * 1500:06d},82,0,0,0,0,1024,20$\n'
                        for index in range(20))
        samples = MODULE.imu_rows(text)
        self.assertEqual(len(samples), 20)
        self.assertEqual(samples[-1][0] - samples[0][0], 28_500)

    def test_unknown_and_invalid_sensitivities_cannot_produce_si(self):
        """Reject values that would invent units or create nonfinite samples."""
        for value in [0, -1, float('nan'), float('inf')]:
            with self.assertRaises(ValueError):
                MODULE.si_axes([0] * 6, value, 1024)
            with self.assertRaises(ValueError):
                MODULE.si_axes([0] * 6, 8.2, value)

    def test_malformed_axes_and_timestamp_are_rejected(self):
        """Avoid accepting truncated, overflowing, or ambiguous raw samples."""
        for sample in ['1.00001,0,0,0,0,0,0,20', '1.000001,32768,0,0,0,0,0,20',
                       '1.000001,0,0,0,0,0,20']:
            with self.assertRaises(ValueError):
                MODULE.imu_rows('$FID-1 expTime-1 PTS-1.000000 $$' + sample + '$')


class ContinuityTests(unittest.TestCase):
    """Avoid joining disconnected bursts into an apparent overnight sequence."""

    def test_gaps_and_duplicate_timestamps_split_candidates(self):
        """A burst must not gain duration from a long missing interval."""
        candidate = MODULE.Continuity()
        candidate.observe(1, 7813, [(1000, []), (4333, []), (4333, []), (7666, [])])
        candidate.observe(1, 7813, [(100_000, []), (103_333, [])])
        self.assertAlmostEqual(candidate.status()['longest_candidate_run_seconds'], 0.003333)
        self.assertEqual(candidate.status()['longest_candidate_run_samples'], 2)

    def test_zero_exposure_and_sessions_do_not_join_runs(self):
        """Keep invalid batches and reconnect boundaries out of candidate spans."""
        candidate = MODULE.Continuity()
        candidate.observe(1, 7813, [(1000, []), (4333, [])])
        candidate.observe(1, 0, [(7666, []), (10_999, [])])
        candidate.observe(2, 7813, [(14_332, []), (17_665, [])])
        self.assertAlmostEqual(candidate.status()['longest_candidate_run_seconds'], 0.003333)


if __name__ == '__main__':
    unittest.main()
