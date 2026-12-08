# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Pure tests: importing and checking the audit never opens USB or ROS."""

import importlib.util
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock


SPEC = importlib.util.spec_from_file_location(
    'overnight', Path(__file__).resolve().parents[1] / 'scripts/u2sc132_overnight.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def row(index, timestamp, samples, session=1, exposure=7813):
    """Construct recorded data without invoking a camera collector."""
    return dict(index=index, session=session, decode_ok=True, parse_ok=True,
                image_hash=index, fid=index + 1, pts_us=timestamp,
                exposure_us=exposure, imu_timestamps_us=samples,
                uvc_pts_raw=index + 1, elapsed_s=index / 30,
                completion_host_ns=1_000_000_000 + round(index / 30 * 1e9))


class AuditTests(unittest.TestCase):
    """Exercise raw timing faults that a publishing filter can otherwise mask."""

    def test_cleanup_never_rebinds_even_without_vmware_flag(self):
        """Old callers cannot revive automatic control-interface recovery."""
        with mock.patch.object(MODULE, 'camera_state', side_effect=AssertionError('sysfs')), \
                mock.patch.object(MODULE.subprocess, 'run', side_effect=AssertionError('process')):
            for original in [[], [dict(name='synthetic', serial='00.00.01')]]:
                self.assertIn('rebinding disabled', MODULE.restore_kernel(original))

    def test_zero_exposure_does_not_hide_both_regressions(self):
        """Keep counting timestamps even when an exposure check would reject."""
        audit = MODULE.Audit()
        audit.frame(row(0, 100_000, [101_000, 104_333]))
        events = audit.frame(row(1, 80_000, [81_000, 84_333], exposure=0))
        kinds = {event['kind'] for event in events}
        self.assertTrue({'zero_exposure', 'image_regression', 'imu_cross_regression'} <= kinds)
        self.assertEqual(audit.counts['imu_samples'], 4)

    def test_cross_duplicate_is_separate_from_backward_time(self):
        """Distinguish equality from a genuinely smaller timestamp."""
        audit = MODULE.Audit()
        audit.frame(row(0, 100_000, [101_000, 104_333]))
        audit.frame(row(1, 133_333, [104_333, 107_666]))
        self.assertEqual(audit.counts['imu_cross_duplicate'], 1)
        self.assertEqual(audit.counts['imu_cross_regression'], 0)

    def test_new_capture_session_resets_clock_comparison(self):
        """Do not compare reboot/reconnect timestamps as one continuous session."""
        audit = MODULE.Audit()
        audit.frame(row(0, 999_000_000, [999_001_000]))
        events = audit.frame(row(1, 1000, [2000], session=2))
        self.assertFalse(events)
        self.assertEqual(audit.counts['frames'], 2)

    def test_uvc_wrap_is_not_a_regression(self):
        """Honor the standard unsigned 32-bit clock wrap."""
        audit = MODULE.Audit()
        before = row(0, 100_000, [101_000])
        after = row(1, 133_333, [134_333])
        before['uvc_pts_raw'] = 2**32 - 16
        after['uvc_pts_raw'] = 32
        audit.frame(before)
        audit.frame(after)
        self.assertEqual(audit.counts['uvc_regression'], 0)

    def test_image_repeat_is_only_a_candidate(self):
        """A stationary scene must not be declared a confirmed camera freeze."""
        audit = MODULE.Audit()
        for index in range(61):
            frame = row(index, 100_000 + index * 3333, [101_000 + index * 3333])
            frame['image_hash'] = 123
            audit.frame(frame)
        self.assertEqual(audit.counts['identical_image_candidate'], 1)
        self.assertEqual(audit.counts['image_decode_error'], 0)


class SupervisorTests(unittest.TestCase):
    """Check process exit reporting using a fake collector, with hardware mocked."""

    def exercise(self, messages, vmware_safe=False):
        """Run an isolated local process; never inspect or open a USB device."""
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            collector = output / 'fake_collector'
            preflight = ('import sys\nassert "--stop-on-usb-error" in sys.argv\n'
                         if vmware_safe else '')
            collector.write_text('#!/usr/bin/python3\n' + preflight + ''.join(
                'print(' + repr(json.dumps(message)) + ', flush=True)\n' for message in messages))
            collector.chmod(0o755)
            args = SimpleNamespace(output_dir=str(output), collector=str(collector),
                                   seconds=1, format='MJPEG', owner_uid=1000, owner_gid=1000)
            if vmware_safe:
                args.vmware_safe = True
            with mock.patch.object(MODULE, 'camera_state', return_value=[{}]), \
                    mock.patch.object(MODULE, 'restore_kernel',
                                      return_value='mocked') as restore, \
                    mock.patch.object(MODULE.shutil, 'disk_usage',
                                      return_value=SimpleNamespace(free=10 * 1024**3)), \
                    mock.patch.object(MODULE.signal, 'signal'), \
                    mock.patch.object(MODULE.os, 'geteuid', return_value=1000), \
                    contextlib.redirect_stdout(io.StringIO()):
                result = MODULE.supervise(args)
                if vmware_safe:
                    restore.assert_not_called()
                else:
                    restore.assert_called_once()
            return result, json.loads((output / 'summary.json').read_text())

    def test_zero_exit_without_finish_record_is_failure(self):
        """A zero process exit code alone must not mean completed capture."""
        result, summary = self.exercise([dict(type='started')])
        self.assertEqual(result, 1)
        self.assertEqual(summary['state'], 'collector_failed')

    def test_no_frames_cannot_be_reported_as_completed(self):
        """A collector that never receives an image has a distinct failure state."""
        result, summary = self.exercise([dict(type='finished')])
        self.assertEqual(result, 1)
        self.assertEqual(summary['state'], 'completed_no_frames')

    def test_valid_frame_and_finish_are_saved(self):
        """Preserve all counters and final status on an ordinary collector exit."""
        frame = dict(type='frame', **row(0, 100_000, [101_000]))
        result, summary = self.exercise([frame, dict(type='finished')])
        self.assertEqual(result, 0)
        self.assertEqual(summary['state'], 'completed')
        self.assertEqual(summary['counts']['frames'], 1)

    def test_vmware_mode_forwards_stop_flag_and_never_rebinds_control(self):
        """Safe mode must not invoke USB recovery during supervisor cleanup."""
        frame = dict(type='frame', **row(0, 100_000, [101_000]))
        result, summary = self.exercise([frame, dict(type='finished')], vmware_safe=True)
        self.assertEqual(result, 0)
        self.assertIn('prohibits control-interface rebinding', summary['kernel_cleanup'])


if __name__ == '__main__':
    unittest.main()
