# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Real rosbag2/CDR file tests; no rclpy.init, ROS domain, publisher, or hardware."""

import importlib.util
import json
import math
from pathlib import Path
import tempfile
import time
import unittest

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import String

SPEC = importlib.util.spec_from_file_location(
    'imu_bag', Path(__file__).resolve().parents[1] / 'scripts/u2sc132_bag.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def batch(index, stamp, exposure=0):
    """Supply synthetic physical readings with an explicit timestamp sequence."""
    text = ('$FID-1 expTime-0 PTS-1.000000 $$' + stamp + ',82,0,0,0,0,1024,20$\n')
    return dict(index=index, session=1, first_payload_host_ns=1_790_000_000_000_000_000,
                completion_host_ns=1_790_000_000_001_000_000 + index * 1_000_000,
                elapsed_s=index / 30, uvc_pts_raw=index + 1, parse_ok=True,
                fid=index + 1, pts_us=1_000_000, exposure_us=exposure, vendor_text=text)


def read(path):
    """Read local bag files directly without creating a ROS participant."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    messages = []
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        message_type = Imu if topic == '/camera/imu/data_raw' else String
        messages.append((topic, deserialize_message(data, message_type), timestamp))
    return messages


class BagStorageTests(unittest.TestCase):
    """Verify archive units, fidelity, finalization, and failure visibility."""

    def test_one_hour_split_uses_seconds_and_retains_all_records(self):
        """Advance actual bag timestamps across an hour without waiting on a wall clock."""
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'hourly'
            bag = MODULE.ImuBag(path, 0, 1024)
            now = time.time_ns()
            for seconds in (1, 3599, 3601, 3602):
                bag.event(dict(kind='split_probe', seconds=seconds), now + seconds * 10**9)
            bag.close()
            self.assertGreaterEqual(len(list(path.glob('*.db3'))), 2)
            records = [json.loads(message.data) for topic, message, _ in read(path)
                       if topic == '/camera/capture_events']
            self.assertEqual([row['seconds'] for row in records if row['kind'] == 'split_probe'],
                             [1, 3599, 3601, 3602])

    def test_si_bag_preserves_bad_timing_and_conversion_provenance(self):
        """Store regressed headers as evidence; do not force valid Allan data."""
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'imu_bag'
            bag = MODULE.ImuBag(path, 8.2, 1024, 'icm45686-reset-defaults')
            bag.frame(batch(0, '1.003333'))
            bag.frame(batch(1, '1.000000'))
            bag.close()
            self.assertTrue((path / 'metadata.yaml').exists())
            messages = read(path)
            imu = [message for topic, message, _ in messages if topic == '/camera/imu/data_raw']
            self.assertEqual(len(imu), 2)
            self.assertAlmostEqual(imu[0].linear_acceleration.z, 9.80665)
            self.assertAlmostEqual(imu[0].angular_velocity.x, math.pi / 18)
            self.assertEqual(imu[0].orientation_covariance[0], -1)
            before = imu[0].header.stamp.sec * 10**9 + imu[0].header.stamp.nanosec
            after = imu[1].header.stamp.sec * 10**9 + imu[1].header.stamp.nanosec
            self.assertEqual(after - before, -3_333_000)
            raw = [message for topic, message, _ in messages if topic == '/camera/vendor_metadata']
            self.assertEqual(raw[0].data, batch(0, '1.003333')['vendor_text'])
            configs = [json.loads(message.data) for topic, message, _ in messages
                       if topic == '/camera/capture_events']
            config = next(value for value in configs if value['kind'] == 'imu_conversion_config')
            self.assertEqual(config['profile'], 'icm45686-reset-defaults')
            self.assertFalse(config['scale_verified_in_camera_firmware'])

    def test_unknown_gyro_creates_raw_archive_without_fake_imu(self):
        """Unknown sensitivities must not be disguised as standard IMU units."""
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'raw_bag'
            bag = MODULE.ImuBag(path, 0, 1024)
            bag.frame(batch(0, '1.003333'))
            bag.close()
            topics = {topic for topic, _message, _stamp in read(path)}
            self.assertIn('/camera/vendor_metadata', topics)
            self.assertNotIn('/camera/imu/data_raw', topics)

    def test_extended_batch_records_twenty_si_messages_and_exact_text(self):
        """A new firmware batch must survive CDR writing and reading in full."""
        row = batch(0, '1.000000', exposure=1)
        row.update(vendor_block_offset=1024, vendor_block_bytes=2048)
        row['vendor_text'] = '$FID-1 expTime-1 PTS-1.000000 $' + ''.join(
            f'$1.{index * 1500:06d},82,0,0,0,0,1024,20$\n' for index in range(20))
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'extended_bag'
            bag = MODULE.ImuBag(path, 8.2, 1024)
            bag.frame(row)
            bag.close()
            messages = read(path)
            imu = [message for topic, message, _ in messages if topic == '/camera/imu/data_raw']
            self.assertEqual(len(imu), 20)
            first = imu[0].header.stamp.sec * 10**9 + imu[0].header.stamp.nanosec
            last = imu[-1].header.stamp.sec * 10**9 + imu[-1].header.stamp.nanosec
            self.assertEqual(last - first, 28_500_000)
            raw = [message.data for topic, message, _ in messages
                   if topic == '/camera/vendor_metadata']
            self.assertEqual(raw, [row['vendor_text']])
            contexts = [json.loads(message.data) for topic, message, _ in messages
                        if topic == '/camera/capture_events']
            context = next(value for value in contexts if value['kind'] == 'batch_context')
            self.assertEqual(context['vendor_block_offset'], 1024)
            self.assertEqual(context['vendor_block_bytes'], 2048)


if __name__ == '__main__':
    unittest.main()
