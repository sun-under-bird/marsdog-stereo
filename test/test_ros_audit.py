# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Pure timing and real local bag files; no ROS graph or hardware access."""

import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import signal
import subprocess
import time
from types import SimpleNamespace
import unittest
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
SPEC = importlib.util.spec_from_file_location('ros_audit', SCRIPTS / 'u2sc132_ros_audit.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def metadata(stamps, exposure=61, fid=1):
    """Provide exact raw counts including duplicate and regressed sample times."""
    samples = ''.join(f'${stamp},82,0,-82,0,0,1024,2528$\n' for stamp in stamps)
    return f'$FID-{fid} expTime-{exposure} PTS-1.000000 $' + samples


class AuditLogicTests(unittest.TestCase):
    """Keep anomalies visible and sampling candidates separate from acceptance."""

    def test_sample_duplicates_regressions_gaps_and_zero_exposure(self):
        """Count every sample while excluding invalid batches from candidate runs."""
        audit = MODULE.ImuTiming()
        audit.observe([1000, 4333, 4333, 4000, 50000], 61)
        self.assertEqual(audit.counts['samples'], 5)
        self.assertEqual(audit.counts['duplicate'], 1)
        self.assertEqual(audit.counts['regression'], 1)
        self.assertEqual(audit.counts['gap_over_20ms'], 1)
        longest = audit.longest_us
        audit.observe([60000, 63333, 66666], 0)
        self.assertEqual(audit.longest_us, longest)
        self.assertEqual(audit.counts['samples'], 8)

    def test_candidate_breaks_at_missing_samples_and_histogram_stays_bounded(self):
        """Do not join gaps or grow RAM with arbitrarily many distinct intervals."""
        audit = MODULE.ImuTiming()
        audit.observe([1000, 4333, 7666, 14332, 17665], 61)
        self.assertEqual(audit.longest_us, 6666)
        stamps = [20000]
        for delta in range(1, 3000):
            stamps.append(stamps[-1] + delta)
        audit.observe(stamps, 61)
        self.assertLessEqual(len(audit.intervals), 1025)

    def test_image_fps_does_not_hide_header_regression_or_duplicate(self):
        """Receive cadence and camera header order are independent observations."""
        audit = MODULE.ImageTiming()
        for stamp, received, crc in [(100, 10, 1), (90, 20, 2), (90, 30, 2)]:
            audit.observe(stamp, received, crc)
        self.assertEqual(audit.counts['frames'], 3)
        self.assertEqual(audit.counts['regression'], 1)
        self.assertEqual(audit.counts['duplicate'], 1)
        self.assertEqual(audit.counts['same_crc'], 1)

    def test_safe_command_does_not_enable_driver_si_or_automatic_recovery(self):
        """Diagnostic conversion stays in the bag rather than the online publisher."""
        args = SimpleNamespace(serial='00.00.01')
        command = MODULE.camera_command('/bin/fake-camera', args)
        self.assertIn('enable_imu:=false', command)
        self.assertIn('usb_stop_on_error:=true', command)
        self.assertIn('usb_clock_sync:=false', command)
        self.assertIn('publish_left_color:=true', command)
        self.assertIn('left_frame_id:=cam0', command)
        self.assertNotIn('stop_on_imu_gap:=false', command)

    def test_requested_mode_and_explicit_driver_imu_reach_the_camera(self):
        """Honor the requested dimensions while keeping gap continuation explicit."""
        args = SimpleNamespace(serial='00.00.01', image_width=1280, image_height=480,
                               framerate=15, driver_imu=True, continue_on_imu_gap=True,
                               clock_sync=True)
        command = MODULE.camera_command('/bin/fake-camera', args)
        for parameter in ['image_width:=1280', 'image_height:=480', 'framerate:=15',
                          'enable_imu:=true', 'gyro_lsb_per_deg_s:=8.2',
                          'accel_lsb_per_g:=1024.0', 'imu_qos_depth:=256',
                          'stop_on_imu_gap:=false', 'usb_clock_sync:=true']:
            self.assertIn(parameter, command)
        self.assertIn('~/imu:=/camera/imu/data_raw', command)

    def test_usb3_requirement_reaches_the_driver_not_only_the_host_monitor(self):
        """Reject a downgraded link again when the driver actually opens it."""
        command = MODULE.camera_command(
            '/bin/fake-camera', SimpleNamespace(serial='00.00.01', require_usb3=True))
        for parameter in ['usb_require_usb3:=true', 'usb_stop_on_error:=true',
                          'usb_startup_timeout_ms:=15000', 'usb_trace_lifecycle:=true']:
            self.assertIn(parameter, command)

    def test_usb_link_guard_detects_downgrade_without_opening_any_device(self):
        """Use synthetic sysfs files; polling must never inspect live device users."""
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)
            identity = dict(idVendor='414c', idProduct='6573', serial='00.00.01',
                            busnum='4', devnum='2', speed='5000')
            for key, value in identity.items():
                (path / key).write_text(value)
            before = dict(sysfs=str(path), identity=identity)
            self.assertEqual(MODULE.usb_link_state(before), identity)
            (path / 'speed').write_text('480')
            with self.assertRaisesRegex(RuntimeError, 'identity/speed changed'):
                MODULE.usb_link_state(before)
            (path / 'speed').unlink()
            with self.assertRaises(OSError):
                MODULE.usb_link_state(before)

    def test_background_modes_forward_resolution_and_recording_options(self):
        """Do not silently revert to the old mode across sudo and runuser."""
        args = SimpleNamespace(output_dir=Path('/tmp/test-audit'), hours=8,
                               setup=Path('/tmp/test-install/setup.bash'), owner='test',
                               serial='00.00.01', imu_profile='icm45686-reset-defaults',
                               reserve_gib=10, domain_id=219, image_width=1280,
                               image_height=480, framerate=15, driver_imu=True,
                               continue_on_imu_gap=True, require_usb3=True, storage_resilient=True,
                               clock_sync=True)
        for mode in ['host', 'run']:
            command = MODULE.forwarded(args, mode)
            self.assertEqual(command[0], mode)
            for option, value in [('--image-width', '1280'), ('--image-height', '480'),
                                  ('--framerate', '15')]:
                self.assertEqual(command[command.index(option) + 1], value)
            for option in ['--driver-imu', '--continue-on-imu-gap', '--require-usb3',
                           '--storage-resilient', '--clock-sync']:
                self.assertIn(option, command)

    def test_launch_status_supports_paths_and_retains_previous_file_on_failure(self):
        """A manifest failure must not truncate the last complete status record."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'status.json'
            MODULE.save_json(path, dict(output=Path(directory)))
            self.assertEqual(json.loads(path.read_text())['output'], directory)
            with self.assertRaises(TypeError):
                MODULE.save_json(path, dict(invalid=object()))
            self.assertEqual(json.loads(path.read_text())['output'], directory)


class AuditStorageTests(unittest.TestCase):
    """Actually write/read bags without rclpy.init or any publisher."""

    def test_resilient_writer_survives_a_concurrent_read_transaction(self):
        """Exercise the observed lock conflict in a disposable subprocess bag."""
        program = f'''
import sqlite3
import sys
import tempfile
from pathlib import Path
sys.path.insert(0, {str(SCRIPTS)!r})
from u2sc132_ros_audit import Archive
with tempfile.TemporaryDirectory() as temporary:
    output = Path(temporary)
    archive = Archive(output, 'raw', resilient=True)
    database = next((output / 'imu_bag').glob('*.db3'))
    reader = sqlite3.connect('file:' + str(database) + '?mode=ro', uri=True)
    assert reader.execute('PRAGMA journal_mode').fetchone()[0] == 'wal'
    reader.execute('BEGIN')
    reader.execute('SELECT COUNT(*) FROM messages').fetchone()
    for index in range(200):
        archive.raw('$FID-1 expTime-1 PTS-1.000000 $$1.000000,0,0,0,0,0,1024,20$',
                    1000 + index, index)
    archive.close()
    reader.rollback()
    reader.close()
    connection = sqlite3.connect(database)
    assert connection.execute('PRAGMA integrity_check').fetchone()[0] == 'ok'
    assert connection.execute('SELECT COUNT(*) FROM messages').fetchone()[0] == 401
    connection.close()
'''
        result = subprocess.run([sys.executable, '-c', program], capture_output=True,
                                text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def read(self, path):
        """Deserialize all records, retaining both header and receive times."""
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
        values = []
        types = reader.get_all_topics_and_types()
        self.assertNotIn('sensor_msgs/msg/Image', {topic.type for topic in types})
        while reader.has_next():
            topic, data, received = reader.read_next()
            message_type = Imu if topic == '/camera/imu/data_raw' else String
            values.append((topic, deserialize_message(data, message_type), received))
        return values

    def test_si_uses_device_time_and_preserves_all_anomalies_and_raw_text(self):
        """Keep duplicate/regressed headers and exact counts with explicit provenance."""
        with tempfile.TemporaryDirectory() as directory:
            archive = MODULE.Archive(Path(directory), 'icm45686-reset-defaults')
            text = metadata(['1.003333', '1.003333', '1.000000'], exposure=0)
            archive.raw(text, 1790000000000000000, 100)
            archive.close()
            self.assertTrue((Path(directory) / 'imu_bag/metadata.yaml').exists())
            messages = self.read(Path(directory) / 'imu_bag')
            self.assertEqual(sum(archive.messages.values()), len(messages))
            imu = [m for topic, m, _ in messages if topic == '/camera/imu/data_raw']
            self.assertEqual(len(imu), 3)
            self.assertEqual([m.header.stamp.nanosec for m in imu],
                             [3333000, 3333000, 0])
            self.assertTrue(all(m.header.stamp.sec == 1 for m in imu))
            self.assertAlmostEqual(imu[0].linear_acceleration.z, 9.80665)
            self.assertAlmostEqual(imu[0].angular_velocity.x, 0.17453292519943295)
            raw = [m.data for topic, m, _ in messages if topic == '/camera/vendor_metadata']
            self.assertEqual(raw, [text])
            configs = [json.loads(m.data) for topic, m, _ in messages
                       if topic == '/camera/capture_events']
            config = next(value for value in configs if value['kind'] == 'recording_config')
            self.assertEqual(config['imu_header_clock'], 'original_device_time')
            self.assertFalse(config['scale_verified_in_camera_firmware'])
            self.assertEqual(archive.options.max_bagfile_duration, 3600)

    def test_raw_only_and_malformed_records_never_disappear(self):
        """Unknown units stay raw and invalid text remains available for review."""
        with tempfile.TemporaryDirectory() as directory:
            archive = MODULE.Archive(Path(directory), 'raw')
            archive.raw('malformed vendor block', 1000, 100)
            archive.raw(metadata(['1.003333']), 2000, 200)
            archive.close()
            messages = self.read(Path(directory) / 'imu_bag')
            self.assertEqual(sum(t == '/camera/vendor_metadata' for t, _, _ in messages), 2)
            self.assertFalse(any(t == '/camera/imu/data_raw' for t, _, _ in messages))
            self.assertEqual(archive.counts['parse_error'], 1)

    def test_online_imu_is_archived_exactly_without_a_second_converted_copy(self):
        """Keep driver stamps and values distinct from the raw device clock."""
        from sensor_msgs.msg import Imu
        with tempfile.TemporaryDirectory() as directory:
            archive = MODULE.Archive(Path(directory), 'icm45686-reset-defaults', driver_imu=True)
            archive.raw(metadata(['1.000000', '1.001500']), 1000, 100)
            for index in range(2):
                message = Imu()
                message.header.stamp.sec = 120
                message.header.stamp.nanosec = index * 1_500_000
                message.angular_velocity.x = 123.0
                archive.online_imu(message, 2000 + index, 200 + index)
            archive.close()
            messages = self.read(Path(directory) / 'imu_bag')
            imu = [m for topic, m, _ in messages if topic == '/camera/imu/data_raw']
            self.assertEqual(len(imu), 2)
            self.assertEqual([m.header.stamp.sec for m in imu], [120, 120])
            self.assertTrue(all(m.angular_velocity.x == 123.0 for m in imu))
            self.assertEqual(archive.counts['si_samples'], 2)
            config = next(json.loads(m.data) for topic, m, _ in messages
                          if topic == '/camera/capture_events' and
                          json.loads(m.data).get('kind') == 'recording_config')
            self.assertTrue(config['driver_si_enabled'])
            self.assertEqual(config['imu_header_clock'], 'unchanged_driver_mapping')

    def test_image_record_contains_headers_checksum_and_no_pixel_payload(self):
        """Persist a small record even while subscribing to the complete image."""
        from sensor_msgs.msg import Image
        with tempfile.TemporaryDirectory() as directory:
            archive = MODULE.Archive(Path(directory), 'raw')
            image = Image()
            image.width = 2
            image.height = 1
            image.step = 2
            image.encoding = 'mono8'
            image.data = [16, 235]
            image.header.stamp.sec = 123
            archive.image('left', image, 1000, 100)
            archive.close()
            messages = self.read(Path(directory) / 'imu_bag')
            record = json.loads(next(m.data for t, m, _ in messages
                                     if t == '/camera/image_headers'))
            self.assertEqual(record['stamp_ns'], 123000000000)
            self.assertEqual(record['data_size'], 2)
            self.assertIn('crc32', record)
            self.assertNotIn('data', record)

    def test_signal_finalizes_bag_and_stops_only_the_owned_fake_camera(self):
        """Exercise the recording cancellation lifecycle without opening ROS or USB."""
        with tempfile.TemporaryDirectory() as directory:
            camera = mock.Mock()
            camera.pid = 12345
            camera.returncode = None
            camera.poll.side_effect = lambda: camera.returncode

            def interrupt(_number):
                camera.returncode = 0

            camera.send_signal.side_effect = interrupt
            calls = 0

            def spin(_node, timeout_sec):
                nonlocal calls
                calls += 1
                if calls == 1:
                    signal.raise_signal(signal.SIGINT)
                time.sleep(min(timeout_sec, 0.01))

            args = SimpleNamespace(output_dir=directory, imu_profile='raw', hours=8,
                                   serial='00.00.01', reserve_gib=10, domain_id=222)
            previous = {number: signal.getsignal(number)
                        for number in [signal.SIGINT, signal.SIGTERM]}
            try:
                with mock.patch('rclpy.init'), mock.patch('rclpy.ok', return_value=False), \
                        mock.patch('rclpy.spin_once', side_effect=spin), \
                        mock.patch.object(MODULE, 'make_observer', return_value=mock.Mock()), \
                        mock.patch('ament_index_python.packages.get_package_prefix',
                                   return_value=directory), \
                        mock.patch.object(MODULE.subprocess, 'Popen', return_value=camera):
                    self.assertEqual(MODULE.run(args), 0)
            finally:
                for number, handler in previous.items():
                    signal.signal(number, handler)
            summary = json.loads((Path(directory) / 'summary.json').read_text())
            self.assertEqual(summary['state'], 'stopped')
            camera.send_signal.assert_called_once_with(signal.SIGINT)
            self.assertTrue((Path(directory) / 'imu_bag/metadata.yaml').exists())


if __name__ == '__main__':
    unittest.main()
