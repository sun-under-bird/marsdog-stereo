# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Archive raw IMU batches and, with explicit sensitivities, SI IMU in rosbag2."""

from collections import Counter
import json
import math
import re
import time


def imu_rows(text):
    """Read integer timestamps and six-axis counts without replacing sample times."""
    parts = [part.strip() for part in text.split('$') if part.strip()]
    samples = []
    for part in parts[1:]:
        values = part.split(',')
        if len(values) != 8 or not re.fullmatch(r'\d+\.\d{6}', values[0]):
            raise ValueError('invalid raw IMU row')
        seconds, micros = values[0].split('.')
        axes = [int(value) for value in values[1:7]]
        if not all(-32768 <= value <= 32767 for value in axes):
            raise ValueError('raw IMU axis outside int16 range')
        samples.append((int(seconds) * 1_000_000 + int(micros), axes))
    return samples


def si_axes(axes, gyro_lsb_per_deg_s, accel_lsb_per_g):
    """Convert only with explicit finite positive sensitivity values."""
    if not all(math.isfinite(value) and value > 0
               for value in [gyro_lsb_per_deg_s, accel_lsb_per_g]):
        raise ValueError('both IMU sensitivities must be confirmed positive values')
    gyro = [value / gyro_lsb_per_deg_s * math.pi / 180 for value in axes[:3]]
    accel = [value / accel_lsb_per_g * 9.80665 for value in axes[3:]]
    return gyro, accel


class Continuity:
    """Measure candidate runs without declaring them suitable Allan datasets."""

    def __init__(self, max_gap_us=5000):
        """Use a declared software gap limit, independent of any advertised ODR."""
        self.max_gap_us = max_gap_us
        self.session = None
        self.first = None
        self.last = None
        self.samples = 0
        self.longest_us = 0
        self.longest_samples = 0

    def observe(self, session, exposure_us, samples):
        """Split on reconnects, zero exposure, nonpositive steps, and large gaps."""
        if session != self.session or exposure_us == 0:
            self.first = self.last = None
            self.samples = 0
            self.session = session
        if exposure_us == 0:
            return
        for timestamp, _axes in samples:
            if timestamp <= 0:
                self.first = self.last = None
                self.samples = 0
                continue
            if self.last is None or not 0 < timestamp - self.last <= self.max_gap_us:
                self.first = timestamp
                self.samples = 0
            self.last = timestamp
            self.samples += 1
            duration = self.last - self.first
            if duration >= self.longest_us:
                self.longest_us = duration
                self.longest_samples = self.samples

    def status(self):
        """Report candidate length; stationarity and uniformity still need checks."""
        return dict(candidate_max_gap_us=self.max_gap_us,
                    longest_candidate_run_seconds=self.longest_us / 1e6,
                    longest_candidate_run_samples=self.longest_samples,
                    allan_suitability='not validated: check gaps, stationarity and uniformity')


class ImuBag:
    """Write bag files directly without ROS publishers, discovery, or a ROS domain."""

    def __init__(self, path, gyro_lsb_per_deg_s=0, accel_lsb_per_g=0, profile='explicit'):
        """Retain raw data and add sensor_msgs/Imu only with explicit scales."""
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String

        self.serialize = serialize_message
        self.imu_type = Imu
        self.string_type = String
        self.gyro_scale = gyro_lsb_per_deg_s
        self.accel_scale = accel_lsb_per_g
        self.profile = profile
        self.si_enabled = gyro_lsb_per_deg_s > 0 and accel_lsb_per_g > 0
        if self.si_enabled:
            si_axes([0] * 6, gyro_lsb_per_deg_s, accel_lsb_per_g)
        self.messages = Counter()
        self.continuity = Continuity()
        self.session = None
        self.offset_ns = None
        self.path = str(path)
        self.writer = rosbag2_py.SequentialWriter()
        options = rosbag2_py.StorageOptions(uri=self.path, storage_id='sqlite3')
        options.max_bagfile_duration = 3600
        options.max_bagfile_size = 512 * 1024 * 1024
        self.writer.open(options, rosbag2_py.ConverterOptions('cdr', 'cdr'))
        topics = [('/camera/vendor_metadata', 'std_msgs/msg/String'),
                  ('/camera/capture_events', 'std_msgs/msg/String')]
        if self.si_enabled:
            topics.append(('/camera/imu/data_raw', 'sensor_msgs/msg/Imu'))
        for name, message_type in topics:
            self.writer.create_topic(rosbag2_py.TopicMetadata(
                name=name, type=message_type, serialization_format='cdr'))
        self.event(dict(kind='imu_conversion_config', **self.status()), time.time_ns())

    def string(self, topic, text, timestamp_ns):
        """Serialize a text record at the original batch receive time."""
        message = self.string_type()
        message.data = text
        self.writer.write(topic, self.serialize(message), timestamp_ns)
        self.messages[topic] += 1

    def event(self, value, timestamp_ns):
        """Keep capture boundaries and timing anomalies alongside sensor data."""
        self.string('/camera/capture_events', json.dumps(value, separators=(',', ':')),
                    timestamp_ns)

    def frame(self, row):
        """Preserve every parsed batch, including zero exposure and bad timing."""
        received_ns = row['completion_host_ns']
        context = {name: row[name] for name in [
            'index', 'session', 'first_payload_host_ns', 'completion_host_ns',
            'elapsed_s', 'uvc_pts_raw', 'parse_ok']}
        for name in ['vendor_block_offset', 'vendor_block_bytes']:
            if name in row:
                context[name] = row[name]
        context['kind'] = 'batch_context'
        if not row['parse_ok']:
            context['parse_error'] = row.get('parse_error', '')
            context['vendor_block_hex'] = row.get('vendor_block_hex', '')
            self.event(context, received_ns)
            return
        text = row['vendor_text']
        self.string('/camera/vendor_metadata', text, received_ns)
        context.update(fid=row['fid'], pts_us=row['pts_us'], exposure_us=row['exposure_us'])
        self.event(context, received_ns)
        samples = imu_rows(text)
        self.continuity.observe(row['session'], row['exposure_us'], samples)
        if not self.si_enabled:
            return
        if not samples:
            return
        if self.session != row['session']:
            self.offset_ns = row['first_payload_host_ns'] - max(t for t, _ in samples) * 1000
            self.session = row['session']
        for timestamp_us, axes in samples:
            message = self.imu_type()
            stamp_ns = self.offset_ns + timestamp_us * 1000
            if stamp_ns <= 0 or stamp_ns // 1_000_000_000 >= 2**31:
                raise ValueError('IMU timestamp cannot be represented by ROS Time')
            message.header.stamp.sec = stamp_ns // 1_000_000_000
            message.header.stamp.nanosec = stamp_ns % 1_000_000_000
            message.header.frame_id = 'camera_imu_frame'
            gyro, accel = si_axes(axes, self.gyro_scale, self.accel_scale)
            (message.angular_velocity.x, message.angular_velocity.y,
             message.angular_velocity.z) = gyro
            (message.linear_acceleration.x, message.linear_acceleration.y,
             message.linear_acceleration.z) = accel
            message.orientation_covariance[0] = -1.0
            # Receive times can repeat within one batch; header carries actual device intervals.
            self.writer.write('/camera/imu/data_raw', self.serialize(message), received_ns)
            self.messages['/camera/imu/data_raw'] += 1

    def status(self):
        """Return archive contents and the scale provenance needed by analysis."""
        return dict(path=self.path, si_enabled=self.si_enabled,
                    gyro_lsb_per_deg_s=self.gyro_scale, accel_lsb_per_g=self.accel_scale,
                    profile=self.profile,
                    scale_verified_in_camera_firmware=False,
                    messages=dict(self.messages),
                    continuity=self.continuity.status(),
                    timing='original sample intervals; examine events before Allan analysis')

    def close(self):
        """Finalize metadata.yaml and the current SQLite segment."""
        if self.writer is not None:
            self.writer.close()
            self.writer = None
