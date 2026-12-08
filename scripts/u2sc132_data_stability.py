#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Observe an existing U2SC132 ROS stream, or analyze its finalized audit bag."""

import argparse
from collections import Counter, OrderedDict
import hashlib
import json
import math
from pathlib import Path
import signal
import time

from u2sc132_ros_audit import Archive, HEADER, make_observer, save_json

PRIMARY = ('left', 'right', 'left_info', 'right_info')
IMU_TOPIC = '/camera/imu/data_raw'
INFO_TOPIC = '/camera/info_headers'
COUNTERS = (
    'rejected_frames_or_payloads', 'missing_vendor_frames', 'imu_gap_batches',
    'imu_duplicate_samples', 'usb_queue_overflows', 'usb_incomplete_frames',
    'overwritten_image_pairs', 'image_decode_failures', 'image_pool_exhausted',
    'telemetry_queue_overflow', 'metadata_dropped_frames', 'metadata_publish_errors',
    'overwritten_left_color_frames', 'v4l2_sequence_drops',
)


class Distribution:
    """Bound a histogram; keep exact extrema and mean even if it fills."""

    def __init__(self):
        self.histogram = Counter()
        self.count = self.total = self.overflow = 0
        self.minimum = self.maximum = None

    def add(self, value):
        self.count += 1
        self.total += value
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)
        key = round(value, 3)
        if key in self.histogram or len(self.histogram) < 4096:
            self.histogram[key] += 1
        else:
            self.overflow += 1

    def summary(self):
        result = dict(count=self.count, min=self.minimum, max=self.maximum,
                      mean=self.total / self.count if self.count else None,
                      histogram_overflow=self.overflow)
        for name, fraction in [('p50', .5), ('p95', .95), ('p99', .99)]:
            result[name] = None
            if self.count and not self.overflow:
                target, seen = math.ceil(self.count * fraction), 0
                for value, count in sorted(self.histogram.items()):
                    seen += count
                    if seen >= target:
                        result[name] = value
                        break
        return result


class Stream:
    """Keep timing anomalies separate from repeated measurement values."""

    def __init__(self, gap_ms, history_limit=4096):
        self.gap_ms, self.history_limit = gap_ms, history_limit
        self.counts = Counter()
        self.recent = OrderedDict()
        self.first = self.previous = self.high_water = None
        self.first_receive = self.last_receive = None
        self.previous_payload = None
        self.interval = Distribution()
        self.age = Distribution()

    def observe(self, stamp, payload, received=None):
        self.counts['messages'] += 1
        if stamp <= 0:
            self.counts['nonpositive_timestamp'] += 1
        if self.previous is not None:
            delta_ms = (stamp - self.previous) / 1e6
            self.interval.add(delta_ms)
            self.counts['adjacent_equal_timestamp'] += stamp == self.previous
            self.counts['timestamp_regressions'] += stamp < self.previous
            self.counts['below_previous_high_water'] += stamp < self.high_water
            self.counts['gap_over_threshold'] += delta_ms > self.gap_ms
            self.counts['gap_over_20ms'] += delta_ms > 20
            self.counts['same_adjacent_payload'] += payload == self.previous_payload
        if stamp in self.recent:
            self.counts['repeated_timestamp_in_window'] += 1
            key = 'repeated_record' if self.recent[stamp] == payload else 'same_time_conflict'
            self.counts[key] += 1
            self.recent.move_to_end(stamp)
        self.recent[stamp] = payload
        if len(self.recent) > self.history_limit:
            self.recent.popitem(last=False)
        if self.first is None:
            self.first = stamp
        self.previous, self.previous_payload = stamp, payload
        self.high_water = stamp if self.high_water is None else max(stamp, self.high_water)
        if received is not None:
            if self.first_receive is None:
                self.first_receive = received
            self.last_receive = received
            age_ms = (received - stamp) / 1e6
            self.age.add(age_ms)
            self.counts['header_over_100ms_in_future'] += age_ms < -100

    def summary(self):
        span = (self.last_receive - self.first_receive) if self.last_receive is not None else 0
        return dict(counts=dict(self.counts), interval_ms=self.interval.summary(),
                    receive_minus_header_ms=self.age.summary(), gap_threshold_ms=self.gap_ms,
                    receive_hz=(self.counts['messages'] - 1) * 1e9 / span if span > 0 else None,
                    first_stamp_ns=self.first, last_stamp_ns=self.previous,
                    repeated_timestamp_history_limit=self.history_limit)


class Analysis:
    """Analyze original order; never sort, repair, deduplicate, or interpolate data."""

    def __init__(self, image_fps=15, imu_gap_ms=5, pair_limit=4096):
        self.image_fps, self.imu_gap_ms, self.pair_limit = image_fps, imu_gap_ms, pair_limit
        self.streams = {}
        self.counts = Counter()
        self.pending = OrderedDict()
        self.pair_counts = Counter()
        self.diagnostic_first = self.diagnostic_last = None
        self.previous_fid = None
        self.examples = []

    def observe(self, name, stamp, payload, received=None):
        if name not in self.streams:
            gap_ms = self.imu_gap_ms if name in ('raw_imu', 'ros_imu') else 1500 / self.image_fps
            self.streams[name] = Stream(gap_ms)
        stream = self.streams[name]
        before = stream.counts.copy()
        interval_ms = (stamp - stream.previous) / 1e6 if stream.previous is not None else None
        stream.observe(stamp, payload, received)
        for key in ('timestamp_regressions', 'repeated_record', 'same_time_conflict',
                    'gap_over_threshold', 'nonpositive_timestamp'):
            if stream.counts[key] > before[key] and len(self.examples) < 30:
                self.examples.append(dict(stream=name, anomaly=key, stamp_ns=stamp,
                                          interval_ms=interval_ms))

    def pair(self, name, record):
        stamp = record['stamp_ns']
        group = self.pending.setdefault(stamp, {})
        if name in group:
            self.pair_counts['repeated_member'] += 1
        group[name] = record
        # Retain complete groups too: color/CameraInfo may arrive much later.
        if len(self.pending) > self.pair_limit:
            old_stamp, old_group = self.pending.popitem(last=False)
            self.finish_pair(old_stamp, old_group)

    def finish_pair(self, stamp, group, counters=None):
        counters = self.pair_counts if counters is None else counters
        active = [name for name in PRIMARY if name in self.streams]
        first = max((self.streams[name].first for name in active), default=stamp)
        last = min((self.streams[name].previous for name in active), default=stamp)
        boundary = stamp < first or stamp > last
        if 'left' in group and 'right' in group:
            counters['exact_left_right_groups'] += 1
        if len(active) < len(PRIMARY):
            counters['four_way_unchecked_groups'] += 1
        elif all(name in group for name in PRIMARY):
            counters['exact_four_way_groups'] += 1
        elif boundary:
            counters['boundary_partial_groups'] += 1
        else:
            counters['interior_partial_groups'] += 1
            for name in PRIMARY:
                if name not in group:
                    counters['missing_' + name] += 1
        for image, info in [('left', 'left_info'), ('right', 'right_info')]:
            if image in group and info in group:
                a, b = group[image], group[info]
                if any(a[key] != b[key] for key in ('width', 'height', 'frame_id')):
                    counters['image_info_shape_or_frame_mismatch'] += 1
        if 'color' in group:
            if 'left' in group:
                counters['color_matches_left'] += 1
            elif boundary:
                counters['boundary_color_without_left'] += 1
            else:
                counters['interior_color_without_left'] += 1

    def image(self, record):
        side = record['side']
        payload = tuple(record.get(key) for key in
                        ('frame_id', 'width', 'height', 'step', 'encoding', 'data_size',
                         'blake2b', 'crc32'))
        self.observe(side, record['stamp_ns'], payload, record['received_ns'])
        channels = {'mono8': 1, 'bgr8': 3, 'rgb8': 3}.get(record['encoding'])
        valid = record['width'] > 0 and record['height'] > 0
        valid &= record['data_size'] == record['step'] * record['height']
        valid &= channels is not None and record['step'] >= record['width'] * (channels or 0)
        self.counts['invalid_image_layout'] += not valid
        self.pair(side, record)

    def info(self, record):
        name = record['side'] + '_info'
        signature = json.dumps({k: v for k, v in record.items()
                                if k not in ('stamp_ns', 'received_ns', 'side')}, sort_keys=True)
        self.observe(name, record['stamp_ns'], signature, record['received_ns'])
        valid = (record['width'] > 0 and record['height'] > 0 and
                 all(math.isfinite(x) for key in ('k', 'd', 'r', 'p') for x in record[key]))
        self.counts['invalid_camera_info'] += not valid
        self.pair(name, record)

    def raw(self, text):
        self.counts['raw_batches'] += 1
        try:
            parts = [part.strip() for part in text.split('$') if part.strip()]
            match = HEADER.fullmatch(parts[0])
            if match is None:
                raise ValueError('invalid header')
            fid, exposure, seconds, micros = map(int, match.groups())
            rows = []
            for part in parts[1:]:
                fields = part.split(',')
                if len(fields) != 8:
                    raise ValueError('invalid IMU row')
                seconds_imu, micros_imu = fields[0].split('.')
                if len(micros_imu) != 6 or not seconds_imu.isdigit() or not micros_imu.isdigit():
                    raise ValueError('invalid IMU timestamp')
                values = tuple(int(x) for x in fields[1:])
                if any(not -32768 <= x <= 32767 for x in values[:6]):
                    raise ValueError('invalid IMU axes')
                rows.append(((int(seconds_imu) * 1000000 + int(micros_imu)) * 1000, values))
            if not rows:
                self.counts['empty_raw_imu_batches'] += 1
            if self.previous_fid is not None:
                self.counts['fid_missing'] += max(0, fid - self.previous_fid - 1)
                self.counts['fid_not_increasing'] += fid <= self.previous_fid
            self.previous_fid = fid
            self.counts['zero_exposure'] += exposure == 0
            self.observe('raw_image_pts', (seconds * 1000000 + micros) * 1000, (fid, exposure))
            for stamp, values in rows:
                self.observe('raw_imu', stamp, values)
                self.counts['raw_axis_at_int16_limit'] += any(
                    x in (-32768, 32767) for x in values[:6])
        except (ValueError, IndexError):
            self.counts['raw_parse_errors'] += 1

    def imu(self, message, received):
        axes = tuple(getattr(vector, axis)
                     for vector in (message.angular_velocity, message.linear_acceleration)
                     for axis in ('x', 'y', 'z'))
        values = axes + (message.orientation.x, message.orientation.y,
                         message.orientation.z, message.orientation.w)
        values += tuple(message.orientation_covariance)
        values += tuple(message.angular_velocity_covariance)
        values += tuple(message.linear_acceleration_covariance)
        self.counts['nonfinite_ros_imu'] += not all(math.isfinite(x) for x in values)
        self.counts['invalid_ros_stamp'] += not 0 <= message.header.stamp.nanosec < 1000000000
        self.observe('ros_imu', stamp_ns(message), (message.header.frame_id, values), received)

    def diagnostic(self, message):
        for status in message.status:
            values = {entry.key: entry.value for entry in status.values}
            if 'capture_backend' not in values:
                continue
            self.counts['diagnostic_messages'] += 1
            level = status.level[0] if isinstance(status.level, bytes) else status.level
            self.counts['diagnostic_error_messages'] += level >= 2
            if self.diagnostic_first is None:
                self.diagnostic_first = values
            self.diagnostic_last = values

    def summary(self):
        pairs = self.pair_counts.copy()
        for stamp, group in self.pending.items():
            self.finish_pair(stamp, group, pairs)
        changes = {}
        resets = []
        if self.diagnostic_first is not None:
            for key in COUNTERS:
                try:
                    first, last = int(self.diagnostic_first[key]), int(self.diagnostic_last[key])
                    changes[key] = dict(first=first, last=last, delta=last - first)
                    if last < first:
                        resets.append(key)
                except (KeyError, ValueError):
                    pass
        required = (*PRIMARY, 'color', 'raw_imu', 'ros_imu', 'raw_image_pts')
        missing = [name for name in required if name not in self.streams]
        return dict(streams={name: stream.summary() for name, stream in self.streams.items()},
                    counts=dict(self.counts), pairing=dict(pairs), examples=self.examples,
                    diagnostic_counters=changes, diagnostic_counter_resets=resets,
                    diagnostic_last=self.diagnostic_last,
                    missing_required_streams=missing,
                    limits=['Timestamp search covers 4096 recent messages in receive order.',
                            'Equal image hashes or IMU values alone do not prove frozen data.',
                            'Receive minus header includes clock offset and transport delay.',
                            'Missing data alone cannot locate faults in the source or receiver.',
                            'Physical synchronization, noise and calibration are not validated.'])


def stamp_ns(message):
    return message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec


def info_record(side, message, received):
    return dict(side=side, stamp_ns=stamp_ns(message), received_ns=received,
                frame_id=message.header.frame_id, width=message.width, height=message.height,
                distortion_model=message.distortion_model,
                k=list(message.k), d=list(message.d), r=list(message.r), p=list(message.p))


def make_stability_observer(archive, context=None):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo
    node = make_observer(archive, context)
    for side in ('left', 'right'):
        topic = '/cam0/camera_info' if side == 'left' else '/cam1/camera_info'
        node.create_subscription(CameraInfo, topic,
                                 lambda msg, side=side: archive.info(side, msg),
                                 qos_profile_sensor_data)
    return node


class StabilityArchive(Archive):
    """Reuse the audit bag format and add CameraInfo headers and stronger image hashes."""

    def __init__(self, output, analysis):
        super().__init__(output, 'icm45686-reset-defaults', driver_imu=True, resilient=True)
        import rosbag2_py
        self.analysis = analysis
        self.writer.create_topic(rosbag2_py.TopicMetadata(
            name=INFO_TOPIC, type='std_msgs/msg/String', serialization_format='cdr'))

    def image(self, side, message, received, steady):
        pixels = memoryview(message.data)
        record = dict(side=side, stamp_ns=stamp_ns(message), received_ns=received,
                      steady_ns=steady,
                      frame_id=message.header.frame_id, width=message.width, height=message.height,
                      step=message.step, encoding=message.encoding, data_size=len(message.data),
                      blake2b=hashlib.blake2b(pixels, digest_size=16).hexdigest())
        self.images[side].observe(record['stamp_ns'], steady, record['blake2b'])
        self.analysis.image(record)
        self.text('/camera/image_headers', json.dumps(record, separators=(',', ':')), received)

    def raw(self, text, received, steady):
        super().raw(text, received, steady)
        self.analysis.raw(text)

    def online_imu(self, message, received, steady):
        super().online_imu(message, received, steady)
        self.analysis.imu(message, received)

    def diagnostic(self, message, received):
        super().diagnostic(message, received)
        self.analysis.diagnostic(message)

    def info(self, side, message):
        received = time.time_ns()
        record = info_record(side, message, received)
        self.analysis.info(record)
        self.text(INFO_TOPIC, json.dumps(record, separators=(',', ':')), received)


def write_report(output, analysis, state):
    summary = dict(**state, **analysis.summary())
    save_json(output / 'summary.json', summary)
    lines = ['# 相机数据稳定性报告', '',
             f"结束状态：{state.get('state', 'offline')}；原因：{state.get('reason', 'bag analysis')}", '',
             '| 数据流 | 数量 | 接收 Hz | 时间倒退 | 重复记录 | 同时间冲突 | 超阈值间隔 | 间隔 P50 / 最大 ms |',
             '| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |']
    for name, stream in summary['streams'].items():
        counts, interval = stream['counts'], stream['interval_ms']
        rate = stream['receive_hz']
        rate = f'{rate:.3f}' if rate is not None else '—'
        lines.append(f"| {name} | {counts['messages']} | {rate} | "
                     f"{counts.get('timestamp_regressions', 0)} | "
                     f"{counts.get('repeated_record', 0)} | "
                     f"{counts.get('same_time_conflict', 0)} | "
                     f"{counts.get('gap_over_threshold', 0)} | "
                     f"{interval['p50']} / {interval['max']} |")
    lines.extend(['', 'IMU 默认间隔阈值为 5 ms；图像阈值为配置帧周期的 1.5 倍。', '',
                  '配对与数据检查：', '', '```json',
                  json.dumps(dict(pairing=summary['pairing'], counts=summary['counts'],
                                  missing_required_streams=summary['missing_required_streams']),
                             indent=2),
                  '```', '', 'ROS 图像/IMU header 相对接收墙钟（接收减 header，负值表示 header 在未来）：', ''])
    for name, stream in summary['streams'].items():
        if stream['receive_minus_header_ms']['count']:
            lines.append(f"- {name}: {json.dumps(stream['receive_minus_header_ms'])}")
    lines.extend(['', '驱动诊断计数（首末值和本窗口增量，首末诊断不覆盖采集边界）：', '',
                  '```json', json.dumps(summary['diagnostic_counters'], indent=2), '```', '',
                  '相同画面哈希、相同 IMU 数值只作观察；静态场景可能重复。',
                  '缺口来源、物理同步、噪声和标定未由本报告确认。原文与实际 ROS IMU 保存在 bag 中，图像只存头和哈希。'])
    (output / 'report.md').write_text('\n'.join(lines) + '\n')
    return summary


def capture(args):
    """Subscribe only; own neither the camera process nor its hardware lifecycle."""
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import shutil
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    analysis = Analysis(args.image_fps, args.imu_gap_ms)
    archive = node = None
    started = time.monotonic()
    state = dict(state='running', reason='duration reached', domain_id=args.domain_id,
                 camera_process_owned=False, duration_requested_sec=args.duration_sec,
                 started_wall_ns=time.time_ns(), image_fps=args.image_fps,
                 imu_gap_ms=args.imu_gap_ms)
    stopped = False

    def stop(_number, _frame):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f'输出目录：{output}', flush=True)
    rclpy.init(domain_id=args.domain_id, signal_handler_options=SignalHandlerOptions.NO)
    try:
        archive = StabilityArchive(output, analysis)
        node = make_stability_observer(archive)
        previous = started
        while time.monotonic() - started < args.duration_sec and not stopped:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            diagnostic = archive.diagnostics
            if (diagnostic.get('usb_reconnect_suppressed') == 'true' or
                    diagnostic.get('capture_connected') == 'false' or
                    diagnostic.get('fusion_faulted') == 'true' or
                    diagnostic.get('left_color_faulted') == 'true'):
                raise RuntimeError('driver capture/USB/fusion fault; no camera restart attempted')
            arrivals = [archive.last_raw, archive.last_online_imu]
            arrivals.extend(image.received for image in archive.images.values())
            if now - started > 10 and any(
                    t is None or time.monotonic_ns() - t > 5000000000 for t in arrivals):
                raise RuntimeError('required metadata/IMU/image stream idle for 5 seconds')
            if now - started > 10 and any(name not in analysis.streams for name in PRIMARY):
                raise RuntimeError('required image/CameraInfo stream not received')
            if now - previous >= 10:
                if shutil.disk_usage(output).free < args.reserve_gib * 1024**3:
                    raise RuntimeError('free disk space reached reserve')
                state['elapsed_sec'] = now - started
                topics = ('/cam0/image_raw', '/cam1/image_raw', '/cam0/image_color',
                          '/cam0/camera_info', '/cam1/camera_info', IMU_TOPIC,
                          '/camera/vendor_metadata', '/camera/diagnostics')
                state['publisher_counts'] = {
                    topic: node.count_publishers(topic) for topic in topics}
                summary = write_report(output, analysis, state)
                with (output / 'progress.jsonl').open('a') as log:
                    log.write(json.dumps(summary) + '\n')
                print(f"{now - started:.0f}s: " + ', '.join(
                    f"{name}={stream.counts['messages']}"
                    for name, stream in analysis.streams.items()), flush=True)
                previous = now
        state['state'] = 'stopped' if stopped else 'completed'
        if stopped:
            state['reason'] = 'signal; observer stopped, camera terminal retains ownership'
    except Exception as error:
        state.update(state='failed', reason=str(error))
    finally:
        if archive is not None:
            archive.close()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
        state['elapsed_sec'] = time.monotonic() - started
        write_report(output, analysis, state)
        print(f"{state['state']}: {state['reason']}；报告：{output / 'report.md'}", flush=True)
    return int(state['state'] == 'failed')


def analyze(args):
    """Read finalized audit bags offline, without ROS discovery or hardware access."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    analysis = Analysis(args.image_fps, args.imu_gap_ms)
    counts = Counter()
    while reader.has_next():
        topic, data, received = reader.read_next()
        counts[topic] += 1
        message = deserialize_message(data, types[topic])
        if topic == '/camera/vendor_metadata':
            analysis.raw(message.data)
        elif topic == IMU_TOPIC:
            analysis.imu(message, received)
        elif topic == '/camera/image_headers':
            analysis.image(json.loads(message.data))
        elif topic == INFO_TOPIC:
            analysis.info(json.loads(message.data))
        elif topic == '/camera/diagnostics':
            analysis.diagnostic(message)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    state = dict(state='offline', reason='finalized bag analyzed',
                 source_bag=str(args.bag), bag_actual_counts=dict(counts))
    write_report(args.output_dir, analysis, state)
    print(args.output_dir / 'report.md')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('capture', 'analyze'):
        sub = commands.add_parser(command)
        sub.add_argument('--output-dir', type=Path, required=True,
                         help='New directory; never overwritten')
        sub.add_argument('--image-fps', type=float, default=15)
        sub.add_argument('--imu-gap-ms', type=float, default=5)
        if command == 'capture':
            sub.add_argument('--domain-id', type=int, required=True,
                             help='Existing camera test domain')
            sub.add_argument('--duration-sec', type=float, default=300)
            sub.add_argument('--reserve-gib', type=float, default=2)
        else:
            sub.add_argument('--bag', type=Path, required=True,
                             help='Finalized audit imu_bag directory')
    args = parser.parse_args()
    numeric = [args.image_fps, args.imu_gap_ms]
    if args.command == 'capture':
        numeric.extend([args.duration_sec, args.reserve_gib])
        if not 0 <= args.domain_id <= 232:
            parser.error('domain-id must be in 0..232')
    if not all(math.isfinite(value) and value > 0 for value in numeric):
        parser.error('duration, rates, thresholds and disk reserve must be finite and positive')
    return capture(args) if args.command == 'capture' else analyze(args)


if __name__ == '__main__':
    raise SystemExit(main())
