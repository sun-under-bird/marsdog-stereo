#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Record received IMU and three image-header streams without saving image pixels."""

import argparse
from collections import Counter
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import pwd
import re
import shutil
import signal
import subprocess
import time
from zoneinfo import ZoneInfo
import zlib

from u2sc132_bag import imu_rows, si_axes

HEADER = re.compile(r'FID-(\d+) expTime-(\d+) PTS-(\d+)\.(\d{6})')
PACKAGE = Path(__file__).resolve().parents[1]


def save_json(path, value):
    """Replace our own status atomically so progress readers never see partial JSON."""
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2, default=os.fspath) + '\n')
    temporary.replace(path)


class ImuTiming:
    """Count all received anomalies without modifying or resampling their timestamps."""

    def __init__(self):
        """Bound the interval histogram and keep just the current candidate run."""
        self.counts = Counter()
        self.intervals = Counter()
        self.previous = None
        self.run_start = None
        self.longest_us = 0

    def observe(self, timestamps, exposure):
        """Exclude zero-exposure batches from candidates while still counting them."""
        for stamp in timestamps:
            self.counts['samples'] += 1
            delta = stamp - self.previous if self.previous is not None else None
            if delta is not None:
                key = str(delta)
                if key not in self.intervals and len(self.intervals) >= 1024:
                    key = 'other'
                self.intervals[key] += 1
                self.counts['duplicate'] += delta == 0
                self.counts['regression'] += delta < 0
                self.counts['gap_over_20ms'] += delta > 20000
            if not exposure or stamp <= 0:
                self.run_start = None
            elif self.run_start is None or delta is None or not 0 < delta <= 5000:
                self.run_start = stamp
            else:
                self.longest_us = max(self.longest_us, stamp - self.run_start)
            self.previous = stamp


class ImageTiming:
    """Track receive counts and header order independently of each other."""

    def __init__(self):
        """Initialize bounded per-stream state."""
        self.counts = Counter()
        self.previous = None
        self.crc = None
        self.received = None

    def observe(self, stamp, received, crc):
        """Keep static-scene checksum repeats as observations, not a freeze verdict."""
        self.counts['frames'] += 1
        if self.previous is not None:
            self.counts['duplicate'] += stamp == self.previous
            self.counts['regression'] += stamp < self.previous
        if self.crc is not None:
            self.counts['same_crc'] += crc == self.crc
        self.previous, self.received, self.crc = stamp, received, crc


class Archive:
    """Write forensic SI copies to files only; never publish them to a live graph."""

    def __init__(self, output, profile, driver_imu=False, resilient=False):
        """Open a segmented bag with explicit device-time and unit provenance."""
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
        self.serialize, self.Imu, self.String = serialize_message, Imu, String
        self.profile = profile
        self.driver_imu = driver_imu
        if driver_imu and profile == 'raw':
            raise ValueError('driver IMU requires an explicit conversion profile')
        self.counts = Counter()
        self.messages = Counter()
        self.imu = ImuTiming()
        self.driver_imu_timing = ImuTiming()
        self.images = {name: ImageTiming() for name in ['left', 'right', 'color']}
        self.camera_timing = ImageTiming()
        self.previous_fid = None
        self.last_raw = None
        self.last_online_imu = None
        self.diagnostics = {}
        self.writer = rosbag2_py.SequentialWriter()
        self.options = rosbag2_py.StorageOptions(uri=str(output / 'imu_bag'), storage_id='sqlite3')
        self.options.max_bagfile_duration = 3600  # Humble uses seconds here.
        self.options.max_bagfile_size = 512 * 1024 * 1024
        self.options.max_cache_size = 16 * 1024 * 1024
        if resilient:
            config = output / 'sqlite_storage.yaml'
            config.write_text('write:\n  pragmas: [busy_timeout=5000]\n')
            self.options.storage_preset_profile = 'resilient'
            self.options.storage_config_uri = str(config)
        self.writer.open(self.options, rosbag2_py.ConverterOptions('cdr', 'cdr'))
        topics = [('/camera/vendor_metadata', 'std_msgs/msg/String'),
                  ('/camera/capture_events', 'std_msgs/msg/String'),
                  ('/camera/image_headers', 'std_msgs/msg/String'),
                  ('/camera/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray')]
        if profile != 'raw':
            topics.append(('/camera/imu/data_raw', 'sensor_msgs/msg/Imu'))
        for topic, message_type in topics:
            self.writer.create_topic(rosbag2_py.TopicMetadata(
                name=topic, type=message_type, serialization_format='cdr'))
        self.event(dict(kind='recording_config', imu_profile=profile,
                        gyro_lsb_per_deg_s=8.2 if profile != 'raw' else None,
                        accel_lsb_per_g=1024 if profile != 'raw' else None,
                        scale_verified_in_camera_firmware=False,
                        imu_header_clock=('unchanged_driver_mapping' if driver_imu else
                                          'original_device_time'),
                        image_header_clock='unchanged_driver_mapping',
                        bag_clock='observer_wall_clock_receive_time',
                        image_pixels_recorded=False, driver_si_enabled=driver_imu,
                        sqlite_storage_profile='resilient' if resilient else 'none',
                        timing_aligned_for_fusion=False), time.time_ns())

    def write(self, topic, message, received):
        """Serialize only the small records explicitly registered in this archive."""
        self.writer.write(topic, self.serialize(message), received)
        self.messages[topic] += 1

    def text(self, topic, value, received):
        """Keep manufacturer text exact; JSON is used only for our own records."""
        message = self.String()
        message.data = value
        self.write(topic, message, received)

    def event(self, value, received):
        """Store conversion provenance, batch context and stop/failure reasons."""
        self.text('/camera/capture_events', json.dumps(value, separators=(',', ':')), received)

    def raw(self, text, received, steady):
        """Preserve rejected batches and bad timestamps rather than filtering them."""
        self.text('/camera/vendor_metadata', text, received)
        self.counts['raw_batches'] += 1
        self.last_raw = steady
        try:
            header = text.split('$')[1].strip()
            match = HEADER.fullmatch(header)
            if not match:
                raise ValueError('invalid vendor header')
            fid, exposure, seconds, micros = map(int, match.groups())
            pts = seconds * 1000000 + micros
            samples = imu_rows(text)
        except (ValueError, IndexError) as error:
            self.counts['parse_error'] += 1
            self.event(dict(kind='parse_error', message=str(error)), received)
            return
        if self.previous_fid is not None:
            self.counts['missing_fids'] += max(0, fid - self.previous_fid - 1)
            self.counts['fid_not_increasing'] += fid <= self.previous_fid
        self.previous_fid = fid
        self.counts['zero_exposure'] += exposure == 0
        self.camera_timing.observe(pts * 1000, steady, None)
        self.imu.observe([stamp for stamp, _ in samples], exposure)
        self.event(dict(kind='batch_context', fid=fid, exposure=exposure, camera_us=pts,
                        samples=len(samples), received_ns=received, steady_ns=steady), received)
        if self.profile == 'raw' or self.driver_imu:
            return
        for stamp, axes in samples:
            if not 0 <= stamp // 1000000 < 2**31:
                self.counts['unrepresentable_imu_time'] += 1
                continue
            message = self.Imu()
            message.header.stamp.sec = stamp // 1000000
            message.header.stamp.nanosec = stamp % 1000000 * 1000
            message.header.frame_id = 'camera_imu_frame'
            gyro, accel = si_axes(axes, 8.2, 1024)
            (message.angular_velocity.x, message.angular_velocity.y,
             message.angular_velocity.z) = gyro
            (message.linear_acceleration.x, message.linear_acceleration.y,
             message.linear_acceleration.z) = accel
            message.orientation_covariance[0] = -1.0
            self.write('/camera/imu/data_raw', message, received)
            self.counts['si_samples'] += 1

    def online_imu(self, message, received, steady):
        """Archive actual driver messages without adding a second SI conversion."""
        if not self.driver_imu:
            raise RuntimeError('online IMU recording was not selected')
        self.write('/camera/imu/data_raw', message, received)
        self.counts['si_samples'] += 1
        self.last_online_imu = steady
        stamp = message.header.stamp.sec * 1000000 + message.header.stamp.nanosec // 1000
        self.driver_imu_timing.observe([stamp], 1)

    def image(self, side, message, received, steady):
        """Read pixels for CRC32 but never serialize or save their payload."""
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        crc = zlib.crc32(memoryview(message.data))
        self.images[side].observe(stamp, steady, crc)
        record = dict(side=side, stamp_ns=stamp, received_ns=received, steady_ns=steady,
                      frame_id=message.header.frame_id, width=message.width, height=message.height,
                      step=message.step, encoding=message.encoding, data_size=len(message.data),
                      crc32=crc)
        self.text('/camera/image_headers', json.dumps(record, separators=(',', ':')), received)

    def diagnostic(self, message, received):
        """Retain original diagnostic messages and latest counters for the watchdog."""
        self.write('/camera/diagnostics', message, received)
        for status in message.status:
            self.diagnostics = {value.key: value.value for value in status.values}

    def status(self):
        """Report observed continuity as a candidate, not a calibration pass."""
        return dict(counts=dict(self.counts), bag_write_attempts=dict(self.messages),
                    imu=dict(self.imu.counts),
                    imu_intervals_us=dict(self.imu.intervals),
                    longest_candidate_seconds=self.imu.longest_us / 1000000,
                    camera_timestamps=dict(self.camera_timing.counts),
                    images={name: dict(value.counts) for name, value in self.images.items()},
                    diagnostics=self.diagnostics, image_pixels_recorded=False,
                    driver_si_enabled=self.driver_imu,
                    driver_imu=dict(self.driver_imu_timing.counts),
                    driver_imu_intervals_us=dict(self.driver_imu_timing.intervals),
                    allan_suitability='not validated: inspect continuity, stationarity and scales')

    def close(self):
        """Flush both cache buffers and finalize metadata.yaml."""
        if self.writer is not None:
            self.writer.close()
            self.writer = None


def make_observer(archive, context=None):
    """Create subscriptions only; callers may inject a test ROS context."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from diagnostic_msgs.msg import DiagnosticArray
    from sensor_msgs.msg import Image, Imu
    from std_msgs.msg import String
    node = rclpy.create_node('u2sc132_archive_observer', context=context)
    raw_qos = QoSProfile(depth=512, reliability=ReliabilityPolicy.BEST_EFFORT)
    image_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(
        String, '/camera/vendor_metadata',
        lambda msg: archive.raw(msg.data, time.time_ns(), time.monotonic_ns()), raw_qos)
    if archive.driver_imu:
        node.create_subscription(
            Imu, '/camera/imu/data_raw',
            lambda msg: archive.online_imu(msg, time.time_ns(), time.monotonic_ns()), raw_qos)
    for side, topic in [('left', '/cam0/image_raw'), ('right', '/cam1/image_raw'),
                        ('color', '/cam0/image_color')]:
        node.create_subscription(Image, topic,
                                 lambda msg, side=side: archive.image(
                                     side, msg, time.time_ns(), time.monotonic_ns()), image_qos)
    node.create_subscription(DiagnosticArray, '/camera/diagnostics',
                             lambda msg: archive.diagnostic(msg, time.time_ns()), raw_qos)
    return node


def camera_command(binary, args):
    """Preserve defaults; online SI and gap continuation require explicit options."""
    driver_imu = getattr(args, 'driver_imu', False)
    params = dict(capture_backend='u2sc132_usb', pixel_format='YUYV',
                  image_width=getattr(args, 'image_width', 2560),
                  image_height=getattr(args, 'image_height', 960),
                  framerate=getattr(args, 'framerate', 30),
                  publish_framerate=0, image_qos_depth=2,
                  usb_serial=args.serial, usb_transfer_count=16, usb_queue_capacity=1024,
                  usb_stop_on_error=True, apply_camera_controls=False,
                  usb_require_usb3=getattr(args, 'require_usb3', False),
                  usb_trace_lifecycle=True, usb_startup_timeout_ms=15000,
                  usb_clock_sync=getattr(args, 'clock_sync', False),
                  software_auto_exposure=False, swap_left_right=False, enable_imu=driver_imu,
                  left_frame_id='cam0', right_frame_id='cam1',
                  publish_vendor_metadata=True, publish_left_color=True, left_color_framerate=15)
    if driver_imu:
        params.update(gyro_lsb_per_deg_s=8.2, accel_lsb_per_g=1024.0, imu_qos_depth=256,
                      stop_on_imu_gap=not getattr(args, 'continue_on_imu_gap', False))
    command = [str(binary), '--ros-args', '-r', '__node:=u2sc132_audit_camera',
               '-r', '~/vendor_metadata:=/camera/vendor_metadata',
               '-r', '~/diagnostics:=/camera/diagnostics']
    if driver_imu:
        command.extend(['-r', '~/imu:=/camera/imu/data_raw'])
    for name, value in params.items():
        text = str(value).lower() if isinstance(value, bool) else str(value)
        command.extend(['-p', f'{name}:={text}'])
    return command


def process_usage(pid):
    """Keep CPU ticks and kernel RSS high water for later interval analysis."""
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    memory = {}
    for line in Path(f'/proc/{pid}/status').read_text().splitlines():
        if line.startswith(('VmRSS:', 'VmHWM:')):
            memory[line.split(':')[0]] = int(line.split()[1])
    return dict(pid=pid, cpu_ticks=int(fields[11]) + int(fields[12]),
                ticks_per_second=os.sysconf('SC_CLK_TCK'), memory_kib=memory)


def run(args):
    """Observe one bounded camera session as the normal user, without restarting it."""
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.signals import SignalHandlerOptions
    output = Path(args.output_dir)
    archive = Archive(output, args.imu_profile, driver_imu=getattr(args, 'driver_imu', False),
                      resilient=getattr(args, 'storage_resilient', False))
    node = process = None
    state, reason = 'completed', 'duration reached'
    stop_requested = False
    started = time.monotonic()
    previous_counts = Counter()
    previous_report = started

    def stop(_number, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.init(domain_id=args.domain_id, signal_handler_options=SignalHandlerOptions.NO)
        node = make_observer(archive)
        binary = Path(get_package_prefix('stereo_v4l2_camera')) / 'lib/stereo_v4l2_camera'
        with (output / 'camera.log').open('w') as log:
            process = subprocess.Popen(camera_command(binary / 'stereo_v4l2_direct_node', args),
                                       stdout=log, stderr=subprocess.STDOUT)
        while time.monotonic() - started < args.hours * 3600:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if stop_requested or (output / 'stop_requested.json').exists():
                state, reason = 'stopped', 'signal or supervisor stop'
                if (output / 'stop_requested.json').exists():
                    requested = json.loads((output / 'stop_requested.json').read_text())
                    if requested.get('errors'):
                        state, reason = 'failed', 'supervisor: ' + '; '.join(requested['errors'])
                break
            diagnostics = archive.diagnostics
            if (process.poll() is not None or
                    diagnostics.get('usb_reconnect_suppressed') == 'true' or
                    diagnostics.get('left_color_faulted') == 'true' or
                    int(diagnostics.get('usb_queue_overflows', '0')) or
                    int(diagnostics.get('telemetry_queue_overflow', '0'))):
                raise RuntimeError('camera process, USB queue or color pipeline failed')
            if now - started > 8:
                arrivals = [archive.last_raw]
                arrivals.extend(image.received for image in archive.images.values())
                if archive.driver_imu:
                    arrivals.append(archive.last_online_imu)
                missing = any(value is None for value in arrivals)
                if ((missing and now - started > 20) or
                        (not missing and any(time.monotonic_ns() - value > 5000000000
                                             for value in arrivals))):
                    raise RuntimeError('metadata or image topic idle for five seconds; no retry')
            if now - previous_report >= 10:
                free = shutil.disk_usage(output).free
                if free < args.reserve_gib * 1024**3:
                    state, reason = 'disk_limit', 'free space reached configured reserve'
                    break
                counts = Counter({name: image.counts['frames']
                                  for name, image in archive.images.items()})
                counts.update(imu=archive.counts['si_samples'], raw=archive.counts['raw_batches'])
                report = dict(state='running', elapsed_seconds=now - started, free_bytes=free,
                              wall_ns=time.time_ns(), camera_process=process_usage(process.pid),
                              recorder_process=process_usage(os.getpid()),
                              receive_fps={name: (counts[name] - previous_counts[name]) /
                                           (now - previous_report) for name in counts},
                              **archive.status())
                save_json(output / 'status.json', report)
                with (output / 'progress.log').open('a') as log:
                    log.write(json.dumps(report) + '\n')
                previous_report, previous_counts = now, counts
    except Exception as error:
        state, reason = 'failed', str(error)
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                state, reason = 'failed', 'camera shutdown exceeded ten seconds'
        if node is not None:
            # Drain already received callbacks after the producer stops.
            try:
                until = time.monotonic() + 0.3
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.01)
            except Exception as error:
                state, reason = 'failed', 'callback drain: ' + str(error)
        try:
            archive.event(dict(kind='capture_stop', state=state, reason=reason), time.time_ns())
            archive.close()
        except Exception as error:
            state, reason = 'failed', 'bag finalization: ' + str(error)
        result = dict(state=state, reason=reason, elapsed_seconds=time.monotonic() - started,
                      camera_returncode=process.returncode if process else None,
                      **archive.status())
        save_json(output / 'summary.json', result)
        save_json(output / 'status.json', result)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if state in ('completed', 'stopped', 'disk_limit') else 1


def device_state(serial):
    """Inspect only selected sysfs identity and existing device users."""
    selected = []
    for usb in Path('/sys/bus/usb/devices').iterdir():
        try:
            values = {key: (usb / key).read_text().strip() for key in
                      ['idVendor', 'idProduct', 'serial', 'busnum', 'devnum', 'speed']}
            if values['idVendor'] != '414c' or values['idProduct'] not in ('6572', '6573'):
                continue
            if values['serial'] != serial:
                continue
            nodes = [f"/dev/bus/usb/{int(values['busnum']):03d}/{int(values['devnum']):03d}"]
            for video in Path('/sys/class/video4linux').glob('video*'):
                if str((video / 'device').resolve()).startswith(str(usb.resolve()) + '/'):
                    nodes.append('/dev/' + video.name)
            selected.append(dict(identity=values, nodes=nodes, sysfs=str(usb)))
        except (FileNotFoundError, NotADirectoryError):
            continue
    if len(selected) != 1:
        raise RuntimeError('manually connect one selected camera; identity ambiguous/absent')
    result = selected[0]
    busy = subprocess.run(['fuser', *result['nodes']], capture_output=True, text=True)
    if busy.returncode != 1:
        raise RuntimeError('camera occupied/occupancy check failed: ' + busy.stdout + busy.stderr)
    return result


def usb_link_state(before):
    """Read cached identity only; no open, claim, reset or driver binding operations."""
    path = Path(before['sysfs'])
    current = {key: (path / key).read_text().strip() for key in before['identity']}
    if current != before['identity']:
        raise RuntimeError('USB identity/speed changed; stop without reopening')
    return current


def forwarded(args, mode):
    """Pass options as structured argv rather than shell-interpolated command text."""
    command = [mode, '--output-dir', str(args.output_dir), '--hours', str(args.hours),
               '--setup', str(args.setup), '--owner', args.owner, '--serial', args.serial,
               '--imu-profile', args.imu_profile, '--reserve-gib', str(args.reserve_gib),
               '--domain-id', str(args.domain_id), '--vmware-safe']
    for name, default in [('image_width', 2560), ('image_height', 960), ('framerate', 30)]:
        command.extend(['--' + name.replace('_', '-'), str(getattr(args, name, default))])
    for name in ['driver_imu', 'continue_on_imu_gap', 'require_usb3', 'storage_resilient',
                 'clock_sync']:
        if getattr(args, name, False):
            command.append('--' + name.replace('_', '-'))
    return command


def host(args):
    """Read kernel logs as root while all ROS and bag writing run as the user."""
    output = Path(args.output_dir)
    child = None
    errors = []
    interrupted = False

    def stop(_number, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        before = device_state(args.serial)
        if args.require_usb3 and float(before['identity']['speed']) < 5000:
            raise RuntimeError('USB3 is required; stop before opening the camera')
        save_json(output / 'device_before.json', before)
        first = subprocess.check_output(
            ['journalctl', '-k', '-n', '1', '-o', 'json', '--no-pager'], text=True)
        cursor = json.loads(first.splitlines()[-1])['__CURSOR']
        command = ['/usr/sbin/runuser', '-u', args.owner, '--',
                   '/bin/bash', '--noprofile', '--norc', '-c',
                   'source "$1"; source "$2"; shift 2; exec "$@"', 'camera-ros-audit',
                   '/opt/ros/humble/setup.bash', str(args.setup), '/usr/bin/python3',
                   str(Path(__file__).resolve()), *forwarded(args, 'run')]
        env = dict(os.environ, RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='1',
                   ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(output / 'ros_log'),
                   FASTRTPS_DEFAULT_PROFILES_FILE=str(PACKAGE / 'config/fastdds_camera_local.xml'))
        pattern = re.compile(
            r'TRB DMA|not part of current TD|USB disconnect|Failed to reset|'
            r'uvcvideo:.*(?:fail|error|timeout)|UVC control.*-110|'
            r'reset (?:SuperSpeed|high-speed).*USB|device descriptor.*error', re.I)
        with (output / 'kernel.jsonl').open('w') as log, \
                (output / 'usb_link.jsonl').open('w') as link_log, \
                (output / 'recorder.log').open('w') as recorder_log:
            link_log.write(json.dumps(dict(wall_ns=time.time_ns(),
                                           identity=usb_link_state(before))) + '\n')
            link_log.flush()
            ready = dict(wall_ns=time.time_ns(), identity=before['identity'])
            save_json(output / 'usb_guard_ready.json', ready)
            child = subprocess.Popen(command, env=env, stdout=recorder_log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
            finished_at = None
            while True:
                text = subprocess.check_output(
                    ['journalctl', '-k', '--after-cursor', cursor, '-o', 'json', '--no-pager'],
                    text=True)
                for line in text.splitlines():
                    row = json.loads(line)
                    cursor = row['__CURSOR']
                    log.write(json.dumps(row) + '\n')
                    if pattern.search(row.get('MESSAGE', '')):
                        errors.append(row['MESSAGE'])
                log.flush()
                try:
                    link_log.write(json.dumps(dict(wall_ns=time.time_ns(),
                                                   identity=usb_link_state(before))) + '\n')
                    link_log.flush()
                except (OSError, RuntimeError) as error:
                    if str(error) not in errors:
                        errors.append(str(error))
                if errors or interrupted:
                    save_json(output / 'stop_requested.json',
                              dict(errors=errors, signal=interrupted))
                if child.poll() is not None:
                    if finished_at is None:
                        finished_at = time.monotonic()
                        if child.returncode:
                            errors.append('recorder exited with code ' + str(child.returncode))
                            try:
                                os.killpg(child.pid, signal.SIGINT)
                            except ProcessLookupError:
                                pass
                    if time.monotonic() - finished_at >= 30:
                        break
                time.sleep(0.5)
    except Exception as error:
        errors.append(str(error))
        save_json(output / 'stop_requested.json', dict(errors=errors))
        if child is not None and child.poll() is None:
            child.wait(timeout=25)
    finally:
        save_json(output / 'supervisor.json',
                  dict(errors=errors, returncode=child.returncode if child else None,
                       host_vmware_logs='not collected'))
        if not (output / 'summary.json').exists():
            save_json(output / 'status.json', dict(state='failed', errors=errors))
        elif errors:
            result = json.loads((output / 'summary.json').read_text())
            result.update(capture_state_before_supervision=result['state'], state='failed',
                          supervisor_errors=errors)
            save_json(output / 'summary.json', result)
            save_json(output / 'status.json', result)
        try:
            save_json(output / 'device_after.json', device_state(args.serial))
        except Exception as error:
            save_json(output / 'device_after.json', dict(error=str(error)))
    return 1 if errors or child is None else child.returncode


def start(args):
    """Create a background service but never open/retry hardware during compilation."""
    from ament_index_python.packages import get_package_prefix
    if os.getuid() == 0:
        raise RuntimeError('run start as the normal user; sudo is used only for the supervisor')
    prefix = Path(get_package_prefix('stereo_v4l2_camera'))
    if not args.setup:
        args.setup = next((path for path in [prefix / 'setup.bash', prefix.parent / 'setup.bash']
                           if path.exists()), None)
    if not args.setup or not Path(args.setup).is_file():
        raise RuntimeError('source the current camera install/setup.bash first')
    args.setup = Path(args.setup).resolve()
    launch = prefix / 'share/stereo_v4l2_camera/launch/usb.launch.py'
    if 'publish_left_color' not in launch.read_text():
        raise RuntimeError('selected overlay does not include left-color support')
    before = device_state(args.serial)
    if args.require_usb3 and float(before['identity']['speed']) < 5000:
        raise RuntimeError('USB3 is required; no camera stream started')
    now = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    if args.output_dir:
        args.output_dir = Path(args.output_dir).resolve()
    else:
        args.output_dir = PACKAGE / 'out/camera-ros-audit' / now
    args.output_dir.mkdir(parents=True, exist_ok=False)
    if shutil.disk_usage(args.output_dir).free < (args.reserve_gib + 1) * 1024**3:
        raise RuntimeError('insufficient free disk space above the configured reserve')
    args.owner = pwd.getpwuid(os.getuid()).pw_name
    unit = 'u2sc132-ros-audit-' + now.replace('_', '-')
    save_json(args.output_dir / 'launch.json', dict(unit=unit, args=vars(args)))
    files = [prefix / 'lib/stereo_v4l2_camera/stereo_v4l2_direct_node',
             prefix / 'lib/libstereo_v4l2_camera_component.so', Path(__file__).resolve(),
             PACKAGE / 'scripts/u2sc132_bag.py', PACKAGE / 'config/fastdds_camera_local.xml']
    save_json(args.output_dir / 'provenance.json', dict(
        device=before, driver_command=camera_command(files[0], args),
        files={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in files},
        image_pixels_recorded=False, driver_si_enabled=args.driver_imu))
    save_json(args.output_dir / 'status.json', dict(state='starting'))
    (args.output_dir / 'progress.log').touch()
    command = ['sudo', 'systemd-run', '--unit=' + unit, '--collect', '--property=Type=exec',
               '--property=KillSignal=SIGINT', '--property=TimeoutStopSec=30',
               '--property=RuntimeMaxSec=' + str(round(args.hours * 3600) + 90),
               '/usr/bin/systemd-inhibit', '--what=sleep:idle', '--mode=block',
               '--why=U2SC132 IMU and ROS topic audit', '/usr/bin/python3',
               str(Path(__file__).resolve()), *forwarded(args, 'host')]
    subprocess.run(command, check=True)
    print('输出目录：', args.output_dir)
    print('查看进度：tail -f', args.output_dir / 'progress.log')
    print('停止采集：sudo systemctl stop', unit)
    print('查看状态：systemctl status', unit, '--no-pager')
    return 0


def main():
    """Parse explicit manual start/run modes; importing never opens hardware or ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['start', 'host', 'run'])
    parser.add_argument('--hours', type=float, default=8)
    parser.add_argument('--output-dir')
    parser.add_argument('--setup')
    parser.add_argument('--owner')
    parser.add_argument('--serial', default='00.00.01')
    parser.add_argument('--domain-id', type=int, default=219)
    parser.add_argument('--reserve-gib', type=float, default=10)
    parser.add_argument('--image-width', type=int, default=2560)
    parser.add_argument('--image-height', type=int, default=960)
    parser.add_argument('--framerate', type=int, default=30)
    parser.add_argument('--driver-imu', action='store_true')
    parser.add_argument('--clock-sync', action='store_true')
    parser.add_argument('--continue-on-imu-gap', action='store_true')
    parser.add_argument('--require-usb3', action='store_true')
    parser.add_argument('--storage-resilient', action='store_true')
    parser.add_argument('--imu-profile', choices=['raw', 'icm45686-reset-defaults'], required=True)
    parser.add_argument('--vmware-safe', action='store_true', required=True)
    args = parser.parse_args()
    if not math.isfinite(args.hours) or not 1 <= args.hours * 3600 <= 604800:
        parser.error('duration must be between one second and seven days')
    if not math.isfinite(args.reserve_gib) or args.reserve_gib < 1:
        parser.error('reserve-gib must be finite and at least one')
    if not 0 <= args.domain_id <= 232:
        parser.error('domain-id must be in [0,232]')
    if (args.image_width <= 0 or args.image_width % 4 or args.image_height <= 0 or
            args.image_width * args.image_height * 2 > 32 * 1024**2 or
            not 1 <= args.framerate <= 240):
        parser.error('invalid dimensions/framerate or image exceeds the 32 MiB bound')
    if args.driver_imu and args.imu_profile == 'raw':
        parser.error('--driver-imu requires the explicit icm45686-reset-defaults profile')
    if args.continue_on_imu_gap and not args.driver_imu:
        parser.error('--continue-on-imu-gap requires --driver-imu')
    if args.mode != 'start' and (not args.output_dir or not args.setup):
        parser.error('internal host/run requires output-dir and setup')
    if args.mode == 'start':
        return start(args)
    return host(args) if args.mode == 'host' else run(args)


if __name__ == '__main__':
    raise SystemExit(main())
