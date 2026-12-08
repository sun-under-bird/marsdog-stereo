#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Start and supervise an explicit, bounded U2SC132 hardware soak capture."""

import argparse
from collections import Counter
from datetime import datetime
import json
import math
import os
from pathlib import Path
import selectors
import shlex
import shutil
import signal
import subprocess
import time
from zoneinfo import ZoneInfo


class Audit:
    """Check every parsed batch, including zero-exposure and rejected batches."""

    def __init__(self):
        """Keep bounded state rather than loading an overnight log into RAM."""
        self.counts = Counter(dict.fromkeys([
            'frames', 'imu_samples', 'zero_exposure', 'image_regression', 'image_duplicate',
            'imu_within_regression', 'imu_within_duplicate', 'imu_cross_regression',
            'imu_cross_duplicate', 'imu_gap_over_20ms', 'fid_jump', 'missing_fid_values',
            'metadata_parse_error', 'image_decode_error', 'assembly_error',
            'incomplete_frame', 'transport_error', 'open_error', 'no_frame_timeout',
            'uvc_regression', 'uvc_duplicate', 'session_open'], 0))
        self.exposures = Counter()
        self.intervals = Counter()
        self.previous = None
        self.last_imu = None
        self.session = None
        self.image_streak = 0
        self.first_elapsed = None
        self.last_elapsed = None

    def frame(self, row):
        """Return independent timing and image events without rejecting data."""
        events = []

        def event(kind, **details):
            self.counts[kind] += 1
            events.append(dict(kind=kind, index=row['index'], session=row['session'],
                               fid=row.get('fid'), **details))

        if row['session'] != self.session:
            self.previous = None
            self.last_imu = None
            self.image_streak = 0
            self.session = row['session']
        self.counts['frames'] += 1
        if self.first_elapsed is None:
            self.first_elapsed = row['elapsed_s']
        self.last_elapsed = row['elapsed_s']
        if not row['decode_ok']:
            event('image_decode_error', message=row.get('image_error', ''))
        if 'image_mean' in row and (row['image_mean'] < 0.5 or row['image_mean'] > 254.5):
            event('dark_or_white_image_candidate', mean=row['image_mean'])
        if self.previous and row['image_hash'] == self.previous['image_hash']:
            self.image_streak += 1
        else:
            self.image_streak = 1
        self.counts['identical_image_streak_max'] = max(
            self.counts['identical_image_streak_max'], self.image_streak)
        if self.image_streak == 60 or (self.image_streak > 60 and self.image_streak % 300 == 0):
            event('identical_image_candidate', streak=self.image_streak)
        if not row['parse_ok']:
            event('metadata_parse_error', message=row.get('parse_error', ''))
            return events
        self.exposures[row['exposure_us']] += 1
        if row['exposure_us'] == 0:
            event('zero_exposure')
        if row['pts_us'] <= 0:
            event('nonpositive_image_timestamp')
        if self.previous:
            before = self.previous
            delta = row['pts_us'] - before['pts_us']
            if delta <= 0:
                event('image_regression' if delta < 0 else 'image_duplicate',
                      previous_index=before['index'], previous_us=before['pts_us'],
                      current_us=row['pts_us'], delta_us=delta)
            delta_uvc = ((row['uvc_pts_raw'] - before['uvc_pts_raw'] + 2**31) % 2**32) - 2**31
            if delta_uvc <= 0:
                event('uvc_regression' if delta_uvc < 0 else 'uvc_duplicate',
                      delta_ticks=delta_uvc)
            fid_delta = row['fid'] - before['fid']
            if fid_delta <= 0:
                event('fid_not_increasing', previous_fid=before['fid'])
            elif fid_delta > 1:
                self.counts['missing_fid_values'] += fid_delta - 1
                event('fid_jump', previous_fid=before['fid'], missing=fid_delta - 1)
            wall_delta = (row['completion_host_ns'] - before['completion_host_ns']) / 1e9
            steady_delta = row['elapsed_s'] - before['elapsed_s']
            if abs(wall_delta - steady_delta) > 0.5:
                event('host_wall_clock_jump', difference_s=wall_delta - steady_delta)
        times = row['imu_timestamps_us']
        self.counts['imu_samples'] += len(times)
        if not times:
            event('empty_imu_batch')
        previous = self.last_imu
        for index, stamp in enumerate(times):
            if stamp <= 0:
                event('nonpositive_imu_timestamp', sample_index=index)
            if previous is not None:
                delta = stamp - previous
                scope = 'imu_within' if index else 'imu_cross'
                if delta <= 0:
                    event(scope + ('_regression' if delta < 0 else '_duplicate'),
                          sample_index=index, previous_us=previous,
                          current_us=stamp, delta_us=delta)
                if delta > 20_000:
                    event('imu_gap_over_20ms', sample_index=index, delta_us=delta)
                self.intervals[delta if -1_000_000 <= delta <= 1_000_000 else 'outside_1s'] += 1
            previous = stamp
        self.last_imu = previous
        self.previous = row
        return events


def camera_state():
    """Read the selected model's USB identity and kernel interface bindings."""
    found = []
    for path in Path('/sys/bus/usb/devices').iterdir():
        try:
            if ((path / 'idVendor').read_text().strip() != '414c' or
                    (path / 'idProduct').read_text().strip() not in ('6572', '6573')):
                continue
            item = {'name': path.name, 'path': str(path.resolve()), 'interfaces': []}
            for name in ['serial', 'speed', 'bcdDevice', 'product', 'idVendor', 'idProduct']:
                item[name] = (path / name).read_text().strip()
            for interface in path.parent.glob(path.name + ':*'):
                driver = interface / 'driver'
                subclass = (interface / 'bInterfaceSubClass').read_text().strip()
                bound = driver.resolve().name if driver.is_symlink() else None
                item['interfaces'].append(
                    dict(name=interface.name, subclass=subclass, driver=bound))
            found.append(item)
        except (FileNotFoundError, NotADirectoryError):
            continue
    return found


def restore_kernel(original):
    """Retain the old hook without rebinding any interface, including on exit."""
    return 'not attempted: automatic control-interface rebinding disabled'


def supervise(args):
    """Collect continuously, save periodic status, and handle signals and cleanup."""
    output = Path(args.output_dir).resolve()
    original = camera_state()
    if len(original) != 1:
        raise RuntimeError('connect exactly one U2SC132 camera')
    if shutil.disk_usage(output).free < 2 * 1024**3:
        raise RuntimeError('at least 2 GiB of free disk space is required')
    (output / 'device_before.json').write_text(json.dumps(original, indent=2) + '\n')
    audit = Audit()
    started = time.monotonic()
    last_status = started
    last_frame = started
    last_frames = 0
    stop_requested = False
    proc = None
    state = 'running'
    status = {}
    saved_events = 0
    bag = None

    def stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with (output / 'frames.jsonl').open('w') as frames, \
            (output / 'events.jsonl').open('w') as events, \
            (output / 'progress.log').open('w', buffering=1) as progress, \
            (output / 'collector_stderr.log').open('w') as stderr:
        def emit(event):
            nonlocal saved_events
            # Raw metadata is complete even if the human/event log reaches this cap.
            if saved_events < 200_000:
                at = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
                events.write(json.dumps(dict(at=at, **event)) + '\n')
                saved_events += 1
            else:
                audit.counts['event_records_suppressed'] += 1

        def checkpoint(final=False):
            nonlocal last_status, last_frames, status
            now = time.monotonic()
            elapsed = now - started
            fps = (audit.counts['frames'] - last_frames) / max(now - last_status, 0.001)
            if final and now - last_status < 5:
                fps = status.get('recent_fps', fps)
            span = (audit.last_elapsed - audit.first_elapsed
                    if audit.first_elapsed is not None else 0)
            overall_fps = (audit.counts['frames'] - 1) / span if span > 0 else None
            if not final and elapsed > 20 and fps < 20 and args.format == 'MJPEG':
                audit.counts['low_receive_fps_windows'] += 1
                emit(dict(kind='low_receive_fps', fps=fps))
            status = dict(state=state, format=args.format, requested_seconds=args.seconds,
                          elapsed_seconds=round(elapsed, 3), recent_fps=round(fps, 3),
                          observed_fps=round(overall_fps, 3) if overall_fps else None,
                          no_frame_seconds=round(now - last_frame, 3), counts=dict(audit.counts),
                          exposure_us_counts=dict(audit.exposures),
                          common_imu_intervals_us=audit.intervals.most_common(20),
                          saved_event_records=saved_events,
                          updated_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat())
            if bag is not None:
                status['imu_bag'] = bag.status()
            temporary = output / 'status.json.tmp'
            temporary.write_text(json.dumps(status, ensure_ascii=False, indent=2) + '\n')
            temporary.replace(output / 'status.json')
            progress.write(json.dumps(status, ensure_ascii=False) + '\n')
            frames.flush()
            events.flush()
            last_status = now
            last_frames = audit.counts['frames']

        try:
            collector_command = [args.collector, args.format, str(args.seconds), str(output)]
            if getattr(args, 'record_bag', False):
                from u2sc132_bag import ImuBag
                bag = ImuBag(output / 'imu_bag', args.gyro_lsb_per_deg_s, args.accel_lsb_per_g,
                             args.imu_profile)
                collector_command.append('--include-vendor-text')
            if getattr(args, 'vmware_safe', False):
                collector_command.append('--stop-on-usb-error')
            proc = subprocess.Popen(collector_command, stdout=subprocess.PIPE, stderr=stderr)
            os.set_blocking(proc.stdout.fileno(), False)
            pending = b''
            selector = selectors.DefaultSelector()
            selector.register(proc.stdout, selectors.EVENT_READ)
            checkpoint()
            eof = False
            while not eof:
                for _key, _mask in selector.select(timeout=1):
                    chunk = os.read(proc.stdout.fileno(), 65536)
                    if not chunk:
                        eof = True
                        break
                    pending += chunk
                    while b'\n' in pending:
                        line, pending = pending.split(b'\n', 1)
                        row = json.loads(line)
                        if row['type'] == 'frame':
                            frames.write(json.dumps(row, separators=(',', ':')) + '\n')
                            last_frame = time.monotonic()
                            if bag is not None:
                                bag.frame(row)
                            for event in audit.frame(row):
                                emit(event)
                                if bag is not None:
                                    bag.event(event, row['completion_host_ns'])
                        else:
                            audit.counts[row['type']] += 1
                            emit(dict(kind=row['type'], detail=row))
                            if bag is not None:
                                bag.event(row, time.time_ns())
                if time.monotonic() - last_status >= 10:
                    checkpoint()
                    if shutil.disk_usage(output).free < 1024**3:
                        state = 'disk_low_stop'
                        stop(0, None)
                        break
                if time.monotonic() - started > args.seconds + 30:
                    state = 'collector_overrun'
                    stop(0, None)
                    break
            proc.wait(timeout=15)
            if state == 'running':
                if stop_requested:
                    state = 'interrupted'
                elif proc.returncode != 0 or not audit.counts['finished']:
                    state = 'collector_failed'
                elif time.monotonic() - started < args.seconds - 1:
                    state = 'ended_early'
                elif not audit.counts['frames']:
                    state = 'completed_no_frames'
                else:
                    state = 'completed'
        except Exception as error:
            state = 'supervisor_failed'
            emit(dict(kind=state, message=str(error)))
        finally:
            if proc and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            if bag is not None:
                try:
                    bag.close()
                except Exception as error:
                    state = 'bag_finalize_failed'
                    emit(dict(kind=state, message=str(error)))
            try:
                cleanup = ('not attempted: VMware safe mode prohibits control-interface rebinding'
                           if getattr(args, 'vmware_safe', False) else restore_kernel(original))
            except Exception as error:
                cleanup = 'cleanup failed: ' + str(error)
            (output / 'device_after.json').write_text(json.dumps(camera_state(), indent=2) + '\n')
            checkpoint(final=True)
            status['kernel_cleanup'] = cleanup
            status['collector_returncode'] = proc.returncode if proc else None
            serialized = json.dumps(status, ensure_ascii=False, indent=2) + '\n'
            (output / 'summary.json').write_text(serialized)
            (output / 'status.json').write_text(serialized)
            if os.geteuid() == 0:
                for path in [output, *output.rglob('*')]:
                    if not path.is_symlink():
                        os.chown(path, args.owner_uid, args.owner_gid)
    print(json.dumps(status, ensure_ascii=False))
    return 0 if state in ('completed', 'interrupted') else 1


def start(args):
    """Build without root, then start a transient service that survives logout."""
    package = Path(__file__).resolve().parents[1]
    repository = package
    tools = repository / 'out/camera-soak-tools'
    tools.mkdir(parents=True, exist_ok=True)
    collector = tools / 'u2sc132_soak'
    if args.record_bag:
        subprocess.run([
            '/bin/bash', '--noprofile', '--norc', '-c',
            'source "$1"; shift; exec "$@"', 'camera-bag-preflight',
            '/opt/ros/humble/setup.bash', '/usr/bin/python3', '-c',
            'import rosbag2_py; from rclpy.serialization import serialize_message; '
            'from sensor_msgs.msg import Imu; from std_msgs.msg import String'], check=True)
    flags = shlex.split(subprocess.check_output(
        ['pkg-config', '--cflags', '--libs', 'opencv4', 'libusb-1.0'], text=True))
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra',
                    '-I', str(package / 'include'), str(package / 'src/u2sc132_soak.cpp'),
                    str(package / 'src/usb_camera.cpp'),
                    str(package / 'src/async_usb_receiver.cpp'), '-pthread',
                    '-o', str(collector), *flags], check=True)
    now = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    output = repository / 'out/camera-soak' / (now + '_' + args.format.lower())
    output.mkdir(parents=True, exist_ok=False)
    seconds = round(args.hours * 3600)
    unit = 'u2sc132-soak-' + now.replace('_', '-') + '-' + args.format.lower()
    (output / 'launch.json').write_text(json.dumps(dict(
        unit=unit, seconds=seconds, format=args.format, output=str(output),
        record_bag=args.record_bag, vmware_safe=getattr(args, 'vmware_safe', False),
        gyro_lsb_per_deg_s=args.gyro_lsb_per_deg_s,
        accel_lsb_per_g=args.accel_lsb_per_g, imu_profile=args.imu_profile), indent=2) + '\n')
    runner = ['/usr/bin/python3', str(Path(__file__).resolve()), 'run',
              '--collector', str(collector), '--seconds', str(seconds), '--format', args.format,
              '--output-dir', str(output), '--owner-uid', str(os.getuid()),
              '--owner-gid', str(os.getgid())]
    if getattr(args, 'vmware_safe', False):
        runner.append('--vmware-safe')
    if args.record_bag:
        runner.extend(['--record-bag', '--gyro-lsb-per-deg-s', str(args.gyro_lsb_per_deg_s),
                       '--accel-lsb-per-g', str(args.accel_lsb_per_g),
                       '--imu-profile', args.imu_profile])
        runner = ['/bin/bash', '--noprofile', '--norc', '-c',
                  'source "$1"; shift; exec "$@"', 'camera-bag',
                  '/opt/ros/humble/setup.bash', *runner]
    command = ['sudo', 'systemd-run', '--unit=' + unit, '--collect',
               '--property=Type=exec', '--property=KillSignal=SIGINT',
               '--property=TimeoutStopSec=25', '--property=RuntimeMaxSec=' + str(seconds + 90),
               '/usr/bin/systemd-inhibit', '--what=sleep:idle', '--mode=block',
               '--why=U2SC132 overnight camera inspection',
               *runner]
    subprocess.run(command, check=True)
    print('输出目录：', output)
    print('查看进度：tail -f ' + shlex.quote(str(output / 'progress.log')))
    print('停止采集：sudo systemctl stop ' + unit)
    print('查看状态：systemctl status ' + unit + ' --no-pager')
    return 0


def main():
    """Parse start/run arguments; importing this module never opens hardware."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    launch = commands.add_parser('start')
    launch.add_argument('--hours', type=float, default=8)
    launch.add_argument('--format', choices=['MJPEG', 'YUYV'], default='MJPEG')
    run = commands.add_parser('run')
    run.add_argument('--seconds', type=int, required=True)
    run.add_argument('--format', choices=['MJPEG', 'YUYV'], required=True)
    run.add_argument('--collector', required=True)
    run.add_argument('--output-dir', required=True)
    run.add_argument('--owner-uid', type=int, default=os.getuid())
    run.add_argument('--owner-gid', type=int, default=os.getgid())
    for command in [launch, run]:
        command.add_argument('--record-bag', action='store_true')
        command.add_argument('--vmware-safe', action='store_true',
                             help='stop on USB errors; never rebind the UVC control interface')
        command.add_argument('--imu-profile', choices=['explicit', 'icm45686-reset-defaults'],
                             default='explicit')
        command.add_argument('--gyro-lsb-per-deg-s', type=float, default=0)
        command.add_argument('--accel-lsb-per-g', type=float, default=0)
    args = parser.parse_args()
    seconds = args.hours * 3600 if args.command == 'start' else args.seconds
    if not 1 <= seconds <= 604800:
        parser.error('duration must be between 1 second and 7 days')
    if args.imu_profile == 'icm45686-reset-defaults':
        if args.gyro_lsb_per_deg_s not in (0, 8.2) or args.accel_lsb_per_g not in (0, 1024):
            parser.error('explicit sensitivities conflict with the selected reset-default profile')
        args.gyro_lsb_per_deg_s = 8.2
        args.accel_lsb_per_g = 1024.0
    if not all(math.isfinite(value) and value >= 0
               for value in [args.gyro_lsb_per_deg_s, args.accel_lsb_per_g]):
        parser.error('sensitivities must be finite and nonnegative; zero means unknown')
    if args.gyro_lsb_per_deg_s > 0 and args.accel_lsb_per_g <= 0:
        parser.error('SI recording needs both gyro and accelerometer sensitivities')
    return start(args) if args.command == 'start' else supervise(args)


if __name__ == '__main__':
    raise SystemExit(main())
