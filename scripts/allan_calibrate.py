#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""
Offline Allan workflow using the installed Noetic and Humble containers.

No camera access or ROS2 discovery. Input messages and their stamps are never
repaired. The upstream fit remains a candidate requiring review of the curves.
"""

import argparse
from array import array
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
import uuid


HOME_ROOT = Path.home()
DATA = HOME_ROOT / 'kalibr_data'
SCRIPT = Path(__file__).resolve()
JOB = SCRIPT.with_name('stereo_calibration_job.py')
TOPIC = '/camera/imu/data_raw'
MIN_SECONDS = 10800
COEFFICIENTS = ('accelerometer_noise_density', 'accelerometer_random_walk',
                'gyroscope_noise_density', 'gyroscope_random_walk')


class WorkflowError(RuntimeError):
    """A failed stage must not advance to a calibration result."""


def save_json(path, record):
    Path(path).write_text(json.dumps(record, indent=2, ensure_ascii=False,
                                     allow_nan=False) + '\n', encoding='utf-8')


def remote_path(path):
    path = Path(path).expanduser().resolve()
    try:
        return '/data/' + path.relative_to(DATA).as_posix()
    except ValueError:
        raise WorkflowError(f'输入和输出必须位于 {DATA} 内')


def code_path(path):
    return '/host_home/' + Path(path).relative_to(HOME_ROOT).as_posix()


def docker(container, command, log=None):
    """Use the existing owned-job CLI to clean container processes on Ctrl+C."""
    token = 'allan_' + uuid.uuid4().hex
    base = ['docker', 'exec', container, '/opt/calibration/entrypoint.sh']
    job_command = ['python3', code_path(JOB)]
    client = subprocess.Popen(base + job_command + ['run', token, '--'] + command,
                              stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        status = client.wait()
        if status:
            raise WorkflowError('容器步骤失败（退出码 %s），请查看本次输出目录的日志' % status)
    except BaseException:
        # The token also cancels a delayed docker exec before it registers.
        previous_int = signal.signal(signal.SIGINT, signal.SIG_IGN)
        previous_term = signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            stopped = subprocess.run(base + job_command + ['stop', token], timeout=45)
            if stopped.returncode:
                print('容器任务停止失败：%s / %s' % (container, token), file=sys.stderr)
            try:
                client.wait(timeout=5)
            except subprocess.TimeoutExpired:
                client.terminate()
                client.wait(timeout=5)
        finally:
            signal.signal(signal.SIGINT, previous_int)
            signal.signal(signal.SIGTERM, previous_term)
        raise


def quality(stamps, nonfinite=0):
    """Assess the header time grid, without altering the samples."""
    import numpy as np
    stamps = np.asarray(stamps, dtype=np.int64)
    dt = np.diff(stamps)
    positive = dt[dt > 0]
    median = float(np.median(positive)) if len(positive) else 0.0
    duration = float((int(stamps[-1]) - int(stamps[0])) / 1e9) if len(stamps) > 1 else 0.0
    rate = (len(stamps) - 1) / duration if duration > 0 else 0.0
    nominal = round(rate)
    gaps = int(np.count_nonzero(dt > 1.5 * median)) if median else 0
    short = int(np.count_nonzero((dt > 0) & (dt < 0.5 * median))) if median else 0
    regressions = int(np.count_nonzero(dt < 0))
    duplicates = len(stamps) - len(np.unique(stamps))
    invalid = int(np.count_nonzero(stamps <= 0))
    errors = []
    if len(stamps) < 2:
        errors.append('IMU 为空或不足两条')
    if invalid or regressions or duplicates:
        errors.append('header 时间戳无效、倒退或重复')
    if gaps or short:
        errors.append('存在大于 1.5 倍或小于 0.5 倍中位间隔的采样间隔')
    if nonfinite:
        errors.append('IMU 含 NaN 或无穷值')
    if duration < MIN_SECONDS:
        errors.append('连续录制不足 3 小时')
    # The installed C++ tool has an integer measure_rate and assumes a fixed grid.
    if nominal < 10 or (nominal and abs(rate / nominal - 1) > 0.005):
        errors.append('实际频率无法以误差不超过 0.5% 的整数频率配置')
    return dict(count=len(stamps), duration_sec=duration, actual_rate_hz=rate,
                nominal_rate_hz=nominal, median_dt_ms=median / 1e6,
                min_dt_ms=float(np.min(dt) / 1e6) if len(dt) else None,
                max_dt_ms=float(np.max(dt) / 1e6) if len(dt) else None,
                dt_percentiles_ms=[float(x / 1e6) for x in np.percentile(positive, [1, 50, 99])]
                if len(positive) else [],
                gaps_over_1_5_median=gaps, intervals_under_0_5_median=short,
                regressions=regressions, duplicate_header_stamps=int(duplicates),
                invalid_header_stamps=invalid, nonfinite_messages=nonfinite,
                ready_for_compute=not errors, rejection_reasons=errors)


def config_text(report, topic):
    rate = report['nominal_rate_hz']
    # Only divide when the assumed rate is exactly divisible. Never let int()
    # turn a nearly-300/100 ratio into 2 while labelling the result as 100 Hz.
    divider = max(1, round(rate / 100))
    if rate % divider:
        divider = 1
    measure = rate // divider
    seconds = math.ceil(report['count'] / rate) + 1
    return ('# 原始数据不补样；频率为最接近实测值的整数，见 quality.json\n'
            'imu_topic: %s\nimu_rate: %s\nmeasure_rate: %s\nsequence_time: %s\n'
            % (json.dumps(topic), rate, measure, seconds))


def source_signature(path):
    path = Path(path)
    files = [path] if path.is_file() else sorted(
        entry for entry in path.rglob('*') if entry.is_file() and not entry.name.endswith('-shm'))
    return [(str(entry), entry.stat().st_size, entry.stat().st_mtime_ns) for entry in files]


def audit_bag(source, topic, output):
    """Read only the selected standard IMU topic, including all bag segments."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    source, output = Path(source), Path(output)
    before = source_signature(source)
    if source.is_dir() and not (source / 'metadata.yaml').is_file():
        raise WorkflowError('ROS2 bag 缺少 metadata.yaml，请先正常结束录制')
    stamps = array('q')
    digest = hashlib.sha256()
    nonfinite = repeated_values = 0
    previous_values = None
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    with AnyReader([source], default_typestore=typestore) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        if any(c.msgtype != 'sensor_msgs/msg/Imu' for c in connections):
            raise WorkflowError('所选话题不是 sensor_msgs/Imu')
        # rosbags treats an empty connection filter as "all topics".
        messages = reader.messages(connections=connections) if connections else ()
        declared_count = sum(connection.msgcount for connection in connections)
        for connection, received, raw in messages:
            msg = reader.deserialize(raw, connection.msgtype)
            stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            if not 0 <= msg.header.stamp.nanosec < 1000000000:
                stamp = 0
            stamps.append(stamp)
            values = (
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
            )
            complete = values + (msg.orientation.x, msg.orientation.y,
                                 msg.orientation.z, msg.orientation.w) + tuple(
                msg.orientation_covariance) + tuple(msg.angular_velocity_covariance) + tuple(
                msg.linear_acceleration_covariance)
            nonfinite += int(not all(math.isfinite(value) for value in complete))
            repeated_values += int(values == previous_values)
            previous_values = values
            frame = msg.header.frame_id.encode('utf-8')
            # Canonical IMU payload and receive time, independent of ROS1 seq
            # and wire encoding. Conversion must preserve the whole stream.
            digest.update(struct.pack('<qqI', stamp, received, len(frame)))
            digest.update(frame)
            digest.update(struct.pack('<%sd' % len(complete), *complete))
    report = quality(stamps, nonfinite)
    report.update(source=str(source), topic=topic, stream_sha256=digest.hexdigest(),
                  consecutive_equal_six_axis_values=repeated_values,
                  units=dict(angular_velocity='rad/s', linear_acceleration='m/s^2'),
                  units_note='单位由标准消息约定；审计不能验证固件灵敏度或物理静止状态',
                  source_unchanged=before == source_signature(source),
                  declared_imu_count=declared_count)
    if declared_count != report['count']:
        report['ready_for_compute'] = False
        report['rejection_reasons'].append('读取条数与 bag 索引不一致')
    if not report['source_unchanged']:
        report['ready_for_compute'] = False
        report['rejection_reasons'].append('读取期间原始 bag 发生变化，请停止录制后重试')
    save_json(output, report)
    print('IMU %s 条，%.3f 秒，%.6f Hz，最大间隔 %s ms' %
          (report['count'], report['duration_sec'], report['actual_rate_hz'], report['max_dt_ms']),
          flush=True)
    print('检查通过，可计算候选结果' if report['ready_for_compute'] else
          '停止：' + '；'.join(report['rejection_reasons']), flush=True)


def validate_csv(path):
    import numpy as np
    values = np.loadtxt(str(path))
    if (values.ndim != 2 or values.shape[1] != 7 or
            not np.all(np.isfinite(values)) or not np.all(values > 0) or
            not np.all(np.diff(values[:, 0]) > 0) or not np.any(values[:, 0] == 10)):
        raise WorkflowError('Allan CSV 无效：要求七列、有限正数、递增 tau 且包含 10 秒')
    return dict(rows=len(values), tau_min_sec=float(values[0, 0]),
                tau_max_sec=float(values[-1, 0]), finite_positive=True)


def stop_master(master):
    if master.poll() is None:
        master.send_signal(signal.SIGINT)
        try:
            master.wait(timeout=10)
        except subprocess.TimeoutExpired:
            master.terminate()
            master.wait(timeout=5)


def compute(output):
    """Isolated ROS1 master; never reuse the default/production master."""
    import yaml
    output = Path(output)
    if len(list((output / 'input').glob('*.bag'))) != 1:
        raise WorkflowError('本次 input 目录必须恰好含一个 ROS1 bag')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    environment = os.environ.copy()
    environment.update(ROS_MASTER_URI='http://127.0.0.1:%s' % port,
                       ROS_HOSTNAME='127.0.0.1', ROS_IP='127.0.0.1',
                       ROS_LOG_DIR=str(output / 'ros_logs'), MPLBACKEND='Agg',
                       OMP_NUM_THREADS='2')
    save_json(output / 'ros_master.json', dict(uri=environment['ROS_MASTER_URI'],
                                               isolated=True, omp_threads=2))
    with open(str(output / 'roscore.log'), 'w') as log:
        master = subprocess.Popen(['roscore', '-p', str(port)], env=environment,
                                  stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 15
            while True:
                if master.poll() is not None:
                    raise WorkflowError('独立 roscore 启动失败，见 roscore.log')
                probe = subprocess.run(['rosparam', 'list'], env=environment,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                       timeout=3)
                if probe.returncode == 0:
                    break
                if time.monotonic() > deadline:
                    raise WorkflowError('独立 roscore 未能在 15 秒内就绪')
                time.sleep(0.1)
            with open(str(output / 'compute.log'), 'w') as compute_log:
                subprocess.run(['rosrun', 'allan_variance_ros', 'allan_variance',
                                str(output / 'input'), str(output / 'config.yaml')],
                               env=environment, stdout=compute_log, stderr=subprocess.STDOUT,
                               check=True)
        finally:
            stop_master(master)
    csv_path = output / 'input/allan_variance.csv'
    csv_report = validate_csv(csv_path)
    with open(str(output / 'analysis.log'), 'w') as analysis_log:
        subprocess.run(['rosrun', 'allan_variance_ros', 'analysis.py',
                        '--data', str(csv_path), '--config', str(output / 'config.yaml'),
                        '--output', str(output / 'imu_candidate.yaml')], cwd=str(output),
                       env=environment, stdout=analysis_log, stderr=subprocess.STDOUT, check=True)
    candidate_path = output / 'imu_candidate.yaml'
    candidate = yaml.safe_load(candidate_path.read_text())
    if any(not isinstance(candidate.get(key), (int, float)) or
           not math.isfinite(candidate[key]) or candidate[key] <= 0 for key in COEFFICIENTS):
        raise WorkflowError('候选 YAML 含无效系数')
    if any(not (output / name).is_file() or (output / name).stat().st_size == 0
           for name in ('acceleration.png', 'gyro.png')):
        raise WorkflowError('Allan 曲线图片缺失')
    # Keep integer rates for the C++ decimator; write measured publishing rate
    # into the candidate used by Kalibr. This does not change the upstream fit.
    report = json.loads((output / 'quality.json').read_text())
    candidate['update_rate'] = report['actual_rate_hz']
    candidate_path.write_text('# 候选参数：须检查曲线斜率并确认静止、温度及 SI 灵敏度\n' +
                              yaml.safe_dump(candidate, sort_keys=False), encoding='utf-8')
    save_json(output / 'result.json', dict(state='candidate_requires_curve_review',
                                           csv=csv_report, parameters=candidate,
                                           note='自动拟合不证明随机游走斜率、静止状态或物理单位正确'))


def new_output(kind):
    name = kind + '_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:6]
    output = DATA / 'allan_results' / name
    output.mkdir(parents=True, exist_ok=False)
    return output


def workflow(args):
    source = Path(args.bag).expanduser()
    source = (DATA / source).resolve() if not source.is_absolute() else source.resolve()
    remote_source = remote_path(source)
    if not source.exists():
        raise WorkflowError('输入 bag 不存在：' + str(source))
    output = new_output(args.action)
    print('本次输出：' + str(output), flush=True)
    remote_output = remote_path(output)
    try:
        with open(str(output / 'audit.log'), 'w') as log:
            docker(
                'kalibr_ros2',
                [
                    '/opt/rosbags/bin/python',
                    code_path(SCRIPT),
                    '_audit',
                    str(remote_source),
                    args.topic,
                    remote_output + '/quality.json',
                ],
                log,
            )
        report = json.loads((output / 'quality.json').read_text())
        print((output / 'audit.log').read_text(), end='', flush=True)
        if not report['ready_for_compute']:
            save_json(output / 'status.json', dict(state='input_rejected',
                                                   reasons=report['rejection_reasons']))
            return 2
        if args.action == 'check':
            return 0
        # IMU-only uncompressed ROS1 payload is ~350 bytes/message; conservatively
        # budget 600 plus 0.5 GiB, leaving 2 GiB free. Never prune user data.
        required = report['count'] * 600 + 2.5 * 1024 ** 3
        if shutil.disk_usage(DATA).free < required:
            raise WorkflowError('空间不足：转换及结果预计需 %.2f GiB，并保留 2 GiB 空闲' %
                                ((required - 2 * 1024 ** 3) / 1024 ** 3))
        (output / 'input').mkdir()
        (output / 'config.yaml').write_text(config_text(report, args.topic), encoding='utf-8')
        print('检查通过，转换 IMU；随后计算 Allan（日志保存在本次输出目录）', flush=True)
        with open(str(output / 'convert.log'), 'w') as log:
            docker(
                'kalibr_ros2',
                [
                    'rosbags-convert',
                    '--src',
                    remote_source,
                    '--dst',
                    remote_output + '/input/imu.bag',
                    '--src-typestore',
                    'ros2_humble',
                    '--dst-typestore',
                    'ros1_noetic',
                    '--include-topic',
                    args.topic,
                ],
                log,
            )
            docker('kalibr_ros2', ['/opt/rosbags/bin/python', code_path(SCRIPT), '_audit',
                                   remote_output + '/input/imu.bag', args.topic,
                                   remote_output + '/converted_quality.json'], log)
        converted = json.loads((output / 'converted_quality.json').read_text())
        if (not converted['ready_for_compute'] or report['count'] != converted['count'] or
                report['stream_sha256'] != converted['stream_sha256']):
            raise WorkflowError('ROS2→ROS1 转换未保留完整 IMU 数据、时间或读取顺序')
        with open(str(output / 'environment.txt'), 'w') as log:
            docker('kalibr_stereo', ['cat', '/opt/calibration-versions.txt'], log)
        docker('kalibr_stereo', ['python3', code_path(SCRIPT), '_compute', remote_output])
        save_json(output / 'status.json', dict(state='candidate_requires_curve_review'))
        print('完成：' + str(output / 'imu_candidate.yaml') + '\n请结合两张曲线图确认拟合。', flush=True)
        return 0
    except BaseException as error:
        save_json(output / 'status.json', dict(state='incomplete', reason=str(error)))
        raise


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description='离线 Allan 标定；复用现有 Docker，不连接相机')
    sub = parser.add_subparsers(dest='action', required=True)
    for name in ('check', 'run'):
        command = sub.add_parser(name)
        command.add_argument('bag', help='已结束的 ROS2 bag 目录或 ROS1 .bag；支持数据目录相对路径')
        command.add_argument('--topic', default=TOPIC)
    audit = sub.add_parser('_audit')
    for name in ('bag', 'topic', 'output'):
        audit.add_argument(name)
    computing = sub.add_parser('_compute')
    computing.add_argument('output')
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, interrupt)
    try:
        if args.action == '_audit':
            audit_bag(args.bag, args.topic, args.output)
            return 0
        if args.action == '_compute':
            compute(args.output)
            return 0
        return workflow(args)
    except KeyboardInterrupt:
        print('已停止本次任务，保留数据和日志。', file=sys.stderr)
        return 130
    except (WorkflowError, OSError, ValueError, subprocess.SubprocessError) as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
