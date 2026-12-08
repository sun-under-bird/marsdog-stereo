#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Interactive local U2SC132 stereo calibration using the existing Kalibr tools."""

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import argparse
import math
import os
import re
import select
import shlex
import shutil
import signal
import sqlite3
import struct
import subprocess
import sys
import time
import uuid
from zoneinfo import ZoneInfo


TOPICS = ('/cam0/image_raw', '/cam1/image_raw')
REPOSITORY = Path(__file__).resolve().parents[1]
DEFAULT_CAMERA = REPOSITORY / 'scripts/start_camera_local.sh'
DEFAULT_TOOLS = Path.home() / 'kalibr_docker'
DEFAULT_DATA = Path.home() / 'kalibr_data'
PROFILE = REPOSITORY / 'config/fastdds_camera_local.xml'


class WorkflowError(RuntimeError):
    """An incomplete stage which must not silently advance the calibration."""


@dataclass(frozen=True)
class Session:
    """Keep host and container paths tied to one selected experiment."""

    root: Path
    run: Path

    def __post_init__(self):
        root = Path(self.root).expanduser().resolve()
        candidate = Path(self.run).expanduser()
        candidate = (
            (root / candidate).resolve()
            if not candidate.is_absolute()
            else candidate.resolve()
        )
        try:
            relative = candidate.relative_to(root)
        except ValueError as error:
            raise WorkflowError('实验目录必须位于数据目录内') from error
        if not relative.parts:
            raise WorkflowError('请选择独立实验目录，不能直接使用数据根目录')
        object.__setattr__(self, 'root', root)
        object.__setattr__(self, 'run', candidate)

    @property
    def host(self):
        return self.run

    @property
    def container(self):
        return '/data/' + self.run.relative_to(self.root).as_posix()

    def remote(self, name):
        return self.container + '/' + name


def create_run(root, tag_spacing=0.3):
    """Create a distinct run without changing any previous data or configuration."""
    if not math.isfinite(tag_spacing) or tag_spacing <= 0:
        raise WorkflowError('标签白色间隔必须为正数')
    base = 'stereo_' + datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    for suffix in range(1000):
        session = Session(Path(root), Path('u2sc132') /
                          (base if not suffix else f'{base}_{suffix}'))
        try:
            session.host.mkdir(parents=True, exist_ok=False)
        except FileExistsError:
            continue
        (session.host / 'target.yaml').write_text(
            'target_type: aprilgrid\ntagCols: 6\ntagRows: 4\ntagSize: 0.03\n'
            f'tagSpacing: {tag_spacing:.9g}\n', encoding='utf-8')
        (session.host / 'record_qos.yaml').write_text(
            '\n'.join(topic + ': {history: keep_last, depth: 20, '
                      'reliability: best_effort, durability: volatile}' for topic in TOPICS)
            + '\n/camera/diagnostics: {history: keep_last, depth: 5, '
              'reliability: reliable, durability: transient_local}\n', encoding='utf-8')
        return session
    raise WorkflowError('无法创建新的实验编号')


def _image_stamp(payload, resolution=(640, 480)):
    """Read the standard Image CDR layout without ROS imports or hardware access."""
    try:
        if len(payload) < 20 or payload[:2] not in (b'\x00\x00', b'\x00\x01'):
            raise ValueError('unsupported CDR encapsulation')
        endian = '<' if payload[1] else '>'
        seconds, nanos, frame_length = struct.unpack_from(endian + 'iII', payload, 4)
        if seconds < 0 or nanos >= 1000000000 or seconds * 1000000000 + nanos <= 0:
            raise ValueError('invalid timestamp')
        offset = (16 + frame_length + 3) & ~3
        height, width, encoding_length = struct.unpack_from(endian + 'III', payload, offset)
        offset += 12
        encoding = payload[offset:offset + encoding_length]
        offset += encoding_length
        if encoding != b'mono8\0' or payload[offset] not in (0, 1):
            raise ValueError('expected mono8 image')
        offset = (offset + 1 + 3) & ~3
        step, size = struct.unpack_from(endian + 'II', payload, offset)
        expected_width, expected_height = resolution
        if (width, height, step, size) != (expected_width, expected_height,
                                           expected_width, expected_width * expected_height):
            raise ValueError(f'expected {expected_width}x{expected_height} mono8')
        if len(payload) < offset + 8 + size:
            raise ValueError('truncated image')
        return seconds * 1000000000 + nanos
    except (IndexError, struct.error, ValueError) as error:
        raise WorkflowError(f'录包图像格式／时间无效：{error}') from error


def verify_ros2_bag(path, resolution=(640, 480)):
    """Reject incomplete, unpaired or regressing stereo data before conversion."""
    path = Path(path)
    databases = sorted(path.glob('*.db3'))
    if not (path / 'metadata.yaml').is_file() or not databases:
        raise WorkflowError(f'录包未正常保存：{path}')
    stamps = {topic: [] for topic in TOPICS}
    for database in databases:
        with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True) as connection:
            rows = connection.execute(
                'SELECT topics.name, messages.data FROM messages JOIN topics '
                'ON messages.topic_id=topics.id WHERE topics.name IN (?, ?) '
                'ORDER BY messages.timestamp, messages.id', TOPICS)
            for topic, payload in rows:
                stamp = _image_stamp(payload, resolution)
                if stamps[topic] and stamp <= stamps[topic][-1]:
                    raise WorkflowError(f'{topic} 时间戳非递增，停止标定')
                stamps[topic].append(stamp)
    if not stamps[TOPICS[0]] or stamps[TOPICS[0]] != stamps[TOPICS[1]]:
        raise WorkflowError('左右图像为空或 header 时间戳不能精确配对，停止标定')
    return len(stamps[TOPICS[0]])


def verify_image_probe(log, resolution):
    """Check one ROS Image scalar echo before recording, without reading pixels."""
    fields = {}
    for line in Path(log).read_text(errors='replace').splitlines():
        key, separator, value = line.partition(':')
        if separator and key in ('width', 'height', 'encoding', 'step'):
            if key in fields:
                raise WorkflowError('图像预检包含重复字段，请检查日志：' + str(log))
            fields[key] = value.strip().strip('\"\'')
    width, height = resolution
    expected = {
        'width': str(width),
        'height': str(height),
        'encoding': 'mono8',
        'step': str(width),
    }
    if fields != expected:
        raise WorkflowError(f'图像预检与每眼 {width}×{height} mono8 配置不符：{fields}；日志：{log}')


def _group_alive(group):
    """Ignore already dead zombies while retaining live descendants after leader exit."""
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            raw = path.read_text()
            fields = raw[raw.rfind(')') + 2:].split()
            if int(fields[2]) == group and fields[0] != 'Z':
                return True
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError:
            # A denied stat is not proof that an owned group has exited.
            try:
                os.killpg(group, 0)
                return True
            except ProcessLookupError:
                return False
    return False


class ManagedProcess:
    """Own one host process group and drain its output to a file or the terminal."""

    def __init__(self, command, log=None, env=None, interactive=False):
        self.stream = None
        self.log = Path(log) if log is not None else None
        if log is not None:
            Path(log).parent.mkdir(parents=True, exist_ok=True)
            self.stream = Path(log).open('x', encoding='utf-8')
        try:
            self.proc = subprocess.Popen(
                command, env=env, start_new_session=True,
                stdin=None if interactive else subprocess.DEVNULL,
                stdout=self.stream, stderr=subprocess.STDOUT)
        except BaseException:
            if self.stream is not None:
                self.stream.close()
            raise

    def stop(self, timeout=10.0):
        """Finalize on SIGINT, then bound shutdown of any remaining descendants."""
        for sig, grace in ((signal.SIGINT, timeout), (signal.SIGTERM, min(timeout, 3.0)),
                           (signal.SIGKILL, 2.0)):
            self.proc.poll()
            if not _group_alive(self.proc.pid):
                break
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                break
            end = time.monotonic() + grace
            while time.monotonic() < end:
                self.proc.poll()
                if not _group_alive(self.proc.pid):
                    break
                time.sleep(0.05)
        self.proc.wait(timeout=2)
        if self.stream is not None:
            self.stream.close()
        if _group_alive(self.proc.pid):
            raise WorkflowError('自有进程未成功退出；请保留日志并检查，不重试采集')
        return self.proc.returncode


class Workflow:
    """Keep recording on the host and run only offline processing in containers."""

    def __init__(self, session, tools=DEFAULT_TOOLS, camera_script=DEFAULT_CAMERA,
                 external_camera=False, image_width=640, image_height=480, framerate=15):
        if any(
            type(value) is not int or value <= 0
            for value in (image_width, image_height, framerate)
        ):
            raise WorkflowError('每眼图像尺寸和帧率必须为正整数')
        self.session = session
        self.tools = Path(tools)
        self.camera_script = Path(camera_script)
        self.external_camera = external_camera
        self.resolution = (image_width, image_height)
        self.framerate = framerate
        self.env = dict(os.environ, ROS_DOMAIN_ID='213', ROS_LOCALHOST_ONLY='1',
                        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                        FASTRTPS_DEFAULT_PROFILES_FILE=str(PROFILE))
        self.processes = []
        self.jobs = {}
        self.camera = None
        self.camera_log = None
        self.containers_ready = False
        self.using_sudo = False
        self.gui_ready = False
        self.logs = session.host / 'logs' / \
            datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
        self.helper = None

    def _start(self, command, name, interactive=False):
        process = ManagedProcess(command, None if interactive else self.logs / (name + '.log'),
                                 self.env, interactive=interactive)
        self.processes.append(process)
        return process

    def _wait(self, process, timeout=None, camera_check=False):
        deadline = time.monotonic() + timeout if timeout is not None else None
        while process.proc.poll() is None:
            if camera_check:
                self._check_camera()
            if deadline is not None and time.monotonic() > deadline:
                raise WorkflowError('等待超时，停止本轮；请检查日志')
            time.sleep(0.15)
        if camera_check:
            self._check_camera()
        if process.proc.returncode:
            detail = process.log.read_text(
                errors='replace')[-1800:] if process.log is not None else ''
            raise WorkflowError(f'命令失败（{process.proc.returncode}）；日志：{self.logs}\n{detail}')

    def _prompt(self, message, watched=(), camera_check=False, allow_exit=False):
        print(message, flush=True)
        while True:
            if camera_check:
                self._check_camera()
            exited = [process for process in watched if process.proc.poll() is not None]
            if exited and allow_exit and all(process.proc.returncode == 0 for process in exited):
                return
            if exited:
                raise WorkflowError(f'任务提前退出；日志：{self.logs}')
            ready, _, _ = select.select([sys.stdin], [], [], 0.2)
            if ready:
                if not sys.stdin.readline():
                    raise KeyboardInterrupt
                return

    def _wait_recorder_ready(self, recorder, output, timeout=25.0):
        """Wait for rosbag2 initialization before accepting the save operation."""
        print('正在启动录包，等待数据库和左右图像订阅就绪……', flush=True)
        deadline = time.monotonic() + timeout
        while True:
            self._check_camera()
            code = recorder.proc.poll()
            content = recorder.log.read_text(errors='replace') if recorder.log is not None else ''
            if code is not None:
                raise WorkflowError(f'录包在启动完成前退出（{code}）；日志：{recorder.log}\n'
                                    + content[-1800:])
            subscribed = all(f"Subscribed to topic '{topic}'" in content for topic in TOPICS)
            database_ready = any(path.is_file() and path.stat().st_size > 0
                                 for path in Path(output).glob('*.db3'))
            if 'Recording...' in content and subscribed and database_ready:
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise WorkflowError(f'录包启动超时（{timeout:g} 秒）；日志：{recorder.log}\n'
                                    + content[-1800:])
            time.sleep(min(0.1, remaining))

    def _ros(self, arguments):
        return ['bash', '-c', 'source "$1"\nshift\nexec "$@"',
                'stereo-calib', '/opt/ros/humble/setup.bash'] + list(arguments)

    def _calib(self, arguments):
        return [str(self.tools / 'calib')] + list(arguments)

    def _containers(self):
        if not self.containers_ready:
            config = {}
            for line in (self.tools / '.env').read_text().splitlines():
                match = re.match(r'^(KALIBR_DATA|HOST_HOME)=(.*)$', line)
                if match:
                    values = shlex.split(match.group(2))
                    if len(values) != 1:
                        raise WorkflowError('工具 .env 中的数据路径必须为单一绝对路径')
                    config[match.group(1)] = Path(values[0]).resolve()
            if config.get('KALIBR_DATA') != self.session.root:
                raise WorkflowError('所选数据根目录与 Kalibr 容器挂载不一致，请核对 tools/.env')
            helper = Path(__file__).with_name('stereo_calibration_job.py').resolve()
            try:
                self.helper = '/host_home/' + helper.relative_to(config['HOST_HOME']).as_posix()
            except (KeyError, ValueError) as error:
                raise WorkflowError('容器 HOST_HOME 挂载不能访问脚本助手') from error
            docker = subprocess.run(
                ['docker', 'info'],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=10,
            )
            self.using_sudo = docker.returncode != 0
            self._authenticate()
            process = self._start(
                self._calib(
                    ['up', '--no-recreate', '--no-build', '--pull', 'never', 'kalibr', 'ros2']
                ),
                'containers',
            )
            self._wait(process, 60)
            self.containers_ready = True

    def _authenticate(self):
        if self.using_sudo:
            ready = subprocess.run(['sudo', '-n', '-v'], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if ready.returncode:
                print('Docker 需要 sudo 权限，请在本终端输入系统密码。', flush=True)
                subprocess.run(['sudo', '-v'], check=True)

    def _container(self, arguments, interactive=False, wait=True, service='kalibr'):
        self._containers()
        self._authenticate()
        token = uuid.uuid4().hex
        command = ['compose', 'exec']
        if not interactive:
            command.append('-T')
        command += ['-e', 'DISPLAY=' + self.env.get('DISPLAY', ''), '-e', 'XAUTHORITY=/dev/null',
                    '-e', 'MPLBACKEND=TkAgg', service, '/opt/calibration/entrypoint.sh',
                    'python3', self.helper, 'run', token, '--'] + list(arguments)
        self.jobs[token] = service
        process = self._start(self._calib(command), 'kalibr_' + token, interactive=interactive)
        if wait:
            self._wait(process)
            self.jobs.pop(token, None)
        return process, token

    def _stop_job(self, token):
        self._authenticate()
        result = subprocess.run(
            self._calib(
                [
                    'exec',
                    self.jobs.get(token, 'kalibr'),
                    'python3',
                    self.helper,
                    'stop',
                    token,
                ]
            ),
            env=self.env,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=40,
        )
        if result.returncode:
            raise WorkflowError('容器任务清理失败：' + result.stdout[-1500:])
        self.jobs.pop(token, None)

    def _gui(self):
        if self.gui_ready:
            return
        if not self.env.get('DISPLAY'):
            raise WorkflowError('窗口标定需要从虚拟机桌面终端运行（DISPLAY 未设置）')
        subprocess.run(['xhost', '+si:localuser:root'], check=True, env=self.env)
        try:
            self._container(['python3', '-c', 'import cairo'])
        except WorkflowError as error:
            if "No module named 'cairo'" not in str(error):
                raise
            print('当前容器缺少 Cairo，正在安装报告绘图依赖……')
            self._container(['apt-get', 'update'])
            self._container(['apt-get', 'install', '-y',
                            '--no-install-recommends', 'python3-cairo'])
        self._container(
            [
                'python3',
                '-c',
                'import cairo, tkinter; root=tkinter.Tk(); root.withdraw(); root.destroy()',
            ]
        )
        self.gui_ready = True

    def _check_camera(self):
        if self.camera is not None and self.camera.proc.poll() is not None:
            raise WorkflowError(f'相机进程退出；停止本轮，不自动重开。日志：{self.camera_log}')
        if self.camera_log is not None and self.camera_log.exists():
            content = self.camera_log.read_text(errors='replace')
            if re.search(r'\[ERROR\]|\[FATAL\]|\[故障\]|LIBUSB_ERROR', content):
                raise WorkflowError(f'相机报告故障；停止本轮，不自动重开。日志：{self.camera_log}')

    def _camera_start(self, calibrated=False):
        if not self.external_camera:
            candidates = []
            for path in Path('/proc').glob('[0-9]*/cmdline'):
                try:
                    arguments = path.read_bytes().decode(errors='replace').split('\0')
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
                if any(Path(arg).name in ('stereo_v4l2_direct_node', 'u2sc132_soak',
                                          'u2sc132_overnight.py', 'u2sc132_ros_audit.py')
                       for arg in arguments if arg):
                    candidates.append(path.parent.name)
            if candidates:
                raise WorkflowError('发现已有相机程序 PID=' + ','.join(candidates)
                                    + '；请先停止，或以 --external-camera 复用已正确配置的相机')
            command = [
                'bash',
                str(self.camera_script),
                'pixel_format:=YUYV',
                f'image_width:={self.resolution[0] * 2}',
                f'image_height:={self.resolution[1]}',
                f'framerate:={self.framerate}',
                'swap_left_right:=true',
                'enable_imu:=false',
                'publish_left_color:=false',
                'usb_stop_on_error:=true',
                'camera_time_offset_ms:=0',
                'publish_framerate:=0',
                'usb_clock_sync:=false',
            ]
            if calibrated:
                command += ['left_camera_info_file:=' + str(self.session.host / 'left.yaml'),
                            'right_camera_info_file:=' + str(self.session.host / 'right.yaml'),
                            'require_camera_calibration:=true']
            self.camera = self._start(command, 'camera')
            self.camera_log = self.logs / 'camera.log'
        for index, topic in enumerate(TOPICS):
            probe = self._start(
                self._ros(
                    [
                        'ros2',
                        'topic',
                        'echo',
                        topic,
                        'sensor_msgs/msg/Image',
                        '--once',
                        '--no-arr',
                        '--qos-reliability',
                        'best_effort',
                    ]
                ),
                f'camera_ready_{index}',
            )
            self._wait(probe, 25, camera_check=True)
            verify_image_probe(probe.log, self.resolution)
        print(f'左右图像预检通过：每眼 {self.resolution[0]}×{self.resolution[1]} mono8；'
              '请保持标定板清晰可见。')

    def capture(self):
        missing = [
            name
            for name in ('stereo', 'verify')
            if not (self.session.host / (name + '_ros2')).exists()
            and not (self.session.host / (name + '.bag')).exists()
        ]
        if not missing:
            print('已有训练／验证数据，跳过录包。')
            return
        if not (self.session.host / 'record_qos.yaml').is_file():
            raise WorkflowError('缺少 record_qos.yaml；请使用脚本新建实验或复制正确的 Best Effort 配置')
        self._camera_start()
        try:
            for name in missing:
                label = (
                    '训练包：移动相机 2～3 分钟，覆盖不同距离、位置与倾角'
                    if name == 'stereo'
                    else '独立验证包：重新移动相机约 1 分钟'
                )
                self._prompt(label + '。准备好后按回车开始。', camera_check=True)
                output = self.session.host / (name + '_ros2')
                if os.path.lexists(output):
                    raise WorkflowError('录包目录已存在，不覆盖：' + str(output))
                recorder = self._start(self._ros([
                    'ros2', 'bag', 'record', '-s', 'sqlite3', '--qos-profile-overrides-path',
                    str(self.session.host / 'record_qos.yaml'), '-o', str(output),
                    *TOPICS, '/camera/diagnostics']), name + '_record')
                self._wait_recorder_ready(recorder, output)
                self._prompt('正在录制，完成后按回车保存（Ctrl+C 退出整轮）。',
                             watched=(recorder,), camera_check=True)
                code = recorder.stop(20)
                self._check_camera()
                if code not in (0, -signal.SIGINT, 130):
                    raise WorkflowError(f'录包未正常结束（{code}），不转换')
                count = verify_ros2_bag(output, self.resolution)
                print(f'{name} 已保存：{count} 对 {self.resolution[0]}×{self.resolution[1]} 图像，'
                      'header 时间戳精确配对。')
        finally:
            if self.camera is not None:
                self.camera.stop()
                self.camera = None

    def convert(self):
        pending = []
        for name in ('stereo', 'verify'):
            output = self.session.host / (name + '.bag')
            if os.path.lexists(output):
                if not output.is_file() or output.stat().st_size == 0:
                    raise WorkflowError('已有 ROS1 包无效，不覆盖：' + str(output))
            else:
                pending.append(self.session.host / (name + '_ros2'))
        if pending:
            required = sum(database.stat().st_size for source in pending
                           for database in source.glob('*.db3')) + 256 * 1024 * 1024
            available = shutil.disk_usage(self.session.host).free
            if available < required:
                raise WorkflowError(
                    f'转换所需磁盘空间不足：{self.session.host}；'
                    f'需要至少 {required / 1024 ** 3:.2f} GiB，'
                    f'当前可用 {available / 1024 ** 3:.2f} GiB。'
                    '请先清理可重建缓存；原始录包和已有转换包保留，不启动转换')
        self._containers()
        for name in ('stereo', 'verify'):
            output = self.session.host / (name + '.bag')
            if os.path.lexists(output):
                if not output.is_file() or output.stat().st_size == 0:
                    raise WorkflowError('已有 ROS1 包无效，不覆盖：' + str(output))
                print('复用 ' + str(output))
                continue
            source = self.session.host / (name + '_ros2')
            count = verify_ros2_bag(source, self.resolution)
            print(f'转换 {name}（{count} 对图像）……')
            self._container(
                [
                    'rosbags-convert',
                    '--src',
                    self.session.remote(name + '_ros2'),
                    '--dst',
                    self.session.remote(name + '.bag'),
                    '--src-typestore',
                    'ros2_humble',
                    '--dst-typestore',
                    'ros1_noetic',
                ],
                service='ros2',
            )
            self._container(['rosbag', 'info', self.session.remote(name + '.bag')])

    def calibrate(self):
        results = [self.session.host / ('stereo-' + name) for name in
                   ('camchain.yaml', 'results-cam.txt', 'report-cam.pdf')]
        if all(path.is_file() and path.stat().st_size for path in results):
            print('已有完整双目标定结果，跳过拟合。')
            return
        if any(os.path.lexists(path) for path in results):
            raise WorkflowError('已有部分拟合结果；为保留它们，请新建实验目录重算')
        if not (self.session.host / 'stereo.bag').is_file():
            raise WorkflowError('缺少 stereo.bag，请先转换')
        self._gui()
        print('开始窗口标定；如 Kalibr 询问初始焦距，请在本终端输入。')
        self._container(['rosrun', 'kalibr', 'kalibr_calibrate_cameras',
                         '--bag', self.session.remote(
                             'stereo.bag'), '--target', self.session.remote('target.yaml'),
                         '--models', 'pinhole-radtan', 'pinhole-radtan', '--topics', *TOPICS,
                         '--bag-freq', '10', '--show-extraction'], interactive=True)
        if not all(path.is_file() and path.stat().st_size for path in results):
            raise WorkflowError('拟合未生成全部结果；请检查输出和 Cairo 依赖')

    def validate(self):
        for name in ('verify.bag', 'stereo-camchain.yaml'):
            if not (self.session.host / name).is_file():
                raise WorkflowError('验证缺少 ' + name)
        self._gui()
        self._containers()
        process, token = self._container(
            [
                'python3',
                self.helper,
                'validate',
                '--bag',
                self.session.remote('verify.bag'),
                '--cam',
                self.session.remote('stereo-camchain.yaml'),
                '--target',
                self.session.remote('target.yaml'),
            ],
            wait=False,
        )
        self._prompt('验证窗口将自动播放独立包。观察残差后按回车关闭窗口并继续。',
                     watched=(process,), allow_exit=True)
        self._stop_job(token)
        process.stop()

    def export(self):
        outputs = [self.session.host / name for name in ('left.yaml', 'right.yaml')]
        if all(path.is_file() and path.stat().st_size for path in outputs):
            print('已有左右 CameraInfo，保留并复用。')
            return
        if any(os.path.lexists(path) for path in outputs):
            raise WorkflowError('CameraInfo 缺失或为空；保留现有文件，不自动覆盖')
        if not (self.session.host / 'stereo-camchain.yaml').is_file():
            raise WorkflowError('缺少 stereo-camchain.yaml')
        self._container(['python3', '/tools/kalibr_camchain_to_ros_camera_info.py',
                         '--camchain', self.session.remote('stereo-camchain.yaml'),
                         '--left-out', self.session.remote('left.yaml'),
                         '--right-out', self.session.remote('right.yaml')])
        print('CameraInfo 已导出：' + ', '.join(str(path) for path in outputs))

    def view(self):
        if self.external_camera:
            raise WorkflowError('复用外部相机时不能替它加载新参数；请自行重启加载')
        if not all(
            (self.session.host / name).is_file() and (self.session.host / name).stat().st_size
            for name in ('left.yaml', 'right.yaml')
        ):
            raise WorkflowError('缺少有效的左右 CameraInfo，请先导出')
        self._camera_start(calibrated=True)
        self._prompt('相机已加载本实验 CameraInfo。按回车停止相机并退出。', camera_check=True)

    def all(self):
        self.capture()
        self.convert()
        self.calibrate()
        self.validate()
        self.export()
        print('流程结束。请依据独立验证判断质量；结果目录：' + str(self.session.host))

    def close(self):
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
        previous_term = signal.signal(signal.SIGTERM, signal.SIG_IGN)
        errors = []
        try:
            for token in list(reversed(self.jobs)):
                try:
                    self._stop_job(token)
                except Exception as error:
                    errors.append(str(error))
            for process in reversed(self.processes):
                try:
                    process.stop()
                except Exception as error:
                    errors.append(str(error))
        finally:
            signal.signal(signal.SIGINT, previous)
            signal.signal(signal.SIGTERM, previous_term)
        if errors:
            raise WorkflowError('清理未完成：' + '\n'.join(errors))


def _select_capture_settings(image_width, image_height, framerate, *, interactive=False):
    """Choose per-eye presets, preserving explicit CLI values and preview defaults."""
    width, height, fps = 640, 480, 15
    if interactive and image_width is None and image_height is None:
        print('选择标定图像分辨率（每眼）：\n'
              '1 640×480，15 fps（拼接 1280×480）\n'
              '2 1280×960，30 fps（拼接 2560×960）\n'
              '0 退出')
        choice = input('选择 [1]：').strip() or '1'
        if choice == '0':
            raise KeyboardInterrupt
        if choice == '2':
            width, height, fps = 1280, 960, 30
        elif choice != '1':
            raise WorkflowError('分辨率选择无效，请选择 1、2 或 0')
    return (width if image_width is None else image_width,
            height if image_height is None else image_height,
            fps if framerate is None else framerate)


def _select_session(root):
    runs = sorted((Path(root) / 'u2sc132').glob('stereo_*'), reverse=True)
    runs = [path for path in runs if path.is_dir() and (path / 'target.yaml').is_file()]
    print('1 新建实验并采集\n2 选择已有录包／结果\n0 退出')
    choice = input('选择 [1]：').strip() or '1'
    if choice == '0':
        raise KeyboardInterrupt
    if choice == '1':
        gap = float(input('6×4、标签黑边 30 mm；实物标签间白色间隔（mm）[9]：').strip() or '9')
        return create_run(root, gap / 30)
    if choice != '2' or not runs:
        raise WorkflowError('没有可选择的实验；可用 --run 指定已有目录')
    for index, path in enumerate(runs, 1):
        print(f'{index} {path.name}')
    index = int(input('实验编号 [1]：').strip() or '1')
    if index < 1 or index > len(runs):
        raise WorkflowError('实验编号无效')
    return Session(root, runs[index - 1])


def _validate_target(session):
    import yaml
    try:
        config = yaml.safe_load((session.host / 'target.yaml').read_text())
    except yaml.YAMLError as error:
        raise WorkflowError('target.yaml 语法无效') from error
    if not isinstance(config, dict) or config.get('target_type') != 'aprilgrid':
        raise WorkflowError('target.yaml 必须是 AprilGrid')
    if (config.get('tagCols'), config.get('tagRows'), config.get('tagSize')) != (6, 4, 0.03):
        raise WorkflowError('本脚本配置是 6×4／30 mm 标定板，请核对 target.yaml')
    spacing = float(config.get('tagSpacing', 0))
    if not math.isfinite(spacing) or spacing <= 0:
        raise WorkflowError('target.yaml 标签间距比例无效')
    print(f'标定板：6×4／黑边30 mm／白色间隔{30 * spacing:g} mm。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, help='已有实验，数据目录内的相对或绝对路径')
    parser.add_argument('--data-root', type=Path, default=DEFAULT_DATA)
    parser.add_argument('--tools-dir', type=Path, default=DEFAULT_TOOLS)
    parser.add_argument('--camera-script', type=Path, default=DEFAULT_CAMERA)
    parser.add_argument('--external-camera', action='store_true', help='复用已正确配置的外部相机，不停止它')
    parser.add_argument('--image-width', type=int, help='每眼图像宽度（默认640，不是拼接宽度）；显式宽高跳过分辨率菜单')
    parser.add_argument('--image-height', type=int, help='每眼图像高度（默认480）')
    parser.add_argument('--framerate', type=int, help='自启相机请求帧率；优先于菜单预设，非交互默认15；外部相机由用户配置')
    parser.add_argument(
        '--action', choices=('all', 'record', 'calibrate', 'validate', 'export', 'view')
    )
    parser.add_argument('--dry-run', action='store_true', help='只打印阶段和路径，不运行硬件、ROS 或 Docker')
    args = parser.parse_args()
    workflow = None
    status = 0
    try:
        if any(value is not None and value <= 0
               for value in (args.image_width, args.image_height, args.framerate)):
            raise WorkflowError('每眼图像尺寸和帧率必须为正整数')
        if args.dry_run:
            args.image_width, args.image_height, args.framerate = _select_capture_settings(
                args.image_width, args.image_height, args.framerate)
            session = Session(args.data_root, args.run or Path('u2sc132/stereo_20261118_01'))
            print('宿主数据：' + str(session.host) + '\n容器数据：' + session.container)
            print(f'图像校验：domain 213／每眼 {args.image_width}×{args.image_height} mono8；'
                  '录制训练和独立验证两包。')
            print('转换→TkAgg 窗口拟合→独立验证→导出；保留旧数据；容器不重建。')
            if args.external_camera:
                print('复用外部相机：本脚本不启动、配置或停止该相机。')
            else:
                print(
                    '相机启动：'
                    + shlex.join(
                        [
                            'bash',
                            str(args.camera_script),
                            f'image_width:={args.image_width * 2}',
                            f'image_height:={args.image_height}',
                            f'framerate:={args.framerate}',
                            'pixel_format:=YUYV',
                            'swap_left_right:=true',
                            'enable_imu:=false',
                        ]
                    )
                )
            return 0
        if not sys.stdin.isatty():
            raise WorkflowError('请在虚拟机桌面终端交互执行；无设备检查可用 --dry-run')
        if os.geteuid() == 0:
            raise WorkflowError('请以 sunbird 普通用户运行，避免相机与图像消费者使用不同用户')
        args.image_width, args.image_height, args.framerate = _select_capture_settings(
            args.image_width, args.image_height, args.framerate, interactive=True)
        session = (
            Session(args.data_root, args.run) if args.run else _select_session(args.data_root)
        )
        _validate_target(session)
        print('实验目录：' + str(session.host))
        print(f'录包图像：每眼 {args.image_width}×{args.image_height} mono8；'
              + ('复用外部相机。' if args.external_camera else f'自启相机请求 {args.framerate} fps。'))
        action = args.action
        if action is None:
            print('1 完整流程（复用已有产物）\n2 只录两包\n3 转换并窗口标定\n'
                  '4 独立验证\n5 导出 CameraInfo\n6 加载标定结果启动相机\n0 退出')
            actions = {
                '1': 'all',
                '2': 'record',
                '3': 'calibrate',
                '4': 'validate',
                '5': 'export',
                '6': 'view',
            }
            choice = input('选择 [1]：').strip() or '1'
            if choice == '0':
                return 0
            if choice not in actions:
                raise WorkflowError('菜单选择无效')
            action = actions[choice]
        workflow = Workflow(session, args.tools_dir, args.camera_script, args.external_camera,
                            args.image_width, args.image_height, args.framerate)
        if action == 'record':
            workflow.capture()
        elif action == 'calibrate':
            workflow.convert()
            workflow.calibrate()
        else:
            getattr(workflow, action)()
    except KeyboardInterrupt:
        print('\n正在结束本轮并保存／清理自有任务……')
        status = 130
    except (WorkflowError, ValueError, OSError, subprocess.SubprocessError) as error:
        print('[未完成] ' + str(error), file=sys.stderr)
        status = 1
    finally:
        if workflow is not None:
            try:
                workflow.close()
            except WorkflowError as error:
                print(str(error), file=sys.stderr)
                status = 1
    return status


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    sys.exit(main())
