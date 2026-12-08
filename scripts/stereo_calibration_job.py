# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""
Own and stop one container calibration job without managing other sessions.

This Linux helper uses only Python's standard library and works with Python 3.8.
It deliberately does not restart failed commands or stop an existing ROS master.
"""

import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
from urllib.parse import urlparse
import xmlrpc.client


JOB_DIRECTORY = Path('/tmp/kalibr-stereo-jobs')
API_VERSION = 1
TOKEN_PATTERN = re.compile(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}\Z')
STOP_GRACE_SECONDS = 20.0
_stop_requested = False


def _token_path(token):
    if not TOKEN_PATTERN.fullmatch(token):
        raise ValueError('invalid job token: use letters, digits, underscores or hyphens')
    JOB_DIRECTORY.mkdir(mode=0o700, exist_ok=True)
    if JOB_DIRECTORY.is_symlink() or JOB_DIRECTORY.stat().st_uid != os.geteuid():
        raise RuntimeError('job directory is not owned by this user')
    return JOB_DIRECTORY / (token + '.json')


def _read_record(path):
    descriptor = os.open(str(path), os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(descriptor, 'r', encoding='utf-8') as stream:
        if os.fstat(stream.fileno()).st_uid != os.geteuid():
            raise RuntimeError('job record is not owned by this user')
        return json.load(stream)


def _record(token, update=None, create=None):
    """Serialize registration and stop so a stopping job cannot add new groups."""
    path = _token_path(token)
    descriptor = os.open(str(path.with_suffix('.lock')),
                         os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(descriptor, 'r+') as lock:
        if os.fstat(lock.fileno()).st_uid != os.geteuid():
            raise RuntimeError('job lock is not owned by this user')
        fcntl.flock(lock, fcntl.LOCK_EX)
        if create is not None:
            if path.exists() or path.is_symlink():
                raise FileExistsError('job token already exists; use a new token')
            data = create
        else:
            data = _read_record(path)
        if data.get('token') != token:
            raise RuntimeError('job record token does not match')
        if update is not None:
            update(data)
        if create is not None or update is not None:
            fd, temporary = tempfile.mkstemp(prefix=token + '-', dir=str(JOB_DIRECTORY))
            try:
                with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                    json.dump(data, stream)
                    stream.flush()
                    os.fsync(stream.fileno())
                os.replace(temporary, str(path))
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
        return data


def _process(pid):
    """Read Linux PID identity, including start time to reject recycled PIDs."""
    try:
        directory = Path('/proc') / str(int(pid))
        fields = (directory / 'stat').read_text().rsplit(')', 1)[1].split()
        return {'pid': int(pid), 'pgid': int(fields[2]), 'session': int(fields[3]),
                'starttime': int(fields[19]), 'state': fields[0],
                'uid': directory.stat().st_uid}
    except (OSError, ValueError, IndexError):
        return None


def _identity(pid, role, token=None):
    info = _process(pid)
    if (info is None or info['uid'] != os.geteuid() or info['pid'] <= 1 or
            info['pgid'] != info['pid'] or info['session'] != info['pid']):
        raise RuntimeError('owned process must lead an independent session')
    group = {key: info[key] for key in ('pid', 'pgid', 'starttime')}
    group['role'] = role
    if token is not None:
        group['token'] = token
    return group


def _matches(group):
    info = _process(group['pid'])
    if info is None:
        # A leader may exit before its descendants. PID/SID alone would not
        # distinguish a later generation whose leader has also exited, so
        # require the original random token inherited through exec as well.
        members = _members(group)
        token = group.get('token')
        return bool(token and members and all(
            member['starttime'] >= group['starttime'] and
            _process_token(member['pid']) == token for member in members))
    return bool(info is not None and info['uid'] == os.geteuid() and
                info['pid'] > 1 and info['pgid'] == info['pid'] and
                info['session'] == info['pid'] and
                all(info[key] == group[key] for key in ('pid', 'pgid', 'starttime')))


def _process_token(pid):
    try:
        for item in (Path('/proc') / str(pid) / 'environ').read_bytes().split(b'\0'):
            if item.startswith(b'STEREO_JOB_TOKEN='):
                return item.split(b'=', 1)[1].decode('utf-8')
    except (OSError, UnicodeError):
        pass
    return None


def _members(group, exclude_pid=None):
    members = []
    for path in Path('/proc').iterdir():
        if not path.name.isdigit() or int(path.name) == exclude_pid:
            continue
        info = _process(int(path.name))
        if (info is not None and info['uid'] == os.geteuid() and
                info['pgid'] == group['pgid'] and info['session'] == group['pgid'] and
                info['state'] not in ('Z', 'X')):
            members.append(info)
    return members


def _signal_group(group, signum, exclude_pid=None):
    if not _matches(group):
        return
    try:
        if signum == signal.SIGKILL and group['pid'] == exclude_pid:
            # The worker remains the identity witness while killing its descendants.
            for member in _members(group, exclude_pid):
                current = _process(member['pid'])
                if (current is not None and current['starttime'] == member['starttime'] and
                        current['pgid'] == group['pgid']):
                    os.kill(member['pid'], signum)
        else:
            os.killpg(group['pgid'], signum)
    except ProcessLookupError:
        pass


def _terminate(groups, exclude_pid=None, grace=STOP_GRACE_SECONDS):
    """Bound each escalation phase across all groups, rather than per process."""
    for group in groups:
        if not _matches(group):
            if _process(group['pid']) is not None:
                raise RuntimeError('PID identity changed; refusing to signal ' + group['role'])
            if _members(group, exclude_pid):
                raise RuntimeError('cannot verify remaining process group: ' + group['role'])
    for signum, duration in ((signal.SIGINT, min(grace, 20.0)),
                             (signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
        active = [group for group in groups if _matches(group) and
                  _members(group, exclude_pid)]
        if not active:
            return
        for group in active:
            _signal_group(group, signum, exclude_pid)
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if not any(_matches(group) and _members(group, exclude_pid) for group in active):
                return
            time.sleep(0.05)
    remaining = [group['role'] for group in groups if _matches(group) and
                 _members(group, exclude_pid)]
    if remaining:
        raise RuntimeError('processes did not stop: ' + ', '.join(remaining))


def _request_stop(_signum, _frame):
    global _stop_requested
    _stop_requested = True


def stop_job(token):
    def mark_stopping(data):
        if data['state'] != 'finished':
            data['state'] = 'stopping'
    try:
        data = _record(token, update=mark_stopping)
    except FileNotFoundError:
        # A docker exec can arrive after its caller has already requested stop.
        # Reserve the token under the same lock used by worker registration.
        cancelled = dict(version=API_VERSION, token=token, state='finished', cancelled=True,
                         pid=0, pgid=0, starttime=0, groups=[])
        try:
            _record(token, create=cancelled)
            print('Cancelled job %s before startup.' % token, flush=True)
            return 0
        except FileExistsError:
            # The worker won the registration race; stop its actual groups.
            data = _record(token, update=mark_stopping)
    if data['state'] == 'finished':
        return 0
    _terminate(list(reversed(data['groups'])))
    _record(token, update=lambda record: record.update(state='finished'))
    print('Stopped owned groups for job %s.' % token, flush=True)
    return 0


def _worker(token, command):
    global _stop_requested
    _stop_requested = False
    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)
    primary = _identity(os.getpid(), 'job', token)
    data = dict(primary, version=API_VERSION, token=token, state='running', groups=[primary])
    _record(token, create=data)
    environment = os.environ.copy()
    environment['STEREO_JOB_TOKEN'] = token
    child = None
    try:
        if not _stop_requested:
            child = subprocess.Popen(command, env=environment)
        forwarded = False
        while child is not None and child.poll() is None:
            if _stop_requested and not forwarded:
                _signal_group(primary, signal.SIGINT)
                forwarded = True
            time.sleep(0.05)
        if _stop_requested:
            return 130
        return child.returncode if child.returncode >= 0 else 128 - child.returncode
    finally:
        groups = _record(token)['groups']
        _terminate(list(reversed(groups)), exclude_pid=os.getpid())
        if child is not None:
            child.wait()
        _record(token, update=lambda record: record.update(state='finished'))


def run_job(token, command):
    """Register a session worker before forking the calibration command."""
    _token_path(token)
    if not command:
        raise ValueError('a command is required after --')
    worker = subprocess.Popen([sys.executable, str(Path(__file__).resolve()),
                               '_worker', token, '--'] + command,
                              start_new_session=True)
    previous_term = signal.signal(signal.SIGTERM, _interrupt)
    try:
        result = worker.wait()
        return result if result >= 0 else 128 - result
    except KeyboardInterrupt:
        # Keep the worker alive to witness identities and finalize its descendants.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        deadline = time.monotonic() + 2.0
        while not _token_path(token).exists() and worker.poll() is None:
            if time.monotonic() >= deadline:
                break
            time.sleep(0.05)
        if _token_path(token).exists():
            stop_job(token)
        elif worker.poll() is None:
            _terminate([_identity(worker.pid, 'starting job')])
        worker.wait(timeout=5)
        return 130
    finally:
        signal.signal(signal.SIGTERM, previous_term)


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def _spawn_owned(token, role, command, environment=None):
    """Hold the child behind a pipe until its PID/session is registered."""
    environment = os.environ.copy() if environment is None else dict(environment)
    environment['STEREO_JOB_TOKEN'] = token
    read_fd, write_fd = os.pipe()
    child = None
    try:
        child = subprocess.Popen([sys.executable, str(Path(__file__).resolve()),
                                  '_exec', str(read_fd), '--'] + command,
                                 start_new_session=True, pass_fds=(read_fd,),
                                 stdin=subprocess.DEVNULL, env=environment)
        os.close(read_fd)
        read_fd = None
        group = _identity(child.pid, role, token)

        def register(data):
            if data['state'] != 'running' or not _matches(data['groups'][0]):
                raise RuntimeError('job is stopping; no new process may start')
            data['groups'].append(group)
        _record(token, update=register)
        os.write(write_fd, b'1')
        return child
    except BaseException:
        if child is not None:
            child.terminate()
            child.wait(timeout=5)
        raise
    finally:
        if read_fd is not None:
            os.close(read_fd)
        os.close(write_fd)


class _TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 0.5
        return connection


def _master_ready(uri):
    try:
        with xmlrpc.client.ServerProxy(uri, transport=_TimeoutTransport()) as master:
            code, _message, pid = master.getPid('/stereo_calibration_job')
            return code == 1 and isinstance(pid, int) and pid > 0
    except (OSError, xmlrpc.client.Error, ValueError):
        return False


def _image_topics(path):
    """Read the plain rostopic scalars emitted by Kalibr, not general YAML."""
    topics = []
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        match = re.match(r'^\s+rostopic:\s*(.*?)\s*$', line)
        if match:
            value = match.group(1).split(' #', 1)[0].strip().strip('\"\'')
            if not re.fullmatch(r'/[A-Za-z0-9_/]+', value):
                raise ValueError('camchain rostopic must be a plain absolute image topic')
            topics.append(value)
    if len(topics) != 2 or len(set(topics)) != 2:
        raise ValueError('camchain must contain two distinct image rostopics')
    return topics


def validate(bag, cam, target):
    token = os.environ.get('STEREO_JOB_TOKEN', '')
    record = _record(token)
    if os.getpgrp() != record['pgid'] or not _matches(record['groups'][0]):
        raise RuntimeError('validate must be started through run TOKEN')
    for path in (bag, cam, target):
        if not Path(path).is_file():
            raise ValueError('validation input does not exist: ' + str(path))
    topics = _image_topics(cam)
    environment = os.environ.copy()
    uri = environment.setdefault('ROS_MASTER_URI', 'http://127.0.0.1:11311')
    parsed = urlparse(uri)
    if parsed.scheme != 'http':
        raise ValueError('ROS_MASTER_URI must use http')
    owned = []
    try:
        if _master_ready(uri):
            print('Reusing existing ROS1 master; it will not be stopped.', flush=True)
        else:
            if parsed.hostname not in ('127.0.0.1', 'localhost', '::1'):
                raise RuntimeError(
                    'remote ROS1 master is unavailable; not starting a local replacement')
            master = _spawn_owned(token, 'roscore',
                                  ['roscore', '-p', str(parsed.port or 11311)], environment)
            owned.append(master)
            deadline = time.monotonic() + 15.0
            while not _master_ready(uri):
                if master.poll() is not None:
                    raise RuntimeError('owned roscore exited before becoming ready')
                if time.monotonic() >= deadline:
                    raise RuntimeError('owned roscore did not become ready within 15 seconds')
                time.sleep(0.1)
        viewer = _spawn_owned(token, 'validator',
                              ['rosrun', 'kalibr', 'kalibr_camera_validator', '--cam', str(cam),
                               '--target', str(target), '--verbose'], environment)
        owned.append(viewer)
        player = _spawn_owned(token, 'player',
                              ['rosbag', 'play', str(bag), '-r', '0.5', '--wait-for-subscribers',
                               '--topics'] + topics, environment)
        owned.append(player)
        print('Validation window is opening. Playback waits for image subscribers.\n'
              'Press Enter in the main calibration script to stop this owned job.', flush=True)
        playback_finished = False
        while viewer.poll() is None:
            status = player.poll()
            if status is not None and not playback_finished:
                if status != 0:
                    raise RuntimeError('validation bag playback failed (%s)' % status)
                print('Playback finished; keep inspecting the window, or press Enter in '
                      'the main script to close it.', flush=True)
                playback_finished = True
            time.sleep(0.1)
        if viewer.returncode != 0:
            raise RuntimeError('validator exited with status %s' % viewer.returncode)
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        # SIGINT during cleanup must not leave a second independent process group.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        groups = [group for group in _record(token)['groups']
                  if group['pid'] in [child.pid for child in owned]]
        _terminate(list(reversed(groups)))
        for child in owned:
            child.wait()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--version', action='version',
                        version='stereo_calibration_job %s' % API_VERSION)
    subparsers = parser.add_subparsers(dest='action', required=True)
    for name in ('run', '_worker'):
        command = subparsers.add_parser(name)
        command.add_argument('token')
        command.add_argument('command', nargs=argparse.REMAINDER)
    stopping = subparsers.add_parser('stop')
    stopping.add_argument('token')
    checking = subparsers.add_parser('validate')
    for name in ('bag', 'cam', 'target'):
        checking.add_argument('--' + name, required=True)
    executing = subparsers.add_parser('_exec')
    executing.add_argument('gate', type=int)
    executing.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    try:
        if args.action == 'stop':
            return stop_job(args.token)
        if args.action == 'validate':
            return validate(args.bag, args.cam, args.target)
        command = args.command
        if command and command[0] == '--':
            command = command[1:]
        if not command:
            raise ValueError('a command is required after --')
        if args.action == '_exec':
            released = os.read(args.gate, 1)
            os.close(args.gate)
            if released != b'1':
                return 1
            os.execvpe(command[0], command, os.environ)
        if args.action == '_worker':
            return _worker(args.token, command)
        return run_job(args.token, command)
    except (OSError, ValueError, RuntimeError) as error:
        print('Calibration job failed: %s' % error, file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    sys.exit(main())
