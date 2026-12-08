# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Real local process lifecycle tests; no ROS imports, Docker or hardware."""

import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
import uuid


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/stereo_calibration_job.py'
SPEC = importlib.util.spec_from_file_location('stereo_job', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def wait_until(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.025)
    raise AssertionError('condition did not become true within %s seconds' % timeout)


class CalibrationJobTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='stereo-job-test-')
        self.directory = Path(self.temporary.name)
        self.token = 'test_' + uuid.uuid4().hex
        self.runners = []
        self.log = open(str(self.directory / 'log'), 'w+')

    def tearDown(self):
        try:
            if MODULE._token_path(self.token).exists():
                MODULE.stop_job(self.token)
            for process in self.runners:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
            for suffix in ('.json', '.lock'):
                path = MODULE.JOB_DIRECTORY / (self.token + suffix)
                if path.exists():
                    path.unlink()
        finally:
            self.log.close()
            self.temporary.cleanup()

    def launch(self, code, environment=None):
        runner = subprocess.Popen([sys.executable, str(SCRIPT), 'run', self.token,
                                   '--', sys.executable, '-c', code],
                                  env=environment, stdout=self.log, stderr=self.log,
                                  start_new_session=True)
        self.runners.append(runner)
        return runner

    def load_code(self):
        return (
            'import importlib.util, os, pathlib, signal, sys, time\n'
            's=importlib.util.spec_from_file_location("job", %r)\n'
            'job=importlib.util.module_from_spec(s); s.loader.exec_module(job)\n'
            % str(SCRIPT)
        )

    def test_registration_precedes_business_and_existing_token_is_not_reused(self):
        marker = self.directory / 'registration'
        code = (
            'import json, os, pathlib\n'
            'p=pathlib.Path("/tmp/kalibr-stereo-jobs")/(os.environ["STEREO_JOB_TOKEN"]+".json")\n'
            'd=json.loads(p.read_text())\n'
            'assert d["state"]=="running" and d["pgid"]==os.getpgrp()\n'
            'assert d["starttime"]>0\n'
            'pathlib.Path(%r).write_text("registered")\n' % str(marker)
        )
        self.assertEqual(self.launch(code).wait(timeout=5), 0)
        self.assertEqual(marker.read_text(), 'registered')
        before = MODULE._token_path(self.token).read_bytes()
        second = self.launch('raise SystemExit("must not execute")')
        self.assertEqual(second.wait(timeout=5), 1)
        self.assertEqual(MODULE._token_path(self.token).read_bytes(), before)

    def test_stop_before_delayed_run_prevents_business_startup(self):
        marker = self.directory / 'business_must_not_start'
        self.assertEqual(MODULE.stop_job(self.token), 0)
        cancellation = MODULE._record(self.token)
        self.assertEqual(cancellation['state'], 'finished')
        self.assertTrue(cancellation['cancelled'])
        self.assertEqual(cancellation['groups'], [])
        late = self.launch('import pathlib; pathlib.Path(%r).touch()' % str(marker))
        self.assertEqual(late.wait(timeout=5), 1)
        self.assertFalse(marker.exists())
        self.assertEqual(MODULE._record(self.token), cancellation)

    def test_stop_finalizes_owned_grandchildren_and_independent_group(self):
        child_ready = self.directory / 'child_ready'
        finalized = self.directory / 'finalized'
        owned_ready = self.directory / 'owned_ready'
        owned_done = self.directory / 'owned_done'
        descendant = (
            'import os, pathlib, signal, time\n'
            'signal.signal(signal.SIGINT, lambda *a: '
            '(pathlib.Path(%r).write_text("saved"), exit(0)))\n'
            'pathlib.Path(%r).write_text(str(os.getpid()))\n'
            'while True: time.sleep(.05)\n' % (str(finalized), str(child_ready))
        )
        independent = (
            'import os, pathlib, signal, time\n'
            'signal.signal(signal.SIGINT, lambda *a: '
            '(pathlib.Path(%r).write_text("saved"), exit(0)))\n'
            'pathlib.Path(%r).write_text(str(os.getpid()))\n'
            'while True: time.sleep(.05)\n' % (str(owned_done), str(owned_ready))
        )
        code = self.load_code() + (
            'import subprocess\n'
            'signal.signal(signal.SIGINT, lambda *a: exit(0))\n'
            'subprocess.Popen([sys.executable,"-c",%r])\n'
            'job._spawn_owned(os.environ["STEREO_JOB_TOKEN"],"independent",'
            '[sys.executable,"-c",%r])\n'
            'while True: time.sleep(.05)\n' % (descendant, independent)
        )
        runner = self.launch(code)
        wait_until(lambda: child_ready.exists() and owned_ready.exists())
        pids = [int(child_ready.read_text()), int(owned_ready.read_text())]
        self.assertEqual(MODULE.stop_job(self.token), 0)
        self.assertIn(runner.wait(timeout=5), (0, 130))
        self.assertEqual(finalized.read_text(), 'saved')
        self.assertEqual(owned_done.read_text(), 'saved')
        for pid in pids:
            info = MODULE._process(pid)
            self.assertTrue(info is None or info['state'] in ('Z', 'X'))

    def test_ctrl_c_to_client_cleans_the_session(self):
        marker = self.directory / 'ready'
        code = ('import pathlib, signal, time\n'
                'signal.signal(signal.SIGINT, lambda *a: exit(0))\n'
                'pathlib.Path(%r).write_text("ready")\n'
                'while True: time.sleep(.05)\n' % str(marker))
        runner = self.launch(code)
        wait_until(marker.exists)
        primary = MODULE._record(self.token)['groups'][0]
        runner.send_signal(signal.SIGINT)
        self.assertEqual(runner.wait(timeout=5), 130)
        info = MODULE._process(primary['pid'])
        self.assertTrue(info is None or info['state'] in ('Z', 'X'))

    def test_changed_start_time_refuses_to_signal_external_process(self):
        external = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'],
                                    start_new_session=True)
        try:
            identity = MODULE._identity(external.pid, 'external')
            identity['starttime'] += 1
            with self.assertRaisesRegex(RuntimeError, 'identity changed'):
                MODULE._terminate([identity], grace=0)
            self.assertIsNone(external.poll())
        finally:
            os.killpg(external.pid, signal.SIGTERM)
            external.wait(timeout=5)

    def test_term_escalation_is_bounded_for_an_int_ignoring_child(self):
        marker = self.directory / 'ready'
        process = subprocess.Popen(
            [
                sys.executable,
                '-c',
                'import pathlib,signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); '
                'pathlib.Path(%r).touch(); time.sleep(30)' % str(marker),
            ],
            start_new_session=True,
        )
        try:
            wait_until(marker.exists)
            started = time.monotonic()
            MODULE._terminate([MODULE._identity(process.pid, 'test')], grace=0.05)
            self.assertLess(time.monotonic() - started, 4)
            self.assertEqual(process.wait(timeout=5), -signal.SIGTERM)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)

    def test_exited_leader_does_not_leave_an_owned_descendant(self):
        ready, release, finalized = [self.directory /
                                     name for name in ('child_pid', 'release', 'saved')]
        descendant = (
            'import os,pathlib,signal,time\n'
            'signal.signal(signal.SIGINT,lambda *a: (pathlib.Path(%r).touch(),exit(0)))\n'
            'pathlib.Path(%r).write_text(str(os.getpid()))\n'
            'while True: time.sleep(.05)\n' % (str(finalized), str(ready))
        )
        leader_code = (
            'import pathlib,subprocess,sys,time\n'
            'subprocess.Popen([sys.executable,"-c",%r])\n'
            'while not pathlib.Path(%r).exists(): time.sleep(.01)\n'
            % (descendant, str(release))
        )
        environment = os.environ.copy()
        environment['STEREO_JOB_TOKEN'] = self.token
        leader = subprocess.Popen([sys.executable, '-c', leader_code], env=environment,
                                  start_new_session=True)
        identity = MODULE._identity(leader.pid, 'orphan test', self.token)
        try:
            wait_until(ready.exists)
            release.touch()
            leader.wait(timeout=5)
            self.assertIsNone(MODULE._process(leader.pid))
            self.assertTrue(MODULE._matches(identity))
            MODULE._terminate([identity], grace=0.2)
            self.assertTrue(finalized.exists())
            child = MODULE._process(int(ready.read_text()))
            self.assertTrue(child is None or child['state'] in ('Z', 'X'))
        finally:
            if leader.poll() is None:
                os.killpg(leader.pid, signal.SIGKILL)
                leader.wait(timeout=5)
            elif MODULE._members(identity):
                os.killpg(identity['pgid'], signal.SIGKILL)

    def fake_validation_commands(self):
        binary = self.directory / 'bin'
        binary.mkdir()
        for name, content in {
            'rosrun': (
                'import os,pathlib,signal,time\n'
                'signal.signal(signal.SIGINT,lambda *a: exit(0))\n'
                'pathlib.Path(os.environ["FAKE_VIEWER_PID"]).write_text(str(os.getpid()))\n'
                'while True: time.sleep(.05)\n'
            ),
            'rosbag': (
                'import json,os,pathlib,sys\n'
                'pathlib.Path(os.environ["FAKE_PLAYER_ARGS"]).write_text('
                'json.dumps(sys.argv[1:]))\n'
            ),
            'roscore': 'raise SystemExit("an existing master must never be replaced")\n',
        }.items():
            program = binary / name
            program.write_text('#!' + sys.executable + '\n' + content)
            program.chmod(0o700)
        environment = os.environ.copy()
        environment.update(PATH=str(binary) + os.pathsep + environment.get('PATH', ''),
                           FAKE_VIEWER_PID=str(self.directory / 'viewer_pid'),
                           FAKE_PLAYER_ARGS=str(self.directory / 'player_args'))
        return environment

    def test_validation_reuses_master_and_keeps_window_after_playback(self):
        environment = self.fake_validation_commands()
        bag, cam, target = [self.directory /
                            name for name in ('input.bag', 'cam.yaml', 'target.yaml')]
        bag.touch()
        target.touch()
        cam.write_text('cam0:\n  rostopic: /test/left\ncam1:\n  rostopic: /test/right\n')
        code = self.load_code() + (
            'job._master_ready=lambda uri: True\n'
            'sys.exit(job.validate(%r,%r,%r))\n' % (str(bag), str(cam), str(target))
        )
        runner = self.launch(code, environment)
        viewer_file, player_file = self.directory / 'viewer_pid', self.directory / 'player_args'
        wait_until(lambda: viewer_file.exists() and player_file.exists())
        time.sleep(0.2)
        self.assertIsNone(runner.poll(), 'playback completion must leave the viewer running')
        roles = [group['role'] for group in MODULE._record(self.token)['groups']]
        self.assertNotIn('roscore', roles)
        arguments = json.loads(player_file.read_text())
        self.assertIn('--wait-for-subscribers', arguments)
        self.assertEqual(arguments[arguments.index('-r') + 1], '0.5')
        self.assertEqual(arguments[arguments.index('--topics') + 1:],
                         ['/test/left', '/test/right'])
        # Closing only the owned viewer finishes validation without stopping a master.
        os.kill(int(viewer_file.read_text()), signal.SIGINT)
        self.assertEqual(runner.wait(timeout=5), 0)

    def test_master_start_failure_does_not_launch_viewer_or_retry(self):
        environment = self.fake_validation_commands()
        attempts = self.directory / 'master_attempts'
        master = self.directory / 'bin/roscore'
        master.write_text('#!' + sys.executable + '\n'
                          'import pathlib\n'
                          'p=pathlib.Path(%r)\n'
                          'with p.open("a") as output: output.write("attempt\\n")\n'
                          'raise SystemExit(2)\n' % str(attempts))
        environment['ROS_MASTER_URI'] = 'http://127.0.0.1:11311'
        bag, cam, target = [self.directory /
                            name for name in ('input.bag', 'cam.yaml', 'target.yaml')]
        bag.touch()
        target.touch()
        cam.write_text('cam0:\n  rostopic: /test/left\ncam1:\n  rostopic: /test/right\n')
        code = self.load_code() + (
            'job._master_ready=lambda uri: False\n'
            'sys.exit(job.validate(%r,%r,%r))\n' % (str(bag), str(cam), str(target))
        )
        runner = self.launch(code, environment)
        self.assertEqual(runner.wait(timeout=5), 1)
        self.assertEqual(attempts.read_text(), 'attempt\n')
        self.assertFalse((self.directory / 'viewer_pid').exists())
        self.assertFalse((self.directory / 'player_args').exists())
        self.assertEqual(MODULE._record(self.token)['state'], 'finished')

    def test_stopping_job_rejects_a_new_group_before_command_exec(self):
        attempted = self.directory / 'attempted'
        launched = self.directory / 'forbidden_launch'
        code = self.load_code() + (
            'token=os.environ["STEREO_JOB_TOKEN"]\n'
            'job._record(token,update=lambda d: d.update(state="stopping"))\n'
            'try:\n'
            ' job._spawn_owned(token,"late",[sys.executable,"-c",%r])\n'
            'except RuntimeError:\n'
            ' pathlib.Path(%r).write_text("refused")\n' % (
                'import pathlib; pathlib.Path(%r).touch()' % str(launched), str(attempted)))
        self.assertEqual(self.launch(code).wait(timeout=5), 0)
        self.assertEqual(attempted.read_text(), 'refused')
        self.assertFalse(launched.exists())

    def test_invalid_tokens_and_complex_yaml_are_rejected(self):
        for token in ('../escape', '', 'a/b', 'a b'):
            with self.assertRaises(ValueError):
                MODULE._token_path(token)
        cam = self.directory / 'cam.yaml'
        cam.write_text('cam0:\n  rostopic: *alias\ncam1:\n  rostopic: /cam1/image_raw\n')
        with self.assertRaises(ValueError):
            MODULE._image_topics(cam)


if __name__ == '__main__':
    unittest.main()
