# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Pure tests: synthetic bags and local child processes; no ROS, USB or Docker."""

from __future__ import annotations

import importlib.util
from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import signal
import sqlite3
import struct
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch


def _load_module():
    source = Path(os.environ.get(
        "STEREO_CALIBRATE_MODULE",
        str(Path(__file__).resolve().parents[1] / "scripts" / "stereo_calibrate.py"),
    ))
    spec = importlib.util.spec_from_file_location("stereo_calibrate", source)
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load {source}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


calib = _load_module()
DOMAIN_ERRORS = (ValueError, RuntimeError)


def image_cdr(stamp_ns, *, frame_id="camera/cam0_optical_frame", width=640,
              height=480, encoding="mono8", step=None, pixels=None):
    """Serialize the public sensor_msgs/Image IDL, independently of the parser."""
    body = bytearray()

    def aligned_u32(value, signed=False):
        body.extend(b"\0" * (-len(body) % 4))
        body.extend(struct.pack("<i" if signed else "<I", value))

    def cdr_string(value):
        encoded = value.encode("utf-8") + b"\0"
        aligned_u32(len(encoded))
        body.extend(encoded)

    seconds, nanoseconds = divmod(stamp_ns, 1_000_000_000)
    aligned_u32(seconds, signed=True)
    aligned_u32(nanoseconds)
    cdr_string(frame_id)
    aligned_u32(height)
    aligned_u32(width)
    cdr_string(encoding)
    body.append(0)  # is_bigendian
    row_step = width if step is None else step
    aligned_u32(row_step)
    data = bytes(row_step * height) if pixels is None else pixels
    aligned_u32(len(data))
    body.extend(data)
    return b"\x00\x01\x00\x00" + body


def write_bag(directory, left, right):
    """Create a ROS2 SQLite bag; lists contain header stamps or Image BLOBs."""
    directory.mkdir(parents=True)
    database = directory / "test_0.db3"
    with sqlite3.connect(database) as connection:
        connection.executescript("""
            CREATE TABLE topics (
                id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,
                serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL
            );
            CREATE TABLE messages (
                id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,
                timestamp INTEGER NOT NULL, data BLOB NOT NULL
            );
        """)
        for topic_id, name in [(1, "/cam0/image_raw"), (2, "/cam1/image_raw")]:
            connection.execute("INSERT INTO topics VALUES (?, ?, ?, ?, ?)",
                               (topic_id, name, "sensor_msgs/msg/Image", "cdr", ""))
        receipt_time = 10_000_000_000
        for index in range(max(len(left), len(right))):
            for topic_id, frames in [(1, left), (2, right)]:
                if index >= len(frames):
                    continue
                item = frames[index]
                blob = item if isinstance(item, bytes) else image_cdr(
                    item, frame_id="cam0" if topic_id == 1 else "camera/cam1_optical_frame")
                # Paired images deliberately have different receipt timestamps.
                receipt_time += 1_000_000
                connection.execute(
                    "INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)",
                    (topic_id, receipt_time, blob),
                )
    (directory / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n"
        "  version: 5\n"
        "  storage_identifier: sqlite3\n"
        "  relative_file_paths: [test_0.db3]\n"
        f"  message_count: {len(left) + len(right)}\n"
    )
    return directory


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="stereo-session-test-")
        self.base = Path(self.temporary.name)
        self.root = self.base / "data"
        self.root.mkdir()
        self.addCleanup(self.temporary.cleanup)

    def test_relative_and_absolute_run_have_same_host_and_container_paths(self):
        relative = Path("u2sc132") / "stereo_01"
        for candidate in [relative, self.root / relative]:
            with self.subTest(candidate=candidate):
                session = calib.Session(self.root, candidate)
                self.assertEqual(session.host, self.root / relative)
                self.assertEqual(session.container, "/data/u2sc132/stereo_01")

    def test_parent_traversal_and_absolute_path_outside_data_are_rejected(self):
        for candidate in [Path("../outside"), self.base / "outside",
                          self.root / "u2sc132" / ".." / ".." / "outside"]:
            with self.subTest(candidate=candidate):
                with self.assertRaises(DOMAIN_ERRORS):
                    calib.Session(self.root, candidate)

    def test_symlink_cannot_escape_data_directory(self):
        outside = self.base / "outside"
        outside.mkdir()
        (self.root / "escape").symlink_to(outside, target_is_directory=True)
        with self.assertRaises(DOMAIN_ERRORS):
            calib.Session(self.root, Path("escape/new_run"))

    def test_new_runs_are_unique_and_preserve_existing_bags_and_results(self):
        previous = self.root / "u2sc132" / "stereo_20261118_01"
        previous.mkdir(parents=True)
        original = {
            "stereo.bag": b"retained raw training bag",
            "verify.bag": b"retained independent bag",
            "stereo-camchain.yaml": b"retained calibration",
            "stereo-results-cam.txt": b"retained fit results",
            "stereo-report-cam.pdf": b"retained report",
            "left.yaml": b"retained left camera info",
            "right.yaml": b"retained right camera info",
        }
        for name, data in original.items():
            (previous / name).write_bytes(data)
        first = calib.create_run(self.root, tag_spacing=0.5)
        (first.host / "stereo.bag").write_bytes(b"first new run")
        second = calib.create_run(self.root, tag_spacing=0.5)
        self.assertNotEqual(first.host, second.host)
        self.assertNotEqual(first.host, previous)
        self.assertTrue(first.host.is_dir())
        self.assertTrue(second.host.is_dir())
        self.assertEqual((first.host / "stereo.bag").read_bytes(), b"first new run")
        for name, data in original.items():
            self.assertEqual((previous / name).read_bytes(), data, name)
        target = {}
        for line in (first.host / "target.yaml").read_text().splitlines():
            if ":" in line and not line.lstrip().startswith("#"):
                name, value = line.split(":", 1)
                target[name.strip()] = value.split("#", 1)[0].strip()
        self.assertEqual(target["target_type"], "aprilgrid")
        self.assertEqual(int(target["tagCols"]), 6)
        self.assertEqual(int(target["tagRows"]), 4)
        self.assertAlmostEqual(float(target["tagSize"]), 0.03)
        self.assertAlmostEqual(float(target["tagSpacing"]), 0.5)


class BagVerificationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="stereo-bag-test-")
        self.base = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)

    def test_pairs_are_checked_by_header_stamp_not_record_receipt_time(self):
        stamps = [1_250_000_000, 1_316_666_667, 1_383_333_334]
        bag = write_bag(self.base / "valid", stamps, stamps)
        calib.verify_ros2_bag(bag)

    def test_equal_frame_counts_with_different_header_stamps_are_rejected(self):
        bag = write_bag(self.base / "wrong_stamps", [1_000_000_001, 1_000_000_002],
                        [1_000_000_001, 1_000_000_003])
        with self.assertRaises(DOMAIN_ERRORS):
            calib.verify_ros2_bag(bag)

    def test_duplicate_and_decreasing_header_stamps_are_rejected(self):
        for name, stamps in [("duplicate", [1_000_000_001, 1_000_000_001]),
                             ("decreasing", [1_000_000_002, 1_000_000_001])]:
            with self.subTest(name=name):
                bag = write_bag(self.base / name, stamps, stamps)
                with self.assertRaises(DOMAIN_ERRORS):
                    calib.verify_ros2_bag(bag)

    def test_wrong_image_geometry_and_encoding_are_rejected(self):
        for name, options in [("width", {"width": 1280}),
                              ("height", {"height": 400}),
                              ("encoding", {"encoding": "rgb8", "step": 1920}),
                              ("step", {"step": 641})]:
            with self.subTest(name=name):
                blob = image_cdr(1_000_000_001, **options)
                bag = write_bag(self.base / name, [blob], [blob])
                with self.assertRaises(DOMAIN_ERRORS):
                    calib.verify_ros2_bag(bag)

    def test_empty_bag_and_missing_eye_are_rejected(self):
        for name, left, right in [("empty", [], []),
                                  ("missing_left", [], [1_000_000_001]),
                                  ("missing_right", [1_000_000_001], [])]:
            with self.subTest(name=name):
                bag = write_bag(self.base / name, left, right)
                with self.assertRaises(DOMAIN_ERRORS):
                    calib.verify_ros2_bag(bag)

    def test_zero_header_stamp_and_truncated_pixel_data_are_rejected(self):
        for name, blob in [("zero", image_cdr(0)),
                           ("truncated", image_cdr(1_000_000_001, pixels=b"short"))]:
            with self.subTest(name=name):
                bag = write_bag(self.base / name, [blob], [blob])
                with self.assertRaises(DOMAIN_ERRORS):
                    calib.verify_ros2_bag(bag)

    def test_high_resolution_requires_matching_explicit_configuration(self):
        frames = [image_cdr(stamp, width=1280, height=960)
                  for stamp in (1_000_000_001, 1_033_333_334)]
        bag = write_bag(self.base / 'high_resolution', frames, frames)
        self.assertEqual(calib.verify_ros2_bag(bag, (1280, 960)), 2)
        with self.assertRaises(DOMAIN_ERRORS):
            calib.verify_ros2_bag(bag)

    def test_high_resolution_keeps_format_and_pair_checks_strict(self):
        valid = image_cdr(1_000_000_001, width=1280, height=960)
        for name, options in [('wrong_eye', {'width': 640}),
                              ('encoding', {'encoding': 'rgb8', 'step': 3840}),
                              ('step', {'step': 1281}), ('truncated', {'pixels': b'short'})]:
            with self.subTest(name=name):
                values = dict(width=1280, height=960)
                values.update(options)
                wrong = image_cdr(1_000_000_001, **values)
                bag = write_bag(self.base / name, [valid], [wrong])
                with self.assertRaises(DOMAIN_ERRORS):
                    calib.verify_ros2_bag(bag, (1280, 960))
        mixed = write_bag(self.base / 'mixed',
                          [valid, image_cdr(1_033_333_334)],
                          [valid, image_cdr(1_033_333_334)])
        with self.assertRaises(DOMAIN_ERRORS):
            calib.verify_ros2_bag(mixed, (1280, 960))


_PROCESS_HELPER = r'''
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

mode, directory = sys.argv[1], Path(sys.argv[2])
stop = False

def request_stop(signum, frame):
    global stop
    stop = True

if mode.startswith("leaf"):
    signal.signal(signal.SIGINT, signal.SIG_IGN if mode == "leaf-stubborn" else request_stop)
    if mode == "leaf-stubborn":
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    (directory / "leaf.pid").write_text(str(os.getpid()))
    (directory / "leaf.ready").write_text("ready")
    while not stop:
        time.sleep(0.01)
    (directory / "leaf.finalized").write_text("saved")
else:
    signal.signal(signal.SIGINT, request_stop)
    leaf_mode = "leaf-stubborn" if mode == "parent-early-exit" else "leaf"
    child = subprocess.Popen([sys.executable, __file__, leaf_mode, str(directory)])
    (directory / "parent.ready").write_text("ready")
    while not stop:
        time.sleep(0.01)
    if mode != "parent-early-exit":
        child.wait(timeout=5)
    (directory / "metadata.finalized").write_text("saved")
'''


@unittest.skipUnless(os.name == "posix", "Process-group cleanup requires POSIX")
class ManagedProcessTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="stereo-process-test-")
        self.base = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.helper = self.base / "process_helper.py"
        self.helper.write_text(_PROCESS_HELPER)

    def start_process(self, mode):
        process = calib.ManagedProcess(
            [sys.executable, str(self.helper), mode, str(self.base)],
            log=self.base / "process.log",
        )
        self.addCleanup(self.cleanup_group, process)
        self.wait_until(lambda: (self.base / "parent.ready").exists()
                        and (self.base / "leaf.ready").exists())
        return process

    @staticmethod
    def cleanup_group(process):
        try:
            os.killpg(process.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.proc.wait(timeout=5)

    def wait_until(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.01)
        self.fail("Local fake process did not reach the expected state")

    @staticmethod
    def process_is_running(pid):
        # PID 1 in containers may retain zombies; zombies cannot access hardware.
        try:
            state = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0]
            return state not in {"Z", "X"}
        except FileNotFoundError:
            return False

    def test_sigint_waits_for_fake_bag_finalization_and_stops_grandchild(self):
        process = self.start_process("parent")
        leaf_pid = int((self.base / "leaf.pid").read_text())
        process.stop(timeout=5)
        self.assertEqual(process.proc.poll(), 0)
        self.assertEqual((self.base / "metadata.finalized").read_text(), "saved")
        self.assertEqual((self.base / "leaf.finalized").read_text(), "saved")
        self.assertFalse(self.process_is_running(leaf_pid))

    def test_grandchild_is_stopped_even_when_group_leader_exits_first(self):
        process = self.start_process("parent-early-exit")
        leaf_pid = int((self.base / "leaf.pid").read_text())
        process.stop(timeout=0.2)
        self.assertIsNotNone(process.proc.poll())
        self.assertEqual((self.base / "metadata.finalized").read_text(), "saved")
        self.wait_until(lambda: not self.process_is_running(leaf_pid), timeout=2)


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="stereo-workflow-test-")
        self.base = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.session = calib.create_run(self.base / "data")
        self.workflow = calib.Workflow(
            self.session, tools=self.base / "unused_tools",
            camera_script=self.base / "never_open_camera.sh",
        )
        stdout = redirect_stdout(io.StringIO())
        stdout.__enter__()
        self.addCleanup(stdout.__exit__, None, None, None)

    def high_resolution_workflow(self, external=True):
        return calib.Workflow(self.session, tools=self.base / 'unused_tools',
                              camera_script=self.base / 'never_open_camera.sh',
                              external_camera=external, image_width=1280,
                              image_height=960, framerate=30)

    def fake_start(self, workflow, *, wrong_right=False):
        def start(command, name, interactive=False):
            process = Mock()
            process.log = self.session.host / (name + '.log')
            process.proc.poll.return_value = None
            process.stop.return_value = 0
            if name.startswith('camera_ready_'):
                width = 640 if wrong_right and name.endswith('_1') else 1280
                process.log.write_text(
                    f'height: 960\nwidth: {width}\nencoding: mono8\nstep: {width}\n---\n')
            elif name.endswith('_record'):
                output = Path(command[command.index('-o') + 1])
                frames = [image_cdr(stamp, width=1280, height=960)
                          for stamp in (1_000_000_001, 1_033_333_334)]
                write_bag(output, frames, frames)
                process.log.write_text(
                    "[INFO] [rosbag2_recorder]: Recording...\n"
                    "[INFO] [rosbag2_recorder]: Subscribed to topic '/cam0/image_raw'\n"
                    "[INFO] [rosbag2_recorder]: Subscribed to topic '/cam1/image_raw'\n")
            workflow.processes.append(process)
            return process
        return start

    def test_external_high_resolution_capture_and_conversion_share_geometry(self):
        workflow = self.high_resolution_workflow()
        with patch.object(workflow, '_start', side_effect=self.fake_start(workflow)) as start, \
                patch.object(workflow, '_wait'), patch.object(workflow, '_prompt'), \
                patch.object(workflow, '_containers'), patch.object(workflow, '_container'), \
                patch.object(calib, 'verify_ros2_bag', wraps=calib.verify_ros2_bag) as verify:
            try:
                workflow.capture()
                workflow.convert()
            finally:
                workflow.close()
        self.assertIsNone(workflow.camera)
        self.assertEqual([call.args[1] for call in start.call_args_list],
                         ['camera_ready_0', 'camera_ready_1', 'stereo_record', 'verify_record'])
        self.assertEqual(verify.call_count, 4)
        self.assertTrue(all(call.args[1] == (1280, 960) for call in verify.call_args_list))
        for call in start.call_args_list:
            self.assertNotIn(str(workflow.camera_script), call.args[0])
        for process in workflow.processes:
            process.stop.assert_called()

    def test_immediate_save_waits_for_delayed_recorder_and_only_records_missing_verify(self):
        workflow = self.high_resolution_workflow()
        frames = [image_cdr(stamp, width=1280, height=960)
                  for stamp in (1_000_000_001, 1_033_333_334)]
        training = write_bag(self.session.host / 'stereo_ros2', frames, frames)
        original = (training / 'test_0.db3').read_bytes()
        child_code = r'''
import importlib.util, signal, sys, time
from pathlib import Path
time.sleep(.35)  # Reproduce the CLI startup interval before rosbag2 creates its DB.
spec = importlib.util.spec_from_file_location('recorder_fixtures', sys.argv[1])
fixtures = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixtures)
output = Path(sys.argv[2])
frames = [fixtures.image_cdr(t, width=1280, height=960)
          for t in (2_000_000_001, 2_033_333_334)]
fixtures.write_bag(output, frames, frames)
metadata = (output / 'metadata.yaml').read_text()
(output / 'metadata.yaml').unlink()
def finish(*_):
    (output / 'metadata.yaml').write_text(metadata)
    raise SystemExit(0)
signal.signal(signal.SIGINT, finish)
print("[INFO] [rosbag2_recorder]: Recording...", flush=True)
print("[INFO] [rosbag2_recorder]: Subscribed to topic '/cam0/image_raw'", flush=True)
print("[INFO] [rosbag2_recorder]: Subscribed to topic '/cam1/image_raw'", flush=True)
while True:
    time.sleep(.05)
'''

        def start(command, name, interactive=False):
            output = command[command.index('-o') + 1]
            process = calib.ManagedProcess(
                [sys.executable, '-B', '-c', child_code, str(Path(__file__).resolve()), output],
                log=workflow.logs / (name + '.log'))
            workflow.processes.append(process)
            return process
        with patch.object(workflow, '_camera_start') as camera, \
                patch.object(workflow, '_start', side_effect=start) as started, \
                patch.object(workflow, '_prompt'):
            try:
                workflow.capture()  # The save prompt returns immediately, like queued Enter.
            finally:
                workflow.close()
        camera.assert_called_once_with()
        self.assertEqual([call.args[1] for call in started.call_args_list], ['verify_record'])
        self.assertEqual(calib.verify_ros2_bag(self.session.host / 'verify_ros2', (1280, 960)), 2)
        self.assertEqual((training / 'test_0.db3').read_bytes(), original)

    def test_recorder_readiness_requires_database_recording_and_both_subscriptions(self):
        output = self.session.host / 'verify_ros2'
        write_bag(output, [1_000_000_001], [1_000_000_001])
        recorder = Mock()
        recorder.proc.poll.return_value = None
        recorder.log = self.session.host / 'verify_record.log'
        for text in (
                "[INFO] [rosbag2_recorder]: Recording...\nSubscribed to topic '/cam0/image_raw'\n",
                "Subscribed to topic '/cam0/image_raw'\nSubscribed to topic '/cam1/image_raw'\n"):
            with self.subTest(text=text):
                recorder.log.write_text(text)
                with self.assertRaisesRegex(calib.WorkflowError, '录包启动超时'):
                    self.workflow._wait_recorder_ready(recorder, output, timeout=.02)
        recorder.log.write_text("Recording...\nSubscribed to topic '/cam0/image_raw'\n"
                                "Subscribed to topic '/cam1/image_raw'\n")
        with self.assertRaisesRegex(calib.WorkflowError, '录包启动超时'):
            self.workflow._wait_recorder_ready(recorder, self.session.host / 'absent', timeout=.02)

    def test_recorder_exit_before_readiness_reports_exit_code_and_log(self):
        recorder = Mock()
        recorder.proc.poll.return_value = 2
        recorder.log = self.session.host / 'verify_record.log'
        recorder.log.write_text('specific recorder startup failure\n')
        with self.assertRaisesRegex(calib.WorkflowError, '启动完成前退出.*2') as error:
            self.workflow._wait_recorder_ready(recorder, self.session.host / 'absent')
        self.assertIn('specific recorder startup failure', str(error.exception))
        self.assertIn(str(recorder.log), str(error.exception))

    def test_camera_failure_during_recorder_startup_is_not_retried(self):
        recorder = Mock()
        recorder.proc.poll.return_value = None
        recorder.log = self.session.host / 'verify_record.log'
        recorder.log.write_text('')
        with patch.object(self.workflow, '_check_camera',
                          side_effect=calib.WorkflowError('USB failure; no reopen')) as check:
            with self.assertRaisesRegex(calib.WorkflowError, 'USB failure'):
                self.workflow._wait_recorder_ready(recorder, self.session.host / 'absent')
        check.assert_called_once_with()

    def test_interrupt_during_recorder_startup_stops_owned_recorder_without_advancing(self):
        recorder = Mock()
        recorder.proc.poll.return_value = None
        recorder.log = self.session.host / 'verify_record.log'
        recorder.log.write_text('')

        def start(*_):
            self.workflow.processes.append(recorder)
            return recorder
        with patch.object(self.workflow, '_camera_start'), \
                patch.object(self.workflow, '_start', side_effect=start) as started, \
                patch.object(self.workflow, '_prompt') as prompt, \
                patch.object(calib.time, 'sleep', side_effect=KeyboardInterrupt):
            try:
                with self.assertRaises(KeyboardInterrupt):
                    self.workflow.capture()
            finally:
                self.workflow.close()
        self.assertEqual(started.call_count, 1)
        self.assertEqual(prompt.call_count, 1)  # No save prompt until startup completes.
        recorder.stop.assert_called_once()
        self.assertFalse((self.session.host / 'stereo_ros2').exists())

    def test_external_probe_failure_or_cancel_stops_only_owned_tasks(self):
        for wrong_right in (True, False):
            with self.subTest(wrong_right=wrong_right):
                workflow = self.high_resolution_workflow()

                def prompt(message, **kwargs):
                    if not wrong_right and '正在录制' in message:
                        raise KeyboardInterrupt
                with patch.object(
                    workflow,
                    '_start',
                    side_effect=self.fake_start(workflow, wrong_right=wrong_right),
                ) as start, patch.object(workflow, '_wait'), patch.object(
                    workflow, '_prompt', side_effect=prompt
                ) as prompts:
                    try:
                        with self.assertRaises(
                            calib.WorkflowError if wrong_right else KeyboardInterrupt
                        ):
                            workflow.capture()
                    finally:
                        workflow.close()
                self.assertIsNone(workflow.camera)
                names = [call.args[1] for call in start.call_args_list]
                self.assertEqual(names, ['camera_ready_0', 'camera_ready_1'] if wrong_right
                                 else ['camera_ready_0', 'camera_ready_1', 'stereo_record'])
                if wrong_right:
                    prompts.assert_not_called()
                for process in workflow.processes:
                    process.stop.assert_called()

    def test_owned_high_resolution_camera_uses_stitched_width(self):
        workflow = self.high_resolution_workflow(external=False)
        with patch.object(calib.Path, 'glob', return_value=[]), \
                patch.object(workflow, '_start', side_effect=self.fake_start(workflow)) as start, \
                patch.object(workflow, '_wait'):
            try:
                workflow._camera_start()
            finally:
                workflow.close()
        camera_command = start.call_args_list[0].args[0]
        for option in ('image_width:=2560', 'image_height:=960',
                       'framerate:=30', 'enable_imu:=false'):
            self.assertIn(option, camera_command)

    def test_external_high_resolution_dry_run_does_not_start_any_task(self):
        output = io.StringIO()
        with patch.object(
            sys,
            'argv',
            [
                'stereo_calib',
                '--external-camera',
                '--image-width',
                '1280',
                '--image-height',
                '960',
                '--framerate',
                '30',
                '--dry-run',
            ],
        ), patch.object(calib, 'Workflow') as worker, redirect_stdout(output):
            self.assertEqual(calib.main(), 0)
        worker.assert_not_called()
        self.assertIn('1280×960', output.getvalue())
        self.assertIn('复用外部相机', output.getvalue())
        self.assertNotIn('相机启动：', output.getvalue())

    def test_existing_ros2_data_does_not_start_camera_or_recorder(self):
        for name in ["stereo_ros2", "verify_ros2"]:
            directory = self.session.host / name
            directory.mkdir()
            (directory / "retained.db3").write_bytes(b"existing recording")
        with patch.object(self.workflow, "_camera_start") as camera_start, \
                patch.object(self.workflow, "_start") as start:
            self.workflow.capture()
        camera_start.assert_not_called()
        start.assert_not_called()
        for name in ["stereo_ros2", "verify_ros2"]:
            self.assertEqual((self.session.host / name / "retained.db3").read_bytes(),
                             b"existing recording")

    def test_existing_bags_and_complete_results_are_preserved_without_processing(self):
        original = {
            "stereo.bag": b"training bag",
            "verify.bag": b"independent bag",
            "stereo-camchain.yaml": b"camera chain",
            "stereo-results-cam.txt": b"fit results",
            "stereo-report-cam.pdf": b"report",
            "left.yaml": b"left calibration",
            "right.yaml": b"right calibration",
        }
        for name, data in original.items():
            (self.session.host / name).write_bytes(data)
        with patch.object(self.workflow, "_camera_start") as camera_start, \
                patch.object(self.workflow, "_containers"), \
                patch.object(self.workflow, "_container") as container, \
                patch.object(self.workflow, "_gui") as gui:
            self.workflow.capture()
            self.workflow.convert()
            self.workflow.calibrate()
            self.workflow.export()
        camera_start.assert_not_called()
        container.assert_not_called()
        gui.assert_not_called()
        for name, data in original.items():
            self.assertEqual((self.session.host / name).read_bytes(), data, name)

    def test_partial_fit_results_are_rejected_before_gui_or_writes(self):
        for name in ["stereo-camchain.yaml", "stereo-results-cam.txt",
                     "stereo-report-cam.pdf"]:
            with self.subTest(name=name):
                existing = self.session.host / name
                existing.write_bytes(b"partial result to preserve")
                with patch.object(self.workflow, "_gui") as gui, \
                        patch.object(self.workflow, "_container") as container:
                    with self.assertRaises(calib.WorkflowError):
                        self.workflow.calibrate()
                gui.assert_not_called()
                container.assert_not_called()
                self.assertEqual(existing.read_bytes(), b"partial result to preserve")
                existing.unlink()

    def test_one_existing_camera_info_is_not_overwritten_or_completed_implicitly(self):
        for name, other in [("left.yaml", "right.yaml"), ("right.yaml", "left.yaml")]:
            with self.subTest(name=name):
                existing = self.session.host / name
                existing.write_bytes(b"camera info to preserve")
                with patch.object(self.workflow, "_container") as container:
                    with self.assertRaises(calib.WorkflowError):
                        self.workflow.export()
                container.assert_not_called()
                self.assertEqual(existing.read_bytes(), b"camera info to preserve")
                self.assertFalse((self.session.host / other).exists())
                existing.unlink()

    def test_pair_with_one_empty_camera_info_is_rejected_without_overwrite(self):
        for empty_name, valid_name in [("left.yaml", "right.yaml"),
                                       ("right.yaml", "left.yaml")]:
            with self.subTest(empty_name=empty_name):
                (self.session.host / empty_name).write_bytes(b"")
                (self.session.host / valid_name).write_bytes(b"retained camera info")
                with patch.object(self.workflow, "_container") as container:
                    with self.assertRaises(calib.WorkflowError):
                        self.workflow.export()
                container.assert_not_called()
                self.assertEqual((self.session.host / empty_name).read_bytes(), b"")
                self.assertEqual((self.session.host / valid_name).read_bytes(),
                                 b"retained camera info")
                (self.session.host / empty_name).unlink()
                (self.session.host / valid_name).unlink()

    def test_empty_existing_ros1_bag_is_rejected_without_overwrite(self):
        output = self.session.host / "stereo.bag"
        output.touch()
        with patch.object(self.workflow, "_containers"), \
                patch.object(self.workflow, "_container") as container:
            with self.assertRaises(calib.WorkflowError):
                self.workflow.convert()
        container.assert_not_called()
        self.assertEqual(output.read_bytes(), b"")

    def test_low_conversion_space_rejects_before_services_and_preserves_data(self):
        original = {}
        for name in ("stereo", "verify"):
            directory = write_bag(self.session.host / (name + "_ros2"),
                                  [1_000_000_001], [1_000_000_001])
            original[directory / "test_0.db3"] = (directory / "test_0.db3").read_bytes()
        required = sum(len(data) for data in original.values()) + 256 * 1024 * 1024
        usage = Mock(free=required - 1)
        with patch.object(calib.shutil, "disk_usage", return_value=usage) as disk_usage, \
                patch.object(self.workflow, "_containers") as containers, \
                patch.object(self.workflow, "_container") as container:
            with self.assertRaisesRegex(calib.WorkflowError, "需要至少.*当前可用"):
                self.workflow.convert()
        disk_usage.assert_called_once_with(self.session.host)
        containers.assert_not_called()
        container.assert_not_called()
        self.assertFalse(self.workflow.logs.exists())
        for path, data in original.items():
            self.assertEqual(path.read_bytes(), data)
        for name in ("stereo.bag", "verify.bag"):
            self.assertFalse((self.session.host / name).exists())

    def test_conversion_space_counts_only_missing_outputs_and_accepts_exact_budget(self):
        retained = self.session.host / "stereo.bag"
        retained.write_bytes(b"retained converted training bag")
        directory = write_bag(self.session.host / "verify_ros2",
                              [1_000_000_001], [1_000_000_001])
        required = (directory / "test_0.db3").stat().st_size + 256 * 1024 * 1024
        usage = Mock(free=required)
        with patch.object(calib.shutil, "disk_usage", return_value=usage), \
                patch.object(self.workflow, "_containers"), \
                patch.object(self.workflow, "_container") as container:
            self.workflow.convert()
        self.assertEqual(retained.read_bytes(), b"retained converted training bag")
        self.assertEqual(container.call_count, 2)
        convert_arguments = container.call_args_list[0].args[0]
        self.assertEqual(convert_arguments[convert_arguments.index("--src") + 1],
                         self.session.remote("verify_ros2"))
        self.assertNotIn("--compress", convert_arguments)

    def test_existing_ros1_pair_is_reused_without_space_check(self):
        for name in ("stereo.bag", "verify.bag"):
            (self.session.host / name).write_bytes(b"retained conversion")
        with patch.object(calib.shutil, "disk_usage") as disk_usage, \
                patch.object(self.workflow, "_containers"), \
                patch.object(self.workflow, "_container") as container:
            self.workflow.convert()
        disk_usage.assert_not_called()
        container.assert_not_called()

    def test_failed_conversion_is_attempted_once_and_never_advances_to_fitting(self):
        write_bag(self.session.host / "stereo_ros2", [1_000_000_001], [1_000_000_001])
        original = (self.session.host / "stereo_ros2" / "test_0.db3").read_bytes()
        with patch.object(self.workflow, "_containers"), patch.object(
            self.workflow,
            "_container",
            side_effect=calib.WorkflowError("synthetic converter failure"),
        ) as container, patch.object(self.workflow, "capture"), patch.object(
            self.workflow, "calibrate"
        ) as calibrate, patch.object(
            self.workflow, "validate"
        ) as validate, patch.object(
            self.workflow, "export"
        ) as export:
            with self.assertRaisesRegex(calib.WorkflowError, "synthetic converter failure"):
                self.workflow.all()
        self.assertEqual(container.call_count, 1)
        for stage in [calibrate, validate, export]:
            stage.assert_not_called()
        self.assertEqual((self.session.host / "stereo_ros2" / "test_0.db3").read_bytes(), original)
        self.assertFalse((self.session.host / "stereo.bag").exists())

    def test_usb_failure_stops_owned_processes_without_retry_or_conversion(self):
        camera = Mock()
        camera.proc.poll.return_value = None
        camera.stop.return_value = 0
        recorder = Mock()
        recorder.proc.poll.return_value = None
        recorder.stop.return_value = 0
        camera_log = self.session.host / "fake-camera.log"
        camera_log.write_text("camera started\n")

        def camera_start():
            self.workflow.camera = camera
            self.workflow.camera_log = camera_log
            self.workflow.processes.append(camera)

        def start_recorder(command, name, interactive=False):
            self.workflow.processes.append(recorder)
            return recorder

        def prompt(message, **kwargs):
            if "正在录制" in message:
                camera_log.write_text("[ERROR] LIBUSB_ERROR_IO\n")
                self.workflow._check_camera()

        with patch.object(
            self.workflow, "_camera_start", side_effect=camera_start
        ) as start_camera, patch.object(
            self.workflow, "_start", side_effect=start_recorder
        ) as start, patch.object(
            self.workflow, "_wait_recorder_ready"
        ), patch.object(
            self.workflow, "_prompt", side_effect=prompt
        ), patch.object(
            self.workflow, "convert"
        ) as convert, patch.object(
            self.workflow, "calibrate"
        ) as calibrate, patch.object(
            self.workflow, "validate"
        ) as validate, patch.object(
            self.workflow, "export"
        ) as export:
            try:
                with self.assertRaisesRegex(calib.WorkflowError, "不自动重开"):
                    self.workflow.all()
            finally:
                self.workflow.close()
        self.assertEqual(start_camera.call_count, 1)
        self.assertEqual(start.call_count, 1)
        camera.stop.assert_called()
        recorder.stop.assert_called_once()
        self.assertIsNone(self.workflow.camera)
        for stage in [convert, calibrate, validate, export]:
            stage.assert_not_called()


class CaptureMenuTests(unittest.TestCase):
    """Drive the actual CLI menus with a fake backend; never start acquisition."""

    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="stereo-menu-test-")
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name) / "data"
        self.session = calib.create_run(self.root)

    def run_cli(self, extra=(), answers=(), *, bare=False):
        arguments = ["stereo_calib", "--data-root", str(self.root)]
        if not bare:
            arguments += ["--run", str(self.session.run), "--action", "record"]
        output, errors = io.StringIO(), io.StringIO()
        with patch.object(sys, "argv", arguments + list(extra)), \
                patch.object(sys.stdin, "isatty", return_value=True), \
                patch.object(calib.os, "geteuid", return_value=1000), \
                patch("builtins.input", side_effect=answers) as prompt, \
                patch.object(calib, "Workflow", autospec=True) as worker, \
                redirect_stdout(output), redirect_stderr(errors):
            status = calib.main()
        return status, worker, prompt, output.getvalue(), errors.getvalue()

    def assert_capture_settings(self, worker, width, height, fps, external=False):
        worker.assert_called_once_with(
            self.session, calib.DEFAULT_TOOLS, calib.DEFAULT_CAMERA,
            external, width, height, fps)
        worker.return_value.capture.assert_called_once_with()
        worker.return_value.close.assert_called_once_with()

    def test_bare_cli_high_resolution_flows_through_all_menus_into_capture(self):
        # Resolution 2, existing experiment 2, first experiment 1, record stage 2.
        status, worker, prompt, output, errors = self.run_cli(
            answers=["2", "2", "1", "2"], bare=True)
        self.assertEqual(status, 0, errors)
        self.assert_capture_settings(worker, 1280, 960, 30)
        self.assertEqual(prompt.call_count, 4)
        self.assertIn("录包图像：每眼 1280×960 mono8", output)
        self.assertIn("自启相机请求 30 fps", output)

    def test_enter_keeps_original_low_resolution_default(self):
        status, worker, prompt, _, errors = self.run_cli(answers=[""])
        self.assertEqual(status, 0, errors)
        self.assert_capture_settings(worker, 640, 480, 15)
        prompt.assert_called_once_with("选择 [1]：")

    def test_explicit_geometry_and_framerate_skip_menu_and_preserve_external_mode(self):
        status, worker, prompt, _, errors = self.run_cli(extra=[
            "--image-width", "1280", "--image-height", "960", "--framerate", "12",
            "--external-camera"])
        self.assertEqual(status, 0, errors)
        self.assert_capture_settings(worker, 1280, 960, 12, external=True)
        prompt.assert_not_called()

    def test_partial_explicit_geometry_preserves_legacy_missing_values(self):
        status, worker, prompt, _, errors = self.run_cli(extra=["--image-width", "1280"])
        self.assertEqual(status, 0, errors)
        self.assert_capture_settings(worker, 1280, 480, 15)
        prompt.assert_not_called()

    def test_explicit_framerate_overrides_high_resolution_menu_preset(self):
        status, worker, prompt, _, errors = self.run_cli(
            extra=["--framerate", "10"], answers=["2"])
        self.assertEqual(status, 0, errors)
        self.assert_capture_settings(worker, 1280, 960, 10)
        prompt.assert_called_once()

    def test_invalid_selection_stops_before_selecting_session_or_starting_tasks(self):
        with patch.object(calib, "Session") as session, \
                patch.object(calib, "_select_session") as select_session:
            status, worker, _, _, errors = self.run_cli(answers=["3"])
        self.assertEqual(status, 1)
        self.assertIn("分辨率选择无效", errors)
        session.assert_not_called()
        select_session.assert_not_called()
        worker.assert_not_called()

    def test_exit_or_interrupt_before_experiment_selection_starts_no_tasks(self):
        original = (self.session.host / "target.yaml").read_bytes()
        for answers in (["0"], KeyboardInterrupt()):
            with self.subTest(answers=answers), patch.object(calib, "Session") as session, \
                    patch.object(calib, "_select_session") as select_session:
                status, worker, _, _, _ = self.run_cli(answers=answers)
            self.assertEqual(status, 130)
            session.assert_not_called()
            select_session.assert_not_called()
            worker.assert_not_called()
        self.assertEqual((self.session.host / "target.yaml").read_bytes(), original)

    def test_default_dry_run_never_prompts_or_creates_capture_logs(self):
        before = sorted(self.session.host.iterdir())
        status, worker, prompt, output, errors = self.run_cli(extra=["--dry-run"])
        self.assertEqual(status, 0, errors)
        prompt.assert_not_called()
        worker.assert_not_called()
        self.assertIn("每眼 640×480 mono8", output)
        self.assertIn("framerate:=15", output)
        self.assertEqual(sorted(self.session.host.iterdir()), before)

    def test_invalid_cli_dimensions_are_rejected_before_prompting(self):
        status, worker, prompt, _, errors = self.run_cli(extra=["--image-height", "0"])
        self.assertEqual(status, 1)
        self.assertIn("必须为正整数", errors)
        prompt.assert_not_called()
        worker.assert_not_called()


if __name__ == "__main__":
    unittest.main()
