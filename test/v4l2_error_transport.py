# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Opt-in localhost ROS tests using a missing file path, never camera hardware."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import unittest

from ament_index_python.packages import get_package_prefix


class MissingCamera:
    """Run only the owned node, with an explicitly nonexistent device path."""

    def __init__(self, directory, stop_on_error):
        self.device = Path(directory) / 'missing-video-device'
        if self.device.exists():
            raise RuntimeError('synthetic missing-device path unexpectedly exists')
        binary = (Path(get_package_prefix('stereo_v4l2_camera')) / 'lib' /
                  'stereo_v4l2_camera' / 'stereo_v4l2_direct_node')
        if not binary.is_file():
            raise RuntimeError('build and load the camera package before transport tests')
        environment = os.environ.copy()
        environment.update(
            ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='228', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
            RCUTILS_COLORIZED_OUTPUT='0',
            FASTRTPS_DEFAULT_PROFILES_FILE=str(
                Path(__file__).resolve().parents[1] / 'config' / 'fastdds_camera_local.xml'),
        )
        command = [str(binary), '--ros-args', '--log-level', 'stereo_v4l2_direct_node:=debug',
                   '-p', f'video_device:={self.device}',
                   '-p', 'image_width:=8', '-p', 'image_height:=4',
                   '-p', 'apply_camera_controls:=false',
                   '-p', 'reconnect_delay_ms:=20',
                   '-p', f'usb_stop_on_error:={str(stop_on_error).lower()}']
        self.condition = threading.Condition()
        self.lines = []
        self.finished = False
        self.process = subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, env=environment,
        )
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        """Drain child output so error reporting cannot block the owned process."""
        try:
            for line in self.process.stdout:
                with self.condition:
                    self.lines.append(line)
                    self.condition.notify_all()
        finally:
            with self.condition:
                self.finished = True
                self.condition.notify_all()

    def attempts(self):
        """Count only failures referring to the synthetic device path."""
        return sum(f'[采集尝试] 打开 {self.device}' in line for line in self.lines)

    def wait_attempts(self, count):
        """Wait for bounded progress or an unexpected child exit."""
        with self.condition:
            self.condition.wait_for(lambda: self.attempts() >= count or self.finished, timeout=5)
            return self.attempts() >= count

    def wait_for_retry(self):
        """Observe several configured retry periods without polling the filesystem."""
        with self.condition:
            return self.condition.wait_for(
                lambda: self.attempts() > 1 or self.finished, timeout=0.25)

    def output(self):
        """Return bounded failure context."""
        with self.condition:
            return ''.join(self.lines[-30:])

    def close(self):
        """Stop only the process this test created."""
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        self.reader.join(timeout=1)
        self.process.stdout.close()


class V4l2ErrorTransportTests(unittest.TestCase):
    """Distinguish opt-in first-error stop from unchanged default reconnect."""

    def test_stop_flag_prevents_another_open_after_first_failure(self):
        with tempfile.TemporaryDirectory(prefix='synthetic-v4l2-') as directory:
            camera = MissingCamera(directory, True)
            try:
                self.assertTrue(camera.wait_attempts(1), camera.output())
                self.assertFalse(camera.wait_for_retry(), camera.output())
                self.assertEqual(camera.attempts(), 1)
                self.assertIsNone(camera.process.poll(), camera.output())
                self.assertIn('V4L2 打开失败，采集已停止', camera.output())
            finally:
                camera.close()

    def test_original_false_flag_still_reconnects(self):
        with tempfile.TemporaryDirectory(prefix='synthetic-v4l2-') as directory:
            camera = MissingCamera(directory, False)
            try:
                self.assertTrue(camera.wait_attempts(2), camera.output())
                self.assertIsNone(camera.process.poll(), camera.output())
            finally:
                camera.close()


if __name__ == '__main__':
    unittest.main()
