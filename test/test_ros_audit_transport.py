# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Explicit isolated ROS transport test using synthetic messages, never hardware."""

import importlib.util
from pathlib import Path
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
SPEC = importlib.util.spec_from_file_location('ros_audit', SCRIPTS / 'u2sc132_ros_audit.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class AuditTransportTests(unittest.TestCase):
    """Verify real callbacks, exact anomalies, and absence of online SI publication."""

    def test_records_twenty_actual_driver_messages_without_synthetic_duplicates(self):
        """Receive the real topic and preserve its mapped clock and SI payload."""
        with tempfile.TemporaryDirectory() as directory:
            context = Context()
            context.init(domain_id=222)
            archive = MODULE.Archive(Path(directory), 'icm45686-reset-defaults', driver_imu=True)
            observer = MODULE.make_observer(archive, context)
            source = rclpy.create_node('fake_online_imu_source', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(observer)
            executor.add_node(source)
            qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
            raw = source.create_publisher(String, '/camera/vendor_metadata', qos)
            imu = source.create_publisher(Imu, '/camera/imu/data_raw', qos)

            def wait(condition):
                until = time.monotonic() + 3
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=0.01)
                    if condition():
                        return True
                return False

            try:
                self.assertTrue(wait(lambda: raw.get_subscription_count() == 1 and
                                     imu.get_subscription_count() == 1))
                text = String()
                text.data = '$FID-1 expTime-1 PTS-1.000000 $' + ''.join(
                    f'$1.{index * 1500:06d},82,0,0,0,0,1024,20$\n' for index in range(20))
                raw.publish(text)
                for index in range(20):
                    message = Imu()
                    message.header.stamp.sec = 200
                    message.header.stamp.nanosec = index * 1500000
                    message.linear_acceleration.z = 12.5
                    imu.publish(message)
                self.assertTrue(wait(lambda: archive.counts['si_samples'] == 20 and
                                     archive.counts['raw_batches'] == 1))
                self.assertEqual(archive.imu.counts['samples'], 20)
                self.assertEqual(archive.driver_imu_timing.counts['samples'], 20)
                self.assertEqual(archive.messages['/camera/imu/data_raw'], 20)
            finally:
                executor.remove_node(observer)
                executor.remove_node(source)
                observer.destroy_node()
                source.destroy_node()
                executor.shutdown()
                context.shutdown()
                archive.close()

    def test_receives_three_image_streams_and_preserves_every_raw_sample(self):
        """Only tiny metadata records and SI copies enter the bag."""
        with tempfile.TemporaryDirectory() as directory:
            context = Context()
            context.init(domain_id=222)
            archive = MODULE.Archive(Path(directory), 'icm45686-reset-defaults')
            observer = MODULE.make_observer(archive, context)
            source = rclpy.create_node('fake_camera_source', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(observer)
            executor.add_node(source)
            raw = source.create_publisher(
                String, '/camera/vendor_metadata', qos_profile_sensor_data)
            images = {name: source.create_publisher(Image, topic, qos_profile_sensor_data)
                      for name, topic in [('left', '/cam0/image_raw'),
                                          ('right', '/cam1/image_raw'),
                                          ('color', '/cam0/image_color')]}

            def wait(condition):
                until = time.monotonic() + 3
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=0.01)
                    if condition():
                        return True
                return False

            try:
                self.assertTrue(wait(lambda: raw.get_subscription_count() == 1 and
                                     all(pub.get_subscription_count() == 1
                                         for pub in images.values())))
                for index in range(3):
                    message = String()
                    stamp = ['1.003333', '1.003333', '1.000000'][index]
                    message.data = (f'$FID-{index+1} expTime-61 PTS-1.000000 $$'
                                    f'{stamp},82,0,-82,0,0,1024,2528$\n')
                    raw.publish(message)
                    for name, publisher in images.items():
                        image = Image()
                        image.width, image.height = 2, 1
                        image.encoding = 'bgr8' if name == 'color' else 'mono8'
                        image.step = 6 if name == 'color' else 2
                        image.header.stamp.sec = 100 if index == 0 else 99
                        image.data = [index] * image.step
                        publisher.publish(image)
                    self.assertTrue(wait(lambda: archive.counts['raw_batches'] == index + 1 and
                                         all(state.counts['frames'] == index + 1
                                             for state in archive.images.values())))
                self.assertEqual(archive.counts['si_samples'], 3)
                self.assertEqual(archive.imu.counts['duplicate'], 1)
                self.assertEqual(archive.imu.counts['regression'], 1)
                for state in archive.images.values():
                    self.assertEqual(state.counts['regression'], 1)
                    self.assertEqual(state.counts['duplicate'], 1)
                self.assertEqual(source.count_publishers('/camera/imu/data_raw'), 0)
            finally:
                executor.remove_node(observer)
                executor.remove_node(source)
                observer.destroy_node()
                source.destroy_node()
                executor.shutdown()
                context.shutdown()
                archive.close()


if __name__ == '__main__':
    unittest.main()
