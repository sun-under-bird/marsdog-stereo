# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Synthetic DDS and finalized bag verification, localhost domain 224, no hardware."""

import importlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String

os.environ['ROS_LOCALHOST_ONLY'] = '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
stability = importlib.import_module('u2sc132_data_stability')


class StabilityTransportTests(unittest.TestCase):
    def test_actual_callbacks_and_offline_bag_preserve_faults_and_info(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            context = Context()
            context.init(domain_id=224)
            analysis = stability.Analysis()
            archive = stability.StabilityArchive(output, analysis)
            node = stability.make_stability_observer(archive, context)
            source = rclpy.create_node('synthetic_stability_source', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            executor.add_node(source)
            publications = {}
            for topic, message_type in [('/camera/vendor_metadata', String),
                                        (stability.IMU_TOPIC, Imu),
                                        ('/cam0/image_raw', Image), ('/cam1/image_raw', Image),
                                        ('/cam0/image_color', Image),
                                        ('/cam0/camera_info', CameraInfo),
                                        ('/cam1/camera_info', CameraInfo),
                                        ('/camera/diagnostics', DiagnosticArray)]:
                publications[topic] = source.create_publisher(
                    message_type, topic, qos_profile_sensor_data)

            def wait(condition):
                until = time.monotonic() + 5
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=.01)
                    if condition():
                        return True
                return False

            try:
                self.assertTrue(wait(lambda: all(
                    pub.get_subscription_count() == 1 for pub in publications.values())))
                self.assertEqual(node.count_publishers(stability.IMU_TOPIC), 1)
                raw = String()
                raw.data = ('$FID-1 expTime-100 PTS-1.000000$'
                            '1.000000,1,2,3,4,5,6,20$1.000000,1,2,3,4,5,6,20$'
                            '1.006600,1,2,3,4,5,6,21$')
                publications['/camera/vendor_metadata'].publish(raw)
                for index in range(3):
                    imu = Imu()
                    imu.header.stamp.sec = 100
                    imu.header.stamp.nanosec = 0 if index < 2 else 6600000
                    imu.header.frame_id = 'camera_imu_frame'
                    imu.linear_acceleration.z = 9.8
                    imu.orientation_covariance[0] = -1
                    publications[stability.IMU_TOPIC].publish(imu)
                for side, prefix in [('right', '/cam1'), ('left', '/cam0')]:
                    image = Image()
                    image.header.stamp.sec = 100
                    image.header.frame_id = prefix[1:]
                    image.width, image.height, image.step, image.encoding = 2, 1, 2, 'mono8'
                    image.data = [10, 20]
                    publications[prefix + '/image_raw'].publish(image)
                    info = CameraInfo()
                    info.header = image.header
                    info.width, info.height = 2, 1
                    info.k = [1.] * 9
                    publications[prefix + '/camera_info'].publish(info)
                color = Image()
                color.header.stamp.sec = 100
                color.header.frame_id = 'cam0'
                color.width, color.height, color.step, color.encoding = 2, 1, 6, 'bgr8'
                color.data = [10, 20, 30, 40, 50, 60]
                publications['/cam0/image_color'].publish(color)
                diagnostic = DiagnosticArray()
                diagnostic.status = [DiagnosticStatus(name='synthetic_camera', values=[
                    KeyValue(key='capture_backend', value='u2sc132_usb'),
                    KeyValue(key='imu_gap_batches', value='158')])]
                publications['/camera/diagnostics'].publish(diagnostic)
                names = (*stability.PRIMARY, 'color', 'ros_imu', 'raw_imu')
                self.assertTrue(wait(lambda: all(name in analysis.streams for name in names)
                                     and archive.counts['si_samples'] == 3
                                     and analysis.counts['diagnostic_messages'] == 1))
                online = analysis.summary()
                self.assertEqual(online['pairing']['exact_four_way_groups'], 1)
                self.assertEqual(online['streams']['raw_imu']['counts']['repeated_record'], 1)
                self.assertEqual(online['streams']['ros_imu']['counts']['repeated_record'], 1)
                self.assertEqual(online['streams']['raw_imu']['counts']['gap_over_threshold'], 1)
                self.assertEqual(online['missing_required_streams'], [])
            finally:
                executor.shutdown()
                node.destroy_node()
                source.destroy_node()
                context.shutdown()
                archive.close()
            destination = output / 'offline'
            stability.analyze(SimpleNamespace(bag=output / 'imu_bag', output_dir=destination,
                                              image_fps=15, imu_gap_ms=5))
            offline = json.loads((destination / 'summary.json').read_text())
            self.assertEqual(offline['streams'], online['streams'])
            self.assertEqual(offline['pairing'], online['pairing'])
            self.assertEqual(offline['bag_actual_counts'][stability.IMU_TOPIC], 3)
            self.assertEqual(offline['bag_actual_counts'][stability.INFO_TOPIC], 2)
            self.assertNotIn('/cam0/image_raw', offline['bag_actual_counts'])


if __name__ == '__main__':
    unittest.main()
