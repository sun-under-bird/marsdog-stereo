#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""
Write deterministic uniform ROS2 IMU for offline container smoke testing.

Run with /opt/rosbags/bin/python in kalibr_ros2. Synthetic three-hour timestamps
are generated quickly; this is not a camera capture or a sensor calibration.
"""

import argparse
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore


def write_bag(path):
    store = get_typestore(Stores.ROS2_HUMBLE)
    types = store.types
    stamp_type = types['builtin_interfaces/msg/Time']
    header_type = types['std_msgs/msg/Header']
    vector_type = types['geometry_msgs/msg/Vector3']
    quaternion_type = types['geometry_msgs/msg/Quaternion']
    imu_type = types['sensor_msgs/msg/Imu']
    rng = np.random.default_rng(45686)
    count = 108001
    walk = np.cumsum(rng.normal(size=(count, 6)), axis=0) * np.array(
        [2e-5] * 3 + [2e-4] * 3)
    noise = rng.normal(size=(count, 6)) * np.array([1e-3] * 3 + [1e-2] * 3)
    values = walk + noise + np.array([0, 0, 0, 0, 0, 9.80665])
    covariance = np.zeros(9, dtype=np.float64)
    with Writer(Path(path), version=9) as writer:
        connection = writer.add_connection('/camera/imu/data_raw', 'sensor_msgs/msg/Imu',
                                           typestore=store)
        for index in range(count):
            stamp = 1700000002300000000 + index * 100000000
            seconds, nanos = divmod(stamp, 1000000000)
            msg = imu_type(header_type(stamp_type(seconds, nanos), 'imu'),
                           quaternion_type(0., 0., 0., 1.), covariance,
                           vector_type(*values[index, :3]), covariance,
                           vector_type(*values[index, 3:]), covariance)
            writer.write(connection, stamp - 2300000000,
                         store.serialize_cdr(msg, 'sensor_msgs/msg/Imu'))
    print('Synthetic: %s samples, 10800 seconds, 10 Hz; no hardware.' % count)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output')
    write_bag(parser.parse_args().output)
