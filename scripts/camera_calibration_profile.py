#!/usr/bin/env python3
# Copyright 2026 MarsDogPlatform contributors
# SPDX-License-Identifier: Apache-2.0
"""Select a local stereo calibration before the camera launch opens hardware."""

import argparse
import json
from pathlib import Path
import sys


_FILE_ARGUMENTS = ('left_camera_info_file', 'right_camera_info_file')
_DEFAULTS = {'image_width': '2560', 'image_height': '960', 'swap_left_right': 'true'}


def _positive_integer(value, name):
    if not value.isascii() or not value.isdigit() or int(value) <= 0:
        raise ValueError(f'{name} 必须是正整数')
    return int(value)


def _boolean(value, name):
    values = {'true': True, 'false': False}
    try:
        return values[value.lower()]
    except KeyError as error:
        raise ValueError(f'{name} 必须为 true 或 false') from error


def _existing_file(value, name):
    if not isinstance(value, str) or not value or '\n' in value or '\r' in value:
        raise ValueError(f'{name} 必须是非空且不含换行的标定文件路径')
    path = Path(value)
    if not path.is_absolute() or not path.is_file():
        raise ValueError(f'{name} 必须指向存在的绝对文件路径：{value}')
    return value


def select_arguments(launch_args, profiles_path):
    """
    Return additional launch arguments after resolving the caller's final values.

    CameraInfo matrix and resolution validation stays with the existing driver.
    This selector never reads hardware or starts a ROS process.
    """
    supplied = {}
    for argument in launch_args:
        name, separator, value = argument.partition(':=')
        if separator:
            supplied[name] = value
    effective = dict(_DEFAULTS, **supplied)
    width = _positive_integer(effective['image_width'], 'image_width')
    height = _positive_integer(effective['image_height'], 'image_height')
    if width % 2:
        raise ValueError('image_width 是左右拼接宽度，必须为偶数')
    swapped = _boolean(effective['swap_left_right'], 'swap_left_right')
    size = f'{width // 2}x{height}'
    require = [] if 'require_camera_calibration' in supplied else [
        'require_camera_calibration:=true']

    explicit = [name in supplied for name in _FILE_ARGUMENTS]
    if any(explicit):
        if not all(explicit):
            raise ValueError('手动指定标定时必须同时提供左右 camera_info 文件')
        paths = [supplied[name] for name in _FILE_ARGUMENTS]
        if paths == ['', '']:
            print('[标定] 已显式选择未标定图像采集。', file=sys.stderr)
            return []
        paths = [_existing_file(value, name) for name, value in zip(_FILE_ARGUMENTS, paths)]
        print(f'[标定] 每眼 {size}；使用手动指定的左右文件。', file=sys.stderr)
        return require

    path = Path(profiles_path)
    if not path.exists():
        print(f'[标定] 尚未配置本地标定档案：{path}；沿用未标定启动。', file=sys.stderr)
        return []
    config = json.loads(path.read_text(encoding='utf-8'))
    if (not isinstance(config, dict) or type(config.get('version')) is not int
            or config['version'] != 1 or not isinstance(config.get('profiles'), dict)):
        raise ValueError('本地标定档案必须包含 version: 1 和 profiles 对象')
    profile = config['profiles'].get(size)
    if not isinstance(profile, dict):
        raise ValueError(f'每眼 {size} 没有对应标定；请提供成对标定文件或登记该分辨率')
    if type(profile.get('swap_left_right')) is not bool:
        raise ValueError(f'每眼 {size} 标定档案缺少布尔 swap_left_right')
    if profile['swap_left_right'] != swapped:
        raise ValueError(f'每眼 {size} 的左右顺序与标定不一致；请匹配 swap_left_right')
    paths = [_existing_file(profile.get(name), name) for name in _FILE_ARGUMENTS]
    print(f'[标定] 每眼 {size}；自动选择：', file=sys.stderr)
    for name, value in zip(_FILE_ARGUMENTS, paths):
        print(f'[标定] {name}：{value}', file=sys.stderr)
    return [f'{name}:={value}' for name, value in zip(_FILE_ARGUMENTS, paths)] + require


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profiles', type=Path, required=True)
    parser.add_argument('launch_args', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    launch_args = args.launch_args
    if launch_args[:1] == ['--']:
        launch_args = launch_args[1:]
    try:
        arguments = select_arguments(launch_args, args.profiles)
    except (OSError, ValueError) as error:
        print(f'[标定失败] {error}', file=sys.stderr)
        return 1
    for argument in arguments:
        print(argument)
    return 0


if __name__ == '__main__':
    sys.exit(main())
