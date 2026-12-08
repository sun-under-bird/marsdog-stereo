#!/usr/bin/env bash
# 使用标定配置表的每眼 640x480 预设，YUYV 1280x480/15 fps、无 IMU。
# 只在人工执行此脚本时打开相机；标定按最终尺寸从本机档案加载。
set -e
camera_launch_arguments=()
camera_dry_run=false
for camera_argument in "$@"; do
  if [[ "$camera_argument" == --dry-run ]]; then
    camera_dry_run=true
  else
    camera_launch_arguments+=("$camera_argument")
  fi
done
camera_package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
camera_install_dir="${CAMERA_INSTALL_PREFIX:-$camera_package_dir/install}"
if [[ ! -f "$camera_install_dir/setup.bash" ]]; then
  printf '[启动失败] 找不到相机安装目录：%s\n' "$camera_install_dir" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$camera_install_dir/setup.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-213}"
export ROS_LOCALHOST_ONLY=1
camera_share="$(ros2 pkg prefix stereo_v4l2_camera)/share/stereo_v4l2_camera"
export FASTRTPS_DEFAULT_PROFILES_FILE="$camera_share/config/fastdds_camera_local.xml"
export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] {message}'
printf '[启动] 安装目录：%s\n' "$camera_install_dir"
printf '[启动] ROS 域：%s；仅本机通信。按 Ctrl+C 退出。\n' "$ROS_DOMAIN_ID"
camera_ros_arguments=(
  pixel_format:=YUYV image_width:=1280 image_height:=480 framerate:=15 \
  swap_left_right:=true \
  "usb_serial:=${CAMERA_USB_SERIAL:-}" usb_transfer_count:=16 usb_queue_capacity:=1024 \
  usb_stop_on_error:=true image_qos_depth:=2 imu_qos_depth:=256 \
  publish_left_color:=true left_color_framerate:=15 publish_framerate:=0 \
  publish_rectified_images:=true \
  enable_imu:=false gyro_lsb_per_deg_s:=8.2 accel_lsb_per_g:=1024.0 \
  publish_vendor_metadata:=true stop_on_imu_gap:=false \
  skip_unsubscribed_images:=true status_log_interval_sec:=5.0
  "${camera_launch_arguments[@]}"
)
camera_profile_file="${CAMERA_CALIBRATION_PROFILES:-$HOME/kalibr_data/u2sc132/camera_calibration_profiles.json}"
camera_profile_output="$(/usr/bin/python3 "$camera_package_dir/scripts/camera_calibration_profile.py" \
  --profiles "$camera_profile_file" -- "${camera_ros_arguments[@]}")"
camera_profile_arguments=()
if [[ -n "$camera_profile_output" ]]; then
  mapfile -t camera_profile_arguments <<< "$camera_profile_output"
fi
camera_command=(ros2 launch stereo_v4l2_camera usb_rectified.launch.py
  "${camera_ros_arguments[@]}" "${camera_profile_arguments[@]}")
camera_fixed_gain=0
camera_usb_serial="${CAMERA_USB_SERIAL:-}"
for camera_argument in "${camera_ros_arguments[@]}"; do
  if [[ "$camera_argument" == usb_serial:=* ]]; then
    camera_usb_serial="${camera_argument#usb_serial:=}"
  fi
done
if [[ "$camera_dry_run" == true ]]; then
  printf '[预览] USB 序列号：%s；启动前写入并核对 gain=%s。\n' \
    "$camera_usb_serial" "$camera_fixed_gain"
  printf '[预览] '
  printf '%q ' "${camera_command[@]}"
  printf '\n'
  exit 0
fi
# The native USB node leaves UVC controls to uvcvideo. Configure only the
# user-requested gain, on the same selected camera, before opening its stream.
camera_control_device="$(/usr/bin/python3 - "$camera_usb_serial" <<'PY'
from pathlib import Path
import sys

serial = sys.argv[1]
candidates = []
for video in sorted(Path('/sys/class/video4linux').glob('video*')):
    if (video / 'index').read_text().strip() != '0':
        continue
    device = (video / 'device').resolve()
    for parent in (device, *device.parents):
        if not (parent / 'idVendor').exists():
            continue
        selected = (
            (parent / 'idVendor').read_text().strip() == '414c'
            and (not serial or (
                (parent / 'serial').exists()
                and (parent / 'serial').read_text().strip() == serial))
        )
        if selected:
            candidates.append('/dev/' + video.name)
        break
if len(candidates) != 1:
    sys.exit(f'[启动失败] USB 序列号 {serial!r} 对应的视频控件设备数量为 {len(candidates)}；需要唯一设备。')
print(candidates[0])
PY
)"
printf '[控件] %s；启动增益 gain=%s。\n' "$camera_control_device" "$camera_fixed_gain"
timeout 10s v4l2-ctl -d "$camera_control_device" --set-ctrl="gain=$camera_fixed_gain"
camera_gain_readback="$(timeout 10s v4l2-ctl -d "$camera_control_device" --get-ctrl=gain)"
if [[ ! "$camera_gain_readback" =~ ^gain:[[:space:]]*0[[:space:]]*$ ]]; then
  printf '[启动失败] 增益读回不符合 gain=0：%s\n' "$camera_gain_readback" >&2
  exit 1
fi
printf '[控件] 已核对 %s。\n' "$camera_gain_readback"
exec "${camera_command[@]}"
