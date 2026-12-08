# MarsDog Stereo

面向 ROS 2 Humble 的 USB 双目相机驱动。ROS 包名为 `stereo_v4l2_camera`，支持通过 V4L2 采集左右拼接图，也支持 U2SC132 / USB333 原生 USB 采集。

## 启动入口

| 文件 | 用途 |
| --- | --- |
| `v4l2.launch.py` | 常规 V4L2 采集，发布左右原图和 CameraInfo |
| `usb.launch.py` | U2SC132 原生 USB 采集，支持厂家扩展、左目彩色和可选 IMU |
| `usb_vmware.launch.py` | 原生 USB 的 VMware 入口，要求 USB3，取流出错后停止采集 |
| `usb_rectified.launch.py` | 原生 USB 采集并调用 `image_proc` 发布校正图，默认要求加载标定 |

## 编译

在 Ubuntu 22.04 和 ROS 2 Humble 环境中执行。依赖可由已初始化的 rosdep 根据 `package.xml` 安装。

```bash
git clone https://github.com/sun-under-bird/marsdog-stereo.git
cd marsdog-stereo
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src --rosdistro humble -r -y
colcon build --base-paths . --packages-select stereo_v4l2_camera \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

需要查看入口支持哪些参数时，运行 `ros2 launch stereo_v4l2_camera v4l2.launch.py --show-args`。

## V4L2 出图

先用 `ls -l /dev/v4l/by-id/` 或 `v4l2-ctl --list-devices` 确认实际设备；后者由 `v4l-utils` 提供。将示例里的 `/dev/video0` 换成相机的采集节点。

```bash
ros2 launch stereo_v4l2_camera v4l2.launch.py \
  video_device:=/dev/video0 image_width:=1280 image_height:=480 \
  pixel_format:=YUYV framerate:=15 swap_left_right:=true \
  apply_camera_controls:=false usb_stop_on_error:=true
```

这里的 `1280×480` 是拼接尺寸，每眼为 `640×480`。需要标定时追加 `left_camera_info_file:=/path/to/left.yaml`、`right_camera_info_file:=/path/to/right.yaml` 和 `require_camera_calibration:=true`。使用对应相机、分辨率和左右顺序的标定。仓库内的启动入口接受外部标定文件。

另开终端并使用相同的 ROS 域。默认图像 QoS 是 Best Effort，可在 `rqt_image_view` 中订阅 `/cam0/image_raw` 或 `/cam1/image_raw`。也可以检查是否收到消息：

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /cam0/image_raw --once --field header --qos-reliability best_effort
```

## U2SC132 原生 USB

将相机连接到 Linux 并确认设备空闲。普通 Linux 用 `usb.launch.py`，在 VMware 中使用 `usb_vmware.launch.py` 并先通过 VMware 菜单将相机连接到来宾系统。

```bash
ros2 launch stereo_v4l2_camera usb_vmware.launch.py \
  pixel_format:=YUYV image_width:=1280 image_height:=480 framerate:=15 \
  swap_left_right:=true
```

原生 USB 如遇设备权限问题，可根据本机 USB 权限策略安装 `config/99-u2sc132.rules` 作为 udev 规则。它仅匹配 `414c:6572` 和 `414c:6573`，使用 `plugdev` 组并添加 `uaccess` 标签。多台相机同时连接时用 `usb_serial:=实际序列号` 选定设备。

原生 USB 默认关闭标准 IMU。启用时设置 `enable_imu:=true` 并给出与固件一致的 `gyro_lsb_per_deg_s` 和 `accel_lsb_per_g`。原图和内参话题与 V4L2 入口相同，IMU 话题为 `/camera/imu/data_raw`。需要校正图时可使用 `usb_rectified.launch.py`，提供左右标定后输出 `/cam0/image_rect` 和 `/cam1/image_rect`。在 VMware 中调用该校正入口时，显式传 `usb_stop_on_error:=true usb_require_usb3:=true`。

## 源码和验证

- `src/`、`include/` 包含 V4L2、libusb、相机数据转换、时间同步和 ROS 发布。
- `scripts/` 包含标定、录包、数据审计和稳定性工具。Kalibr 和 Allan 流程依赖额外的容器环境。`stereo_calibrate.py` 支持通过 `--tools-dir` 指定已有 Kalibr 工具目录，通过 `--external-camera` 复用已运行的相机。
- `docs/` 包含 [采集管线](docs/YUYV_PIPELINE.md)、[异步 USB](docs/ASYNC_USB.md)、[时序](docs/DRIVER_TIMING.md)和[固件兼容](docs/FIRMWARE_COMPATIBILITY.md)。

纯软件测试在 Ubuntu 22.04 / Humble 下运行：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths . --packages-select stereo_v4l2_camera \
  --cmake-args -DBUILD_TESTING=ON -DSTEREO_CAMERA_BUILD_TRANSPORT_TESTS=ON
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=231 \
  colcon test --packages-select stereo_v4l2_camera --return-code-on-test-failure
colcon test-result --verbose
```

本独立项目提取自 MarsDogPlatform `efeb732ec7c345d55f12b607be83f668e6fee280` 对应工作区中的驱动包，包含当时该包的本地源码更新。许可证见 [Apache-2.0](LICENSE)。
