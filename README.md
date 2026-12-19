# MarsDog Stereo

面向 ROS 2 Humble 的 USB 双目相机驱动。ROS 包名为 `stereo_v4l2_camera`，支持通过 V4L2 采集左右拼接图，也支持 U2SC132 / USB333 原生 USB 采集。

## 启动入口

| 文件 | 用途 |
| --- | --- |
| `v4l2.launch.py` | 常规 V4L2 采集，发布左右原图和 CameraInfo |
| `u2sc132_180.launch.py` | U2SC132 以 1280×480、15 fps 采集，按半幅裁剪并各旋转 180°，同步发布双目灰度和左目彩色 |
| `usb.launch.py` | U2SC132 原生 USB 采集，支持厂家扩展、左目彩色和可选 IMU |
| `usb333_imu.launch.xml` | USB333 独立发布图像和 IMU，需指定左右标定文件 |
| `usb_vmware.launch.py` | 原生 USB 的 VMware 入口，要求 USB3，取流出错后停止采集 |
| `usb_rectified.launch.py` | 原生 USB 采集并调用 `image_proc` 发布校正图，默认要求加载标定 |

## USB333 独立图像发布

使用 USB 3.0 连接相机。先编译并加载本工作区环境，再把下方两个路径换成当前设备的 ROS CameraInfo 标定文件。每眼 640×480，cam0 对应后半幅，cam1 对应前半幅，每眼旋转 180°。标定必须匹配此顺序和方向。

```bash
ros2 launch stereo_v4l2_camera usb333_imu.launch.xml \
  left_camera_info_file:=/path/to/cam0.yaml \
  right_camera_info_file:=/path/to/cam1.yaml
```

该入口使用原生 USB、YUYV 1280×480、15 fps、4 个并发请求。订阅两路灰度、左目彩色和 CameraInfo 的话题见下表。IMU 为 `/camera/imu/data_raw`，厂家原文为 `/camera/vendor_metadata`。

`independent_images:=true` 配合 `stop_on_imu_gap:=false`，完整图像无需等待 IMU 发布。IMU 缺失、解析异常或队列阻塞时仍发布可用图像。图像优先使用厂家帧时间戳，时间戳不可用时回退到主机接收时间。USB 断连或图像不完整仍会影响出流。默认通用入口保留原有保护。

此配置使用诊断换算值 8.2 LSB/(°/s)、1024 LSB/g。用于惯性融合前须确认固件量程、时间同步和外参，并单独检查 IMU 连续性。

## U2SC132 三路图像

在当前鲁班猫板上，独立工作区为 `~/marsdog-stereo-rot180`，源码在其 `src/` 中。原来的 `~/marsdog-stereo` 保持原样。在相机空闲时打开新终端运行以下命令。

```bash
source /opt/ros/humble/setup.bash
source ~/marsdog-stereo-rot180/install/local_setup.bash
ros2 launch stereo_v4l2_camera u2sc132_180.launch.py
```

| 话题 | 每帧内容 | frame_id |
| --- | --- | --- |
| `/cam0/image_raw` | 左目 640×480，mono8 | cam0 |
| `/cam1/image_raw` | 右目 640×480，mono8 | cam1 |
| `/cam0/image_color` | 左目 640×480，bgr8 | cam0 |

每组图像与 `/cam0/camera_info`、`/cam1/camera_info` 共用采集时间戳。新入口使用 Reliable，队列深度为 6。需要完整接收三路大图时，订阅端也使用 Reliable。默认按订阅需求转换，没有彩色订阅时会跳过彩色转换。需要持续发布全部图像时追加 `skip_unsubscribed_images:=false`。

- 默认使用这台相机的 `/dev/v4l/by-id/usb-Camera_Vendor_U2SC132_00.00.01-video-index0`。设备路径不同可追加 `video_device:=/dev/video0`，先核对实际采集节点。
- `swap_left_right:=true` 选择原拼接帧的后半幅作为 cam0，前半幅作为 cam1。若安装方向对应相反镜头，追加 `swap_left_right:=false`。灰度和彩色始终使用同一个 cam0。单眼旋转由 `rotate_180` 独立控制。
- 默认不写入曝光、白平衡等相机控件，采集出错时停止取流。按 Ctrl+C 退出。使用 V4L2 无需修改原生 USB 权限。
- 默认发布未标定的 CameraInfo（K 为零）。用于深度或定位前，提供与**旋转后图像**、实际镜头顺序和每眼尺寸匹配的 `left_camera_info_file`、`right_camera_info_file`，并设置 `require_camera_calibration:=true`。驱动不会改写标定矩阵或 TF。

使用当前工作区源码重新编译时，打开新终端执行以下命令。

```bash
cd ~/marsdog-stereo-rot180
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build --base-paths src \
  --packages-select stereo_v4l2_camera --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DSTEREO_CAMERA_BUILD_TRANSPORT_TESTS=ON
```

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
