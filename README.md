# USB333 双目相机驱动

ROS 2 Humble 包 `stereo_v4l2_camera` 只提供两个相机启动入口，同一台相机一次选择一个。

| 用途 | 启动文件 | 采集方式 |
| --- | --- | --- |
| 只发布图像和 CameraInfo | `usb333_image.launch.xml` | V4L2，按 USB333 设备路径打开 |
| 同时发布图像、CameraInfo、IMU 和厂家原文 | `usb333_imu.launch.xml` | libusb，要求 USB 3.0 和左右目标定文件 |

## 编译

在 Ubuntu 22.04、ROS 2 Humble 和已初始化 rosdep 的环境中执行。升级旧工作区时请使用新的安装目录，避免残留之前的 launch 文件。

```bash
git clone https://github.com/sun-under-bird/marsdog-stereo.git
cd marsdog-stereo
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src --rosdistro humble -r -y
colcon build --base-paths . --packages-select stereo_v4l2_camera \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

## 只用图像

```bash
ros2 launch stereo_v4l2_camera usb333_image.launch.xml
```

默认使用 `/dev/v4l/by-id/usb-Camera_Vendor_USB333_00.00.01-video-index0`。如果设备序列号不同，请用 `ls -l /dev/v4l/by-id/` 核对后传入 `video_device:=实际路径`。不写入相机曝光和白平衡等控件。未传入标定时 CameraInfo 的 K 为零。用于建图时按下节示例指定两份标定并加上 `require_camera_calibration:=true`。

## 图像和 IMU

将示例路径替换为当前相机的 ROS CameraInfo YAML 文件，不能直接使用 Kalibr camchain 文件。

```bash
ros2 launch stereo_v4l2_camera usb333_imu.launch.xml \
  left_camera_info_file:=/path/to/cam0.yaml \
  right_camera_info_file:=/path/to/cam1.yaml
```

原生 USB 使用 4 个并发请求。请先确认 USB 3.0 直通和设备权限，授权规则见 `config/99-u2sc132.rules`。图像独立发布，IMU 缺失、解析异常或发布阻塞不会锁止完整图像。图像使用厂家帧时间戳，无法映射时回退到主机接收时间。USB 断连或图像不完整仍会影响采集。默认换算值为 8.2 LSB/(°/s) 和 1024 LSB/g，用于惯性融合前请核实固件量程、外参、时间同步和样本连续性。

## 输出

两个入口均使用 1280×480 YUYV、15 fps，后半幅作为 cam0，前半幅作为 cam1，每眼旋转 180°。标定必须匹配镜头顺序、旋转方向和每眼 640×480 的尺寸。驱动按订阅需求转换图像，无订阅时发布帧率可能为零。

| 话题 | 内容 |
| --- | --- |
| `/cam0/image_raw`、`/cam1/image_raw` | 双目 mono8 |
| `/cam0/image_color` | 左目 bgr8 |
| `/cam0/camera_info`、`/cam1/camera_info` | 与对应图像同时间戳的标定 |
| `/camera/imu/data_raw`、`/camera/vendor_metadata` | 仅 IMU 入口发布 |

旧的 V4L2 及旋转入口统一改用 `usb333_image.launch.xml`。原生 USB 和 VMware 用户使用 `usb333_imu.launch.xml`。原有标定脚本用到的校正功能保留在内部配置中。按 Ctrl+C 结束采集后再切换模式。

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
