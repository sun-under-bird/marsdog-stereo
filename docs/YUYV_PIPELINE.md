# 双目图像采集

V4L2 后端用 mmap 读取拼接图。YUYV 直接提取 Y 通道并拆成左右 `mono8` 图像，MJPEG 解码后再拆分。`swap_left_right` 可交换左右半幅。左右图及对应的 `CameraInfo` 使用同一个图像时间戳。

原生 USB 后端在接收线程组装 UVC payload 并读取厂家扩展。图像发布、IMU 批次发布和厂家原文发布使用分开的工作队列。图像可选择最新帧并按 `publish_framerate` 限频。`skip_unsubscribed_images` 可在没有订阅需求时省掉图像转换工作。IMU 批次有独立的容量和有效性保护。

原生 USB 可通过 `publish_left_color:=true` 发布左目 `bgr8` 彩色图。`usb_rectified.launch.py` 由 `image_proc` 使用对应的 `CameraInfo` 生成校正图。

YUYV `1280×480` 表示拼接宽度，每眼 `640×480`。双目标定文件须匹配实际相机、左右顺序和每眼分辨率。启动示例见 [README](../README.md)。
