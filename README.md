# Orbbec Gemini 一代 ROS 2 驱动

`gemini_camera` 是面向奥比中光 Gemini 一代的 C++ 驱动，支持 ROS 2 Humble。启动后，RViz2 同时显示彩色图、深度图和按距离着色的 XYZ 点云。驱动读取相机的出厂标定，发布相机内参和静态 TF。

![Gemini 一代在 RViz2 中的实机画面，中央为按距离着色的点云，右上为深度图，右下为彩色图](docs/images/gemini-rviz2.png)

| 实测环境 | 配置 |
| --- | --- |
| 系统 | Ubuntu 22.04 x86_64，ROS 2 Humble，RViz2 |
| USB 设备 | 深度 `2bc5:0614`，彩色 `2bc5:0511` |
| 数据流 | 彩色 640×480，深度和点云 640×400，实测均约 30 Hz |
| SDK | OrbbecSDK 1.10.37，独立于系统安装的 SDK v2 |

节点按 USB ID 选择第一台匹配的相机，由 SDK 配对彩色传感器。适用机型为原版 Gemini。Gemini 2 和 Gemini 330 系列使用其他驱动。

## 快速开始

准备好 ROS 2 Humble Desktop、Git、C++17 编译器、CMake、colcon 和 Python 3。Ubuntu 22.04 已配置 ROS 软件源时，可用以下命令安装依赖。

```bash
sudo apt update
sudo apt install git build-essential cmake python3-colcon-common-extensions \
  ros-humble-desktop ros-humble-ament-cmake-gtest ros-humble-sensor-msgs-py python3-numpy
```

将相机接入 USB 3 端口，关闭占用相机的其他程序。首次启动需要联网获取 SDK。

```bash
git clone https://github.com/NorthQian/ws_gemini.git
cd ws_gemini
./start.sh
```

启动脚本在缺少编译产物时自动准备 SDK 并调用 colcon。RViz2 的固定坐标系为 `camera_link`。左侧 `Displays` 下的两个 `Image` 依次对应彩色图和深度图。鼠标左键旋转，中键平移，滚轮缩放。关闭 RViz2 或在终端按 Ctrl+C 可同时停止驱动。

### 常用参数

```bash
./start.sh rviz:=false                         # 只运行驱动
./start.sh rviz:=false enable_color:=false     # 仅深度和点云
./start.sh enable_point_cloud:=false fps:=15   # 降低负载
./start.sh --show-args
```

也可在工作区执行 `source install/setup.bash` 后运行 `ros2 launch gemini_camera gemini.launch.py`。启动参数在启动时生效。关闭某一数据流后，对应的 RViz 显示项会没有数据，可取消勾选。

## 检查实机

另开终端，进入仓库根目录，保持两个终端的 `ROS_LOCALHOST_ONLY` 和 `ROS_DOMAIN_ID` 相同。以下检查适用于默认双流和点云配置。

```bash
source install/setup.bash
python3 tools/check_camera.py
```

若使用 `ROS_LOCALHOST_ONLY=1 ./start.sh` 只在本机预览，另一个终端也需执行 `export ROS_LOCALHOST_ONLY=1`。可用 `ros2 topic list --no-daemon` 查看当前环境下的话题。

检查程序订阅约 5 秒，打印接收帧率，检查图像尺寸、编码、相机内参、静态 TF 和同一时间戳下的点云 Z 值与深度像素。失败时返回非零退出码。若镜头被遮挡或场景超出测距范围，可能没有有效点。程序不保存画面。

| 话题 | 类型 | 含义 |
| --- | --- | --- |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | 640×480，rgb8 |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 640×400，16UC1，毫米，0 表示无效 |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | 彩色相机出厂内参、畸变 |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度相机出厂内参 |
| `/camera/depth/points` | `sensor_msgs/msg/PointCloud2` | 640×400 的有组织 XYZ 点云，米，无效点为 NaN，有订阅者时生成 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | 相机基座与两个光学坐标系的变换 |

`camera_link` 原点取深度相机光心，X 向前、Y 向左、Z 向上。两个光学坐标系 `camera_depth_optical_frame`、`camera_color_optical_frame` 的 X 向右、Y 向下、Z 向前。深度图和点云共用时间戳和光学坐标系。两路图像分别使用 SDK 的主机采集时间，未做硬件帧同步或深度到彩色的像素配准。

## 重新构建与单元测试

在仓库根目录运行。修改源码或 RViz 配置后需要重新构建。单元测试无需连接相机。

```bash
source /opt/ros/humble/setup.bash
./tools/prepare_sdk.sh
colcon build --packages-select gemini_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select gemini_camera --return-code-on-test-failure
colcon test-result --verbose
```

仓库忽略 `build/`、`install/`、`log/` 和 `src/gemini_camera/vendor/OrbbecSDK/`。准备脚本从[官方 ROS 2 仓库的固定提交](https://github.com/orbbec/OrbbecSDK_ROS2/tree/0ea4ab68f5b8ddf22998b7c45d251dc58ea2779e/orbbec_camera/SDK)提取 SDK 1.10.37 的头文件和对应架构库。运行库安装在本包可执行文件旁的 `sdk/` 目录，无需修改系统 SDK 或全局库路径。脚本可选择 x86_64 或 aarch64 库，实机测试平台为 x86_64。

离线构建时，可先运行 `./tools/prepare_sdk.sh /path/to/OrbbecSDK_ROS2`，传入包含上述固定提交的本地 Git 仓库。

## 常见问题

- 查不到设备时，用 `lsusb -d 2bc5:` 检查两个 USB ID。建议直接连接 USB 3 端口，确认普通用户可访问设备并关闭 OrbbecViewer。若有权限问题，请检查[厂商提供的 udev 规则](https://github.com/orbbec/OrbbecSDK_ROS2/blob/0ea4ab68f5b8ddf22998b7c45d251dc58ea2779e/orbbec_camera/scripts/99-obsensor-libusb.rules)。
- 测试相机的固件为 `RD3013`，实测双流可用。[SDK v1 兼容表](https://github.com/orbbec/OrbbecSDK/blob/main/README.md#supported-devices)列出的 Gemini 最低固件为 3018。[厂商对同一 USB ID 的答复](https://github.com/orbbec/OrbbecSDK_v2/issues/154)说明 SDK v2 不支持这款相机。驱动不会刷写固件。
- 点云单帧约 3 MB。启动文件为本驱动设置 32 MiB 的 [Fast DDS 共享内存](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html)，并遵循 ROS 的本机通信选项。若已指定 `FASTRTPS_DEFAULT_PROFILES_FILE`，优先使用原有配置。大消息丢帧时可检查该配置。图像、相机内参和点云的发布端均为 Reliable、Volatile。
- 拔线或某路超过 4 秒无帧时，节点报错并退出。接回相机后重新运行 `./start.sh`。
