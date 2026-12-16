# Ubuntu 24.04：ROS 2 Jazzy + Gazebo + PX4

> 在 WSL2 的 Ubuntu 24.04 中执行。不要用 Windows 原生终端。

## 1. 基础依赖

```bash
sudo apt update
sudo apt install -y git curl cmake build-essential python3-pip python3-venv \
  v4l-utils gstreamer1.0-tools gstreamer1.0-plugins-base \
  gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly \
  gstreamer1.0-libav python3-gi gir1.2-gst-plugins-base-1.0 python3-opencv
```

## 2. ROS 2 Jazzy

Ubuntu 24.04 对应 ROS 2 Jazzy。使用官方 ROS apt source：

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe -y
sudo apt update

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update

sudo apt install -y ros-jazzy-ros-base ros-dev-tools \
  ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-image-transport
```

如果 `ros-jazzy-ros-gz-image` 可用，也装上（没有不影响，当前用 `ros_gz_bridge` 桥图像）：

```bash
sudo apt install -y ros-jazzy-ros-gz-image || true
```

测试：

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix ros_gz_bridge
```

## 3. PX4 + Gazebo

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
bash Tools/setup/ubuntu.sh
```

PX4 的 setup 脚本会安装 Gazebo 依赖。Ubuntu 24.04 + PX4 main 对应 Gazebo Harmonic；若你的 PX4 版本使用 Garden，请按 PX4 官方 SITL 文档调整。

测试（先不接自定义模型）：

```bash
HEADLESS=1 make px4_sitl gz_x500
```

能启动后 Ctrl+C；再测固定翼：

```bash
HEADLESS=1 make px4_sitl gz_rc_cessna
```

## 4. 安装双相机固定翼

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/install_px4_assets.sh
```

脚本会：

- 复制 `px4_assets/models/rc_cessna_dual_cam` 到 PX4 的 Gazebo 模型目录；
- 复制 `px4_assets/models/parabola_arucotag`（2m ArUco ID 0 目标）；
- 复制 `px4_assets/worlds/parabola_aruco.sdf` 到 PX4 Gazebo 世界目录；
- 复制 `22000_gz_rc_cessna_dual_cam` airframe（PX4 自定义机型号段 22000–22999）；
- 在 PX4 `CMakeLists.txt` 注册 22000 airframe。

如果 PX4 路径不同：

```bash
PX4_DIR=/path/to/PX4-Autopilot bash scripts/install_px4_assets.sh
```

> 脚本会修改 PX4 源码树（Gazebo 模型/世界、airframe、CMake）。需要还原时在 PX4 目录执行 `git checkout -- ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt`，并删除复制进去的模型/世界/airframe。

## 5. 构建 ROS 2 工作空间

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/build_ros2.sh
```

脚本会 `source /opt/ros/jazzy/setup.bash` 并 `colcon build`。

> 工作空间在 `/mnt/d`（Windows 盘）上。若 `colcon` 报符号链接/权限错误，把整个 `gazebo_sitl_ros2` 复制到 Linux 家目录（如 `~/gazebo_sitl_ros2`）后再构建和运行。

### OpenCV ArUco

检查：

```bash
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2,'aruco'))"
```

如果 `cv2.aruco` 不存在：

```bash
python3 -m pip install --user --break-system-packages opencv-contrib-python
```

> ROS 2 的 `cv_bridge` 用系统 OpenCV；pip 的 contrib 版通常可以共存，但首次请运行 `check_stack.sh` 验证。若发生 OpenCV ABI 冲突，优先使用系统 OpenCV 并安装 `libopencv-contrib`/自行编译 contrib。

## 6. GStreamer 检查

```bash
gst-inspect-1.0 x264enc
gst-inspect-1.0 rtph264pay
gst-inspect-1.0 udpsink
```

缺哪个就安装对应包：`gstreamer1.0-plugins-ugly`（x264）、`gstreamer1.0-plugins-good`（rtp/udp）。

## 7. 启动

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/run_strike_demo.sh
```

Gazebo 图形界面应通过 WSLg 打开；QGC 视频设置见 `QGC_VIDEO.md`。

自主打击演示不经过 PX4 飞控（standalone Gazebo + ROS 2 + 任务导演 + 模拟 MAVLink）。如果只想分步调试旧版 PX4 路径：

```bash
# 终端 1（旧版 PX4 + Gazebo，默认 parabola_baylands）
bash scripts/run_px4.sh

# 终端 2
WORLD=parabola_baylands bash scripts/run_ros2.sh
```
