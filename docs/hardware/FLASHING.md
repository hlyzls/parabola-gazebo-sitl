# CUAV V6X + Orange Pi 5 Plus 刷机与部署

> 本文按 **CUAV Pixhawk V6X v2** + **Orange Pi 5 Plus 16GB** 编写。  
> **V6X v1 与 v2 的 PX4 固件不通用**；刷错会无法启动。下单/刷机前先看飞控丝印和 CUAV 包装标签。  
> 文中 `hardware/...` 路径默认相对于 **仓库根目录**；在 Pi 上先 `cd parabola-gazebo-sitl`。

## 0. 版本与安全

| 项目 | 选择 |
|---|---|
| 飞控 | CUAV Pixhawk V6X **v2** |
| PX4 目标 | `cuav_fmu-v6x_default`（PX4 **≥ 1.17.0**） |
| 如果买到 v1 | PX4 目标 `px4_fmu-v6x_default`（PX4 ≥ 1.13.3） |
| 伴飞电脑 | Orange Pi 5 Plus 16GB（RK3588） |
| 伴飞系统 | Ubuntu 24.04 **arm64**（Ubuntu Rockchip 或 Armbian） |
| ROS 2 | **Jazzy**（Ubuntu 24.04 的 Tier-1 arm64） |

**安全**：刷机、校准、舵机测试全部拆桨；飞机固定；电池远离可燃物。首次解锁前完成第 5 节台架检查。

---

## 1. CUAV V6X v2 刷 PX4

### 1.1 准备

- Windows PC + QGroundControl（本项目已验证 5.1.5）。
- CUAV V6X v2、USB-C **数据线**（不是只充电线）。
- 飞控只接 USB，不接动力电池；拆桨。
- 备份：如果飞控里已有参数/日志，先 QGC 导出参数、拷出 TF 卡日志。

### 1.2 在线刷写（推荐）

1. 打开 QGC → 左上角 **Q** → **Vehicle Setup** → **Firmware**。
2. USB-C 连接飞控；QGC 识别到飞控后，Firmware 页面会出现选项。
3. 选择 **PX4 Pro**，点 **OK**；QGC 会自动选择与板卡匹配的稳定版。
4. 等待写入 + 飞控重启；不要中途拔线。
5. 重新连接后，QGC 的 **Summary** 应显示 V6X / FMUv6X；`AUTOPILOT_VERSION` 的板卡 ID 正确。

> 如果 QGC 自动选择的是 `px4_fmu-v6x_default` 而不是 `cuav_fmu-v6x_default`，先确认你买到的是 v2 还是 v1。**v2 必须用 `cuav_fmu-v6x_default`**；不确定就停下问 CUAV 客服，不要硬刷。

### 1.3 本地 `.px4` 刷写（版本锁定/离线）

1. 下载与硬件匹配的 `.px4`：
   - V6X v2：`cuav_fmu-v6x_default.px4`（PX4 ≥ 1.17.0，或 CUAV 提供的 v2 固件）；
   - V6X v1：`px4_fmu-v6x_default.px4`（PX4 ≥ 1.13.3）。
   - 来源：PX4 Releases、CUAV 下载页、或本机 `build/px4_sitl_default` 之外的 **`make cuav_fmu-v6x_default`** 构建产物。
2. QGC → Firmware → 勾选 **Advanced settings** → **Custom firmware file** → 选择 `.px4` → **OK**。
3. 写入完成后重启，检查板卡 ID。

### 1.4 可选：自己编译 PX4（不需要改 SITL airframe）

实机不需要 `22000_gz_rc_cessna_dual_cam` 这个 Gazebo 专用 airframe。用官方 PX4 + 标准固定翼 airframe 即可。

如果确实要编译：

```bash
git clone https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
git checkout v1.17.0   # 或 CUAV 要求的版本；v2 需 ≥1.17
make cuav_fmu-v6x_default
# 产物：build/cuav_fmu-v6x_default/cuav_fmu-v6x_default.px4
```

用 QGC 的 **Custom firmware file** 刷这个 `.px4`。

> **不要**把 `px4_assets/airframes/22000_gz_rc_cessna_dual_cam` 直接放进实机固件。它是 Gazebo 仿真 airframe，包含仿真输出/双相机配置；实机请选 **Generic Fixed Wing** 或与实际机型对应的 airframe。

### 1.5 刷完后的飞控配置

1. **Airframe**：QGC → Airframe → 选 **Generic Fixed Wing** 或实际机型；保存重启。
2. **机架/输出映射**：QGC → Actuators，按实际接线设置 M1–M8/A1–A8 的油门、副翼、升降、方向、投放。
3. **传感器校准**：Gyro/Accel、Compass、Level、Airspeed（如果装了空速管）。
4. **遥控校准**：QGC → Radio，完成 6 档模式开关校准；第 5 通道设 6 档。
5. **电源**：CAN PMU lite 接 `POWER C1`；QGC → Power 校准电压/电流。V6X 不支持 ADC 模拟电池监测。
6. **参数模板**：QGC → Parameters → Tools → **Load from file**，加载：

```text
hardware/params/parabola_v6x.params
```

加载后逐项确认，不要盲目覆盖已经校准的 RC/电源参数。

7. **模式开关**（与 SITL 相同）：

```text
RC_MAP_FLTMODE = 5
COM_FLTMODE1 = 0    # Manual
COM_FLTMODE2 = 2    # Position
COM_FLTMODE3 = 3    # Mission / PARABOLA
COM_FLTMODE4 = 4    # Hold
COM_FLTMODE5 = 5    # Return
COM_FLTMODE6 = 11   # Land
```

8. **投放机构**：
   - `PD_GRIPPER_TYPE = 0`（Binary Grab/Release）
   - `PD_GRIPPER_TO = 1.0`
   - Actuators 里把 **AUX5** 设为 **Gripper**
   - 舵机电源用外部 5V/6V BEC，V6X 只出信号
   - QGC MAVLink Shell 执行 `payload_deliverer gripper_test`
9. **MAVLink 伴飞链路**（首飞推荐）：
   - `MAV_1_CONFIG = TELEM2`
   - `MAV_1_MODE = Onboard`
   - `SER_TEL2_BAUD = 921600`
   - 保存重启；用 Pi 的 `mavlink-router` 接 TELEM2。
10. **日志**：确认 TF 卡插入，`logger` 正常；首飞前清空旧日志或至少记录时间。

---

## 2. Orange Pi 5 Plus 刷 Ubuntu

### 2.1 选镜像

推荐 **Ubuntu 24.04 LTS arm64**，因为 ROS 2 Jazzy 只对 Ubuntu 24.04 提供 Tier-1 arm64 支持。

| 来源 | 说明 |
|---|---|
| **Ubuntu Rockchip**（Joshua-Riek） | 有 Orange Pi 5 Plus 的 24.04 server/desktop 镜像，apt 走官方 Ubuntu 源，推荐 server |
| **Armbian 25.11+** | 有 Orange Pi 5 Plus 的 Ubuntu 24.04 minimal/desktop，适合极简系统 |
| Orange Pi 官方 Ubuntu | 官方镜像可能仍是 22.04；若用 22.04，ROS 2 只能选 Humble 或用 Docker 跑 Jazzy |

下载后校验 `.sha256`，再写卡。

### 2.2 写 microSD（第一次启动）

Windows：

1. 安装 **balenaEtcher**。
2. `Flash from file` 选 `.img.xz`（不用解压）。
3. `Select target` 选 microSD（**看清容量，别选成移动硬盘**）。
4. Flash → 等待校验完成。
5. Windows 提示“需要格式化”时点 **取消**（Linux 分区 Windows 不认识，正常）。

把卡插到 Orange Pi，接 HDMI/键盘鼠标（或串口），接 5V/4A Type-C **电源口**（网口旁边那个），上电。

首次启动：

```bash
# Ubuntu Rockchip server 默认 ubuntu/ubuntu，首次登录会要求改密码
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y git curl vim htop openssh-server
sudo timedatectl set-timezone Asia/Shanghai
hostname -I
```

需要从 Windows 远程登录时：

```bash
# Pi 上
sudo systemctl enable --now ssh
hostname -I

# Windows PowerShell
ssh <user>@<Pi_IP>
```

QGC 通过 Pi 的 UDP 14550 连接时，如果启用了防火墙：

```bash
sudo ufw allow 14550/udp
sudo ufw allow 22/tcp
```

### 2.3 迁到 eMMC/NVMe（可选，建议）

先在 microSD 上跑通，再迁系统。两种方式：

**A. 从 microSD 写 eMMC/NVMe（Linux）**

```bash
lsblk
# 确认 eMMC 是 /dev/mmcblk0 或 NVMe 是 /dev/nvme0n1；不要写错盘！
xz -dc ubuntu-24.04-preinstalled-server-arm64-orangepi-5-plus.img.xz | \
  sudo dd of=/dev/mmcblk0 bs=4M status=progress
sync
```

**B. Windows RKDevTool（eMMC）**

- 安装 Rockchip 驱动 `DriverAssitant`，打开 `RKDevTool`；
- 不插 TF 卡、不接电源，按住 **MaskROM**，接 Type-C 上电，松开；
- 工具显示“发现一个 MASKROM 设备”；
- 导入 MiniLoader/镜像配置，选择 `.img`，执行；
- 完成后从 eMMC 启动。

> 刷 eMMC/NVMe 前确认 SPI Flash 里的 bootloader 支持对应介质；如果刷完不启动，先清 SPI Flash 再重刷。具体菜单以 Orange Pi 官方 Wiki 的 RKDevTool 章节为准。

### 2.4 启用 UART6（接 V6X TELEM2）

Orange Pi 5 Plus 的 40Pin 上，UART6_M1：

- **TX = pin 8**
- **RX = pin 10**
- **GND = pin 6/9/14/20/25/30/34/39**
- 设备节点：`/dev/ttyS6`

启用：

```bash
# Ubuntu Rockchip：
sudo nano /boot/orangepiEnv.txt
# 加入：
overlays=uart6-m1
sudo reboot

# 或官方 Orange Pi OS：
sudo orangepi-config
# System -> Hardware -> 勾选 uart6-m1 -> Save -> Back -> Reboot
```

重启后：

```bash
ls -l /dev/ttyS6
sudo systemctl disable --now serial-getty@ttyS6.service 2>/dev/null || true
sudo usermod -aG dialout "$USER"
```

> Armbian 改 `/boot/armbianEnv.txt` 的 `overlays=`。  
> 如果节点不是 `ttyS6`，用 `dmesg | grep ttyS` 和 `ls /dev/ttyS*` 查实际节点，再改后面的配置。

### 2.5 串口回环测试（可选）

断电，短接 40Pin **pin 8 和 pin 10**：

```bash
sudo apt install -y python3-serial
python3 -m serial.tools.miniterm /dev/ttyS6 115200
# 输入字符应回显；Ctrl+] 退出
```

测试完拆掉短接线。

---

## 3. Orange Pi 伴飞软件

### 3.1 安装 ROS 2 Jazzy

```bash
sudo apt update
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-dev-tools
sudo apt install -y python3-opencv v4l-utils gstreamer1.0-tools
source /opt/ros/jazzy/setup.bash
```

把 `source /opt/ros/jazzy/setup.bash` 加到 `~/.bashrc`。

### 3.2 安装 mavlink-router

先试 apt：

```bash
sudo apt install -y mavlink-router
```

如果没有包，从源码编译：

```bash
sudo apt install -y git cmake ninja-build meson pkg-config libsystemd-dev
git clone https://github.com/mavlink-router/mavlink-router.git
cd mavlink-router
git submodule update --init --recursive
meson setup build . --buildtype=release
ninja -C build
sudo ninja -C build install
```

复制配置：

```bash
sudo mkdir -p /etc/mavlink-router/config.d
sudo cp hardware/rk3588/mavlink-router.conf /etc/mavlink-router/config.d/parabola.conf
sudo systemctl enable --now mavlink-router
```

配置内容（本仓库 `hardware/rk3588/mavlink-router.conf`）：

```ini
[General]
TcpServerPort=0
ReportStats=false
MavlinkDialect=common

[UartEndpoint flight_controller]
Device=/dev/ttyS6
Baud=921600

[UdpEndpoint qgc]
Mode=Normal
Address=0.0.0.0
Port=14550
```

QGC 连接 `udp://<OrangePi_IP>:14550`。

### 3.3 可选：uXRCE-DDS（后续 ROS 2 自主）

如果 TELEM2 要做 uXRCE-DDS（不是 MAVLink），PX4 设：

```text
UXRCE_DDS_CFG = TELEM2
SER_TEL2_BAUD = 921600
```

Pi 上编译/安装 `MicroXRCEAgent`：

```bash
sudo apt install -y git cmake build-essential libasio-dev libtinyxml2-dev
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install
sudo ldconfig

# 运行：
MicroXRCEAgent serial --dev /dev/ttyS6 -b 921600
```

验证：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep fmu
```

> 同一个 TELEM2 不能同时跑 MAVLink 和 uXRCE-DDS。首飞建议 MAVLink + QGC；自主模式再切 uXRCE。

### 3.4 相机测试

下视相机（UVC）：

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
# 预览/抓帧：
gst-launch-1.0 v4l2src device=/dev/video0 ! videoconvert ! autovideosink
```

无桌面时抓一帧：

```bash
gst-launch-1.0 v4l2src device=/dev/video0 num-buffers=1 ! \
  videoconvert ! jpegenc ! filesink location=/tmp/frame.jpg
```

> 当前仓库的 `vision_video_node.py` 是 **Gazebo 话题**版本，直接拷到实机不会工作。实机需要把图像源改成 V4L2/ROS 2 `image_transport`，或先用 GStreamer 验证相机，再移植 ArUco 检测。这个适配是后续软件工作，不在“刷机教程”里假装已完成。

### 3.5 部署本项目代码

```bash
cd ~
git clone https://github.com/hlyzls/parabola-gazebo-sitl.git
cd parabola-gazebo-sitl
```

实机只需要：
- `hardware/params/parabola_v6x.params`（QGC 加载）；
- `hardware/rk3588/mavlink-router.conf`（已复制）；
- 后续实机视觉节点（待适配）。

**不要**在 Pi 上装 Gazebo 跑 SITL；RK3588 是伴飞电脑，不跑 3D 仿真。

---

## 4. 联调顺序

1. **飞控单独**：USB + QGC，刷机、校准、模式开关、日志。
2. **飞控 + GPS/RC**：室外收星，遥控校准，模式开关第 3 档显示 Mission。
3. **飞控 + Pi（UART）**：TELEM2 ↔ `/dev/ttyS6`，`mavlink-router` 起来，QGC 通过 Pi 的 UDP 14550 看到心跳。
4. **Pi 相机**：`v4l2-ctl`/GStreamer 出图。
5. **投放**：AUX5 + 外部 BEC，`payload_deliverer gripper_test` 开/闭。
6. **任务**：QGC 上传 8 项五边任务（含 DO_GRIPPER），检查航点/高度/投放点。
7. **系留/滑跑**：拆桨→装桨，跑道滑跑，检查方向/刹车/电流。
8. **首飞**：手动起飞到安全高度，确认姿态/链路，再拨第 3 档进 Mission；随时准备切 Hold/Return。

---

## 5. 台架与放飞检查表

### 5.1 台架（拆桨）

- [ ] 飞控板卡 ID 正确（V6X v2 / `cuav_fmu-v6x_default`）。
- [ ] 传感器全部校准通过，罗盘方向正确。
- [ ] 遥控 6 档开关第 3 档 = Mission；QGC 显示 Mission。
- [ ] CAN PMU 电压/电流读数与实际万用表一致。
- [ ] 舵机方向正确；舵面行程不顶死；投放舵机开/闭到位。
- [ ] 投放舵机由外部 BEC 供电；飞控 AUX5 只出信号。
- [ ] Pi 5V 输入 5.0–5.2V；`/dev/ttyS6` 有数据；`mavlink-router` 正常。
- [ ] QGC 通过 Pi 的 14550 能看到心跳/姿态/GPS。
- [ ] 遥控关机能触发失效保护（按 `NAV_RCL_ACT`）。
- [ ] 日志正常写入 TF 卡。

### 5.2 首飞

- [ ] 空域/天气/电池/桨/螺丝/重心检查。
- [ ] 跑道方向、起飞距离、复飞路线明确。
- [ ] 手动起飞，爬升到 ≥ 2 倍安全高度。
- [ ] 切换第 3 档 Mission，观察第一个航点方向；异常立即切 Hold/Return。
- [ ] 投放点前确认高度/速度/目标；首次可空投/不装 payload。
- [ ] 着陆后先 Disarm，再靠近。

---

## 6. 常见问题

| 现象 | 排查 |
|---|---|
| QGC 刷机找不到飞控 | 换 USB-C 数据线；装 CUAV/Rockchip 驱动；不要接电池；换 USB 口 |
| V6X 刷完不启动 | 确认 v1/v2 固件没混刷；重新刷匹配的 `.px4`；检查 TF 卡 |
| Pi 起不来 | 确认从 microSD 启动；重新写卡；5V/4A 电源；HDMI/串口看日志 |
| `/dev/ttyS6` 不存在 | 启用 `uart6-m1`；确认 `/boot/orangepiEnv.txt` 或 `orangepi-config`；重启 |
| Pi 和飞控不通 | TX/RX 是否交叉；GND 是否共地；波特率是否一致；是否误接 5V |
| QGC 通过 Pi 连不上 | `mavlink-router` 是否运行；防火墙 14550/UDP；Pi IP 是否正确 |
| 舵机不动/发热 | 舵机排是否有外部 BEC；+/− 是否接反；PWM 行程是否过宽 |
| 投放不动作 | `PD_GRIPPER_TYPE`/AUX5 映射；`payload_deliverer` 是否运行；舵机 BEC |
| Pi 过热降频 | 加散热片/风扇；避免密闭仓；检查 `vcgencmd measure_temp`（如可用） |

---

## 7. 参考

- PX4 CUAV V6X: <https://docs.px4.io/main/en/flight_controller/cuav_pixhawk_v6x>
- CUAV V6X 文档/下载: <https://doc.cuav.net/>
- Orange Pi 5 Plus Wiki: <http://www.orangepi.org/orangepiwiki/index.php/Orange_Pi_5_Plus>
- Ubuntu Rockchip: <https://github.com/Joshua-Riek/ubuntu-rockchip>
- ROS 2 Jazzy Ubuntu 安装: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>
- PX4 Gripper: <https://docs.px4.io/main/en/peripherals/gripper>
- mavlink-router: <https://github.com/mavlink-router/mavlink-router>
