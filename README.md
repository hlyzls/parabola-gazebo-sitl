# PARABOLA Gazebo SITL + ROS 2 + QGC 实时视频

这是一套**固定翼** PX4 Gazebo SITL 部署包，目标是把本项目从“纯 Python 仿真”推进到：

- Gazebo 图形化显示固定翼（`rc_cessna_dual_cam`）；
- 机头 **FPV 前视相机** + 机腹 **下视相机**；
- ROS 2 桥接两个 Gazebo 相机话题；
- 下视画面做 ArUco 目标识别并标注；
- 合成画面通过 **UDP H.264 / RTP** 实时送到 QGroundControl（默认 **5602**）；
- FPV 作为画中画，下视/识别画面为主画面；
- 仍由 PX4 提供飞控动力学、GPS/IMU、MAVLink、任务和投放命令。

> 这套包解决的是“固定翼双相机 + QGC 实时视频 + ROS 2 图像桥”。它不把图片送回 MATLAB；目标坐标/弹道/航线仍由本项目地面端求解，后续可通过 ROS 2 或 UDP 再接。

![QGC 实时视频](docs/qgc_video_pip.png)

*QGroundControl 5.1.5 的视频小窗实时显示合成画面；画面中检测到 ArUco ID 0，并画出绿色目标框。*

本机实际部署与验证记录见 [VALIDATION.md](VALIDATION.md)。

本轮统一数据的截图包（Gazebo、QGC、下视相机、MATLAB、五边航线图）见 **[docs/demo/DEMO.md](docs/demo/DEMO.md)**：

![任务总览](docs/demo/05_mission_board.jpg)

## 端口与画面

| 端口 | 内容 | 说明 |
|---|---|---|
| **5602** | **本包的合成视频** | 下视识别主画面 + FPV 画中画，**QGC 应使用这个端口** |
| 5600 | PX4/Gazebo 自带原始 FPV | 可选；取决于 PX4 的 GStreamer 编码器是否可用 |
| 5601 | PX4/Gazebo 自带原始下视 | 可选；没有识别框 |
| 14550 | PX4 MAVLink | QGC 自动连接 |

5600/5601 是 PX4 SITL 的 `GstCameraSystem` 自动推流，不是本包生成的；部分机器上它会因为 NVIDIA 编码器回退失败而不工作。**本包的视频链路不依赖它**，QGC 固定看 5602 即可。

## 目录

```text
gazebo_sitl_ros2/
├─ README.md / INSTALL_WINDOWS.md / INSTALL_UBUNTU.md / QGC_VIDEO.md / VALIDATION.md
├─ docs/
│  ├─ demo/                       验证截图与统一演示数据
│  └─ hardware/                   实机采购/接线/刷机（CUAV V6X + RK3588）
├─ hardware/
│  ├─ params/parabola_v6x.params  实机 PX4 参数模板
│  └─ rk3588/mavlink-router.conf  RK3588 MAVLink 路由配置
├─ scripts/
│  ├─ setup_wsl.ps1              Windows 管理员：WSL2/Ubuntu + 防火墙
│  ├─ setup_ubuntu.sh            WSL Ubuntu：ROS2 Jazzy + Gazebo + PX4 + 依赖
│  ├─ install_px4_assets.sh      安装双相机固定翼模型/airframe/世界
│  ├─ build_ros2.sh              colcon build
│  ├─ run_sitl.sh                PX4 + Gazebo + ROS2 + 视频一条龙
│  ├─ run_ros2.sh                已有 PX4/Gazebo 时只启动 ROS2 桥
│  ├─ check_stack.sh             检查 Gazebo/ROS2/QGC/GStreamer/ArUco
│  ├─ run_qgc_windows.ps1        启动 Windows QGC（自动找路径）
│  └─ allow_qgc_firewall.ps1     Windows 防火墙放行 UDP 5600-5602/14550
├─ ground/
│  ├─ fly_mission.py             上传/监控五边任务（含 DO_GRIPPER 投放）
│  ├─ set_flight_modes.py        RC 模式开关映射（槽 3 = Mission）
│  └─ parabola_mode.py           SITL 一键进入 PARABOLA 模式
├─ px4_assets/
│  ├─ models/rc_cessna_dual_cam/  固定翼 + FPV + 下视相机 SDF
│  ├─ models/parabola_arucotag/   2m ArUco ID 0 目标
│  ├─ worlds/parabola_baylands.sdf 官方 Baylands + 五边靶标
│  └─ airframes/22000_gz_rc_cessna_dual_cam
├─ ros2_ws/src/parabola_gz_bridge/
│  ├─ launch/sitl_cameras.launch.py
│  └─ parabola_gz_bridge/vision_video_node.py
└─ QGC_VIDEO.md                    QGC 视频设置与排查
```

## 先决条件

- Windows 11 + WSL2 + WSLg（图形界面）；
- Ubuntu 24.04（匹配 ROS 2 Jazzy + Gazebo Harmonic）；
- PX4-Autopilot（`main` 或与 Gazebo 匹配的稳定版）；
- QGroundControl Windows（已验证 5.1.5）；
- 本机硬件：Ultra 7 255HX / 32GB / RTX 5060 完全够用。

## 快速开始

### 1. Windows：安装 WSL2 + 防火墙

**管理员 PowerShell**：

```powershell
cd D:\parabola\gazebo_sitl_ros2
Set-ExecutionPolicy -Scope Process Bypass
.\scripts\setup_wsl.ps1
```

按提示重启。然后打开 “Ubuntu 24.04” 终端。

### 2. WSL Ubuntu：安装 ROS 2 / Gazebo / PX4

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/setup_ubuntu.sh
```

这一步会下载较多内容（ROS 2、Gazebo、PX4、GStreamer），第一次通常需要 30–90 分钟，取决于网络；GitHub 较慢时脚本会使用 PX4 源码目录的已有克隆。

### 3. 检查/重装 PX4 资产（可选）

`setup_ubuntu.sh` 已自动安装双相机模型、ArUco 世界和 airframe，并构建 ROS 2 工作空间。只有在你改了 PX4 路径或资产后才需要重跑：

```bash
bash scripts/install_px4_assets.sh
bash scripts/build_ros2.sh
```

默认 PX4 路径 `~/PX4-Autopilot`，可通过 `PX4_DIR=/path/to/PX4-Autopilot` 覆盖。

### 4. 启动

```bash
bash scripts/run_sitl.sh
```

它会：

- 启动 PX4 + Gazebo（WSLg 图形界面）；
- 等待相机话题；
- 启动 ROS 2 桥和视频节点；
- 向 QGC 发送 UDP H.264（默认 `127.0.0.1:5602`）。

Gazebo 图形窗口由 WSLg 显示。若窗口暂时被其他窗口挡住，用 Windows 任务栏/Alt+Tab 切回即可；本包也提供了 `/gui/screenshot` 验证方式（见 [VALIDATION.md](VALIDATION.md)）。

### 5. QGC 设置

先启动 QGC，再在 **Application Settings → Video** 设置：

- Source: **UDP h.264 Video Stream**
- UDP URL/Port: **`0.0.0.0:5602`**
- Aspect Ratio: Auto

也可以直接写入（本机 QGC 5.1.5 已验证不会崩溃）：

```ini
[Video]
videoSource=UDP h.264 Video Stream
udpUrl=0.0.0.0:5602
```

Windows 下可直接运行：

```powershell
.\scripts\run_qgc_windows.ps1
```

QGC 的 MAVLink 会自动连接 `udp:14550`；若 PX4 重启后显示 `Comms Lost`，点一下 Disconnect/Connect 或重启 QGC 即可。

![QGC 实时画面](docs/qgc_stream_screenshot.jpg)

*Fly 视图：地图 + 左下角实时视频小窗；截图时 PX4 刚重启，故显示 `Comms Lost`，视频链路仍正常。*

Windows 防火墙需放行 UDP **5600-5602/14550**；脚本已包含，详见 [QGC_VIDEO.md](QGC_VIDEO.md)。

## 画面布局

- **主画面**：下视相机，ArUco 目标识别框/ID/中心点；
- **左下角画中画**：FPV 前视；
- 顶部：`PARABOLA SITL / DOWN + TARGET`；
- 底部：目标状态、QGC 端口、FPS。

QGC 只有一路视频接收，所以采用“下视主画面 + FPV 画中画”的合成流；这同时满足“看到摄像头画面”和“看到识别目标画面”。

![识别画面](docs/tag_detected_annotated.jpg)

*10 m 高度、零重力悬停验证：DICT_4X4_50 ID 0，绿框与中心十字由 `vision_video_node` 绘制。*

### 默认世界、五边航线与目标

- 世界：`parabola_baylands`，官方 **Baylands** 模型（跑道、草地、树木、水面和园区建筑），首次运行会从 Gazebo Fuel 下载约 150 MB；
- 目标模型：`parabola_arucotag`，`DICT_4X4_50` ID 0，2m × 2m；
- 目标放在下风边航线正下方，局部坐标 `(60, 120)`，高度 `z=0.02`；
- 经典五边航线（局部坐标，单位 m）：

  | 航段 | 坐标 (N,E) | 高度 |
  |---|---|---|
  | HOME/起飞 | (0,0) | 0→30 |
  | 1 UPWIND | (150,0) | 30 |
  | 2 CROSSWIND | (150,120) | 30 |
  | 3 DOWNWIND/靶标 | (60,120) | 30 |
  | 4 BASE | (0,300) | 30 |
  | 5 FINAL/LAND | (0,0) | 30→0 |

- 航线图见 [docs/demo/06_five_leg_route.png](docs/demo/06_five_leg_route.png)；
- 目标只有 visual、没有 collision，不会影响滑跑；
- 修改目标位置时编辑 `px4_assets/worlds/parabola_baylands.sdf` 中 `parabola_arucotag` 的 `<pose>`，保持 z≈0.02。

## 手动起飞 / 五边飞行

固定翼 SITL 不会自动起飞。启动后在 QGC 的 Actions 里执行 Takeoff，或在 PX4 控制台：

```bash
commander takeoff
```

也可以上传本包的五边任务：

```bash
python3 ground/fly_mission.py --target-n 60 --target-e 120 --base-north 300 --upload-only
```

然后在 QGC 的 Mission 页面检查 8 个任务项并执行。任务顺序为：起飞→上风边→侧风边→下风边（靶标正上方，**DO_GRIPPER 投放**）→下风边终点→基线边→着陆。

> 当前 PX4 固定翼自动起飞仍在调参；首次试飞建议先在 QGC 中手动 Takeoff，稳定后再执行五边任务。

## 飞行模式：一键进入 PARABOLA 五边任务

本包把 PX4 的 `AUTO.MISSION` 固定映射到遥控器**第 5 通道的第 3 档**，作为 PARABOLA 任务的专用模式：

| 档位 | PWM | PX4 模式 | 用途 |
|---|---|---|---|
| 1 | 1000 | Manual | 手动 |
| 2 | 1200 | Position / Cruise | 巡航 |
| 3 | **1400** | **Mission** | **PARABOLA 五边任务** |
| 4 | 1600 | Hold | 等待/悬停 |
| 5 | 1800 | Return | 返航 |
| 6 | 2000 | Land | 着陆 |

写入映射并持久化：

```bash
python3 ground/set_flight_modes.py --channel 5
```

脚本会设置 `RC_MAP_FLTMODE=5`、`COM_FLTMODE1..6`，并通过 `MAV_CMD_PREFLIGHT_STORAGE` 保存参数。QGC 的 **Vehicle Setup → Flight Modes** 会显示同一组映射。

SITL 没有真实遥控器时，脚本还会把模拟接收机标定为 8 通道（`RC_CHAN_CNT=8`、四个摇杆映射、`COM_RC_IN_MODE=2`），这样 `RC_CHANNELS_OVERRIDE` 模拟的开关档位才会被 PX4 的 `manual_control` 接受。**真机请先在 QGC 完成 RC 校准，并加 `--no-rc-setup` 跳过这段 SITL 标定。**

一键操作：

1. 先上传五边任务（Mission 模式要求机上有任务，否则 PX4 会拒绝切换）：

   ```bash
   python3 ground/fly_mission.py --target-n 60 --target-e 120 --base-north 300 --upload-only
   ```

2. 解锁飞机（QGC Actions → Arm，或遥控器解锁）。
3. 把遥控器飞行模式开关拨到**第 3 档**。QGC 顶部状态应从 `Hold`/`Manual` 变为 **`Mission`**，飞机按已上传的五边任务飞行，并在下风边靶标处执行 `DO_GRIPPER` 投放。

SITL 演示时没有物理遥控器，可用下面的脚本模拟同一个开关动作：

```bash
# 模拟第 5 通道 1 档 -> 3 档（默认保持 8 秒）
python3 ground/parabola_mode.py --method switch

# 或者直接发送 AUTO.MISSION，等价于 QGC 模式下拉里选 Mission
python3 ground/parabola_mode.py --method mavlink
```

三种方式最终都是 PX4 的 `AUTO.MISSION`；区别只是入口是遥控器开关、SITL 开关模拟，还是 MAVLink 模式命令。QGC 看到的模式名都是 **Mission**。

## 实机硬件与刷机

实机核心硬件已确定：

| 角色 | 选定型号 |
|---|---|
| 飞控 | **CUAV Pixhawk V6X v2**（FMUv6X / STM32H7） |
| 伴飞电脑 | **Orange Pi 5 Plus 16GB**（Rockchip RK3588） |

完整采购清单、接线和刷机步骤：

- [实机硬件总览](docs/hardware/README.md)
- [采购清单 BOM](docs/hardware/BOM.md)
- [供电/串口/Ethernet/投放接线](docs/hardware/WIRING.md)
- [CUAV V6X 刷 PX4 + Orange Pi 刷 Ubuntu + ROS 2 部署](docs/hardware/FLASHING.md)
- [实机 PX4 参数模板](hardware/params/parabola_v6x.params)
- [RK3588 mavlink-router 配置](hardware/rk3588/mavlink-router.conf)

关键约定：

- V6X v2 的 PX4 目标是 `cuav_fmu-v6x_default`（PX4 ≥ 1.17.0）；v1 是 `px4_fmu-v6x_default`，**两者固件不通用**；
- V6X 不给舵机供电，必须外接 5V/6V BEC；V6X 电池监测走 **CAN PMU lite**，不用 ADC 分压；
- Orange Pi 与 V6X 用 **TELEM2 ↔ UART6_M1（pin 8/10，3.3V，共地）**，不要接 TELEM 的 5V；
- 实机用 PX4 标准固定翼 airframe；`22000_gz_rc_cessna_dual_cam` 仅用于 Gazebo SITL，**不要刷到实机**。

> 实机仍处于采购/装配阶段，尚未上机飞行验证；上面的文档是可执行的工程手册，不是飞行安全认证。

## 重要限制

- 这套包没有把 Gazebo 图像送回 MATLAB；目标坐标/弹道/航线下达仍由地面端项目处理。
- 实机 CUAV V6X v2 + Orange Pi 5 Plus 仍在采购/装配阶段，**尚未上机飞行验证**；`docs/hardware/` 是刷机与接线手册，不是飞行安全认证。
- 当前 `vision_video_node.py` 读取 Gazebo 话题；实机需要改成 V4L2/ROS 2 图像源，这是后续软件适配项。
- PX4 固定翼 SITL 需要手动起飞（或使用 PX4 的 takeoff 命令）；本项目 `MissionRunner` 不支持自动起飞。
- `rc_cessna_dual_cam` 以 PX4 `rc_cessna` 为基准；PX4/Gazebo 版本升级后，SDF/airframe 可能需要同步。
- WSLg 的 Gazebo GUI 实测为软件渲染（llvmpipe / copy mode）。如果 OpenGL 黑屏，使用 `LIBGL_ALWAYS_SOFTWARE=1`（仍是图形界面，只是软件渲染）。
- QGC 的 UDP H.264 需要 Windows 防火墙/正确的 WSL 网络模式；推荐 `.wslconfig` 的 `networkingMode=mirrored`。
- QGC 5.1.5 可能弹出“固件缺少参数 `FW_ARP_MODE`、`CBRK_AIRSPD_CHK`”的提示。这是因为 PX4 源码浅克隆没有 tag，`AUTOPILOT_VERSION` 报告为 `0.0.0`，QGC 选用了不匹配的参数元数据；**不是链路断开，也不影响模式切换和视频**。
- 本机 QGC 5.1.5 已验证：**5602** 合成流可正常播放并显示识别框；5600 是 PX4 自带原始 FPV，**不要**把 QGC 指到 5600 期待识别画面。
- 若 QGC 在某些 Windows/远程桌面环境启用视频时崩溃，优先更新显卡驱动，或使用安装程序的 GPU Compatibility/Safe Mode；也可以先在界面里保持 Video=Disabled 启动，再设置 5602。
- PX4 自带的 `GstCameraSystem` 在部分机器上会尝试 `GstNvAutoGpuH264Enc` 并失败（`rc-mode` 属性不存在），只影响 5600/5601 原始流，不影响本包 5602 合成流。

## 后续接入

- 把 ROS 2 的 `/parabola/target/status` JSON 接到地面 MATLAB/规划器；
- 增加相机 `camera_info` 桥，做目标像素→地面的投影；
- 增加 PX4 uXRCE-DDS 或 MAVLink 桥，把飞行状态/任务与视觉统一；
- 增加自动起飞/投放机构仿真。

## GitHub

仓库：<https://github.com/hlyzls/parabola-gazebo-sitl>

```bash
git clone https://github.com/hlyzls/parabola-gazebo-sitl.git
```

日常改动一键提交并推送（Windows PowerShell）：

```powershell
.\scripts\sync_github.ps1 -Message "Update PARABOLA project"
# 如果 git 直连被重置，走本机 FlClash：
.\scripts\sync_github.ps1 -Message "Update PARABOLA project" -Proxy http://127.0.0.1:7890
```

`build/`、`install/`、`log/`、`.venv/`、`__pycache__/` 已在 `.gitignore` 中排除。验证截图在 `docs/`。
