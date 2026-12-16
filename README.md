# PARABOLA 固定翼自主打击演示（Gazebo + ROS 2 + QGC 实时视频）

这是一套**固定翼** Gazebo/ROS 2 仿真与地面站演示包，当前主流程为**开放场地自主打击任务**：

- 开放、无障碍的 `parabola_open_field` 场地，固定翼在跑道上滑跑起飞；
- 机头 **FPV 前视相机**、机腹 **下视相机**，以及 **前向 LiDAR / 下向 LiDAR**；
- 下视相机做 ArUco 目标识别（绿色框/ID/中心点），用图像时间戳 + 飞机位姿把像素投影成地面坐标；
- 先按粗略搜索航线飞行，发现目标后自动规划 **Dubins 最优打击航线**；
- 机腹挂载**独立物理载荷模型** `parabola_payload`，在计算好的投放点释放，继承飞机速度、受重力下落；
- 记录**实际仿真落点**并计算脱靶量（实测约 **4–5 cm**，满足 `< 0.10 m` 要求）；
- 落地后自动切换到 **RTL** 沿 Dubins 航线返航，回到起点上空进入 Hold；
- 任务导演通过模拟 PX4 MAVLink 向 QGroundControl 推送心跳/位置/姿态/模式（起飞→任务→RTL→Hold）；
- 下视识别画面 + FPV 画中画 + 两块 LiDAR 扫描面板合成为一路 H.264/RTP（UDP **5602**）显示在 QGC。

> 旧版 PX4 飞行路径与 Baylands 五边演示仍保留（模型/世界/脚本/截图都在），但 PX4 固定翼自动起飞在该 SITL 中不稳定，**新的自主打击演示不依赖 PX4 飞行**，由 `ground/parabola_mission.py` 作为任务导演用 Gazebo 速度控制和模拟 MAVLink 完成全流程。

![目标检测 + LiDAR 合成画面](docs/strike_target_detected.jpg)

*QGC 5602 合成流：下视相机识别到 ArUco ID 0，右侧为前向/下向 LiDAR 顶视图，左下为 FPV 画中画。*

本机实际部署与验证记录见 [VALIDATION.md](VALIDATION.md)；历史 Baylands 五边截图包见 [docs/demo/DEMO.md](docs/demo/DEMO.md)。

## 端口与画面

| 端口 | 内容 | 说明 |
|---|---|---|
| **5602** | **本包合成视频流** | 下视识别主画面 + FPV 画中画 + 前向/下向 LiDAR 面板，**QGC 选这个端口** |
| **14550** | **模拟 MAVLink 遥测** | 任务导演发送 PX4 心跳/位置/姿态/模式，QGC 自动连接即可看到飞机状态 |
| 5600 / 5601 | PX4 SITL 自带原始 FPV / 下视 | 仅旧版 PX4 路径可能使用，没有识别框/LiDAR；本包演示不依赖 |

QGC 视频设置：

- Source: **UDP h.264 Video Stream**
- UDP URL/Port: **`0.0.0.0:5602`**
- Aspect Ratio: Auto

也可以直接写入 `QGroundControl.ini`：

```ini
[Video]
videoSource=UDP h.264 Video Stream
udpUrl=0.0.0.0:5602
```

QGC 的 MAVLink 会自动监听 `udp:14550` 并接收本演示任务导演发来的遥测；屏幕顶部模式会随任务阶段显示 `Takeoff` / `Mission` / `RTL` / `Hold`（PX4 自定义模式编码）。

## 目录

```text
gazebo_sitl_ros2/
├─ README.md / INSTALL_WINDOWS.md / INSTALL_UBUNTU.md / QGC_VIDEO.md / VALIDATION.md
├─ docs/
│  ├─ strike_target_detected.jpg  目标检测 + LiDAR 合成画面（本次验证）
│  ├─ strike_lidar_composite.jpg  巡航段 LiDAR + FPV + 下视画面
│  ├─ demo/                       验证数据与历史 Baylands 演示截图包
│  └─ hardware/                   实机采购/接线/刷机（CUAV V6X + RK3588）
├─ hardware/
│  ├─ params/parabola_v6x.params  实机 PX4 参数模板
│  └─ rk3588/mavlink-router.conf  RK3588 MAVLink 路由配置
├─ scripts/
│  ├─ setup_wsl.ps1               Windows 管理员：WSL2/Ubuntu + 防火墙
│  ├─ setup_ubuntu.sh             WSL Ubuntu：ROS2 Jazzy + Gazebo + PX4 + 依赖
│  ├─ install_px4_assets.sh       安装固定翼/载荷/靶标模型、世界、airframe
│  ├─ build_ros2.sh               colcon build
│  ├─ run_strike_demo.sh          自主打击一条龙：Gazebo + ROS2/视频 + 任务导演
│  ├─ run_sitl.sh                 同 run_strike_demo.sh（兼容旧入口）
│  ├─ run_ros2.sh                 已有 Gazebo 时只启动 ROS2 桥/视觉/视频
│  ├─ run_px4.sh                  旧版 PX4 固定翼路径（Baylands）
│  ├─ check_stack.sh              检查 Gazebo/ROS2/QGC/GStreamer/ArUco/资产
│  ├─ run_qgc_windows.ps1         启动 Windows QGC
│  └─ allow_qgc_firewall.ps1      Windows 防火墙放行 UDP 5600-5602/14550
├─ ground/
│  ├─ parabola_mission.py         自主打击任务导演（视觉锁定/航线规划/投放/落点/RTL/MAVLink）
│  ├─ telemetry.json              任务实时遥测（运行后生成，已 gitignore）
│  ├─ demo_director.py            旧版脚本化姿态/MAVLink 演示
│  ├─ fly_mission.py              旧版 PX4 五边任务上传/监控
│  └─ parabola_ground_node.py     旧版地面投影/MATLAB 字段
├─ px4_assets/
│  ├─ gz_server.config            standalone Gazebo server 插件配置
│  ├─ models/rc_cessna_strike/    固定翼 + 双相机 + 前/下 LiDAR + 速度控制 + 位姿发布
│  ├─ models/parabola_payload/    机腹独立载荷（惰性训练弹，速度控制 + 位姿发布）
│  ├─ models/rc_cessna_dual_cam/  旧版双相机固定翼（PX4 路径）
│  ├─ models/parabola_arucotag/   2 m ArUco ID 0 靶标
│  ├─ worlds/parabola_open_field.sdf  开放场地（当前主世界）
│  ├─ worlds/parabola_baylands.sdf    旧版 Baylands + 五边靶标
│  └─ airframes/22000_gz_rc_cessna_dual_cam  旧版 PX4 airframe
├─ ros2_ws/src/parabola_gz_bridge/
│  ├─ launch/sitl_cameras.launch.py
│  └─ parabola_gz_bridge/vision_video_node.py  识别 + LiDAR 顶视图 + 合成推流
└─ QGC_VIDEO.md
```

## 先决条件

- Windows 11 + WSL2 + WSLg（图形界面；也可 `HEADLESS=1` 无界面运行）；
- Ubuntu 24.04（ROS 2 Jazzy + Gazebo Harmonic）；
- PX4-Autopilot 源码/资源目录（用于提供 Gazebo 模型/世界资源与旧版路径，默认 `~/PX4-Autopilot`）；
- QGroundControl Windows（已验证 5.1.5）。

## 快速开始

### 1. Windows：安装 WSL2 + 防火墙

**管理员 PowerShell**：

```powershell
cd D:\parabola\gazebo_sitl_ros2
Set-ExecutionPolicy -Scope Process Bypass
.\scripts\setup_wsl.ps1
```

按提示重启。之后打开 “Ubuntu 24.04” 终端。

### 2. WSL Ubuntu：安装 ROS 2 / Gazebo / PX4 依赖

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/setup_ubuntu.sh
```

首次安装耗时较长（ROS 2、Gazebo、PX4、GStreamer）；GitHub 慢时沿用已有 PX4 克隆。

### 3. 安装/刷新 Gazebo 资产（可重复执行）

```bash
bash scripts/install_px4_assets.sh
bash scripts/build_ros2.sh
```

会安装：`rc_cessna_strike`、`parabola_payload`、`rc_cessna_dual_cam`、`parabola_arucotag` 模型，`parabola_open_field` / `parabola_baylands` / `parabola_aruco` 世界，以及旧版 airframe 22000。默认 PX4 路径 `~/PX4-Autopilot`，可用 `PX4_DIR=...` 覆盖。

### 4. 启动自主打击演示

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/run_strike_demo.sh
# 或者兼容旧入口：
bash scripts/run_sitl.sh
```

脚本会：

1. 刷新 Gazebo 资产；
2. 启动 standalone Gazebo（默认带 GUI；`HEADLESS=1` 只启动 server），使用 `parabola_open_field` 世界和 `px4_assets/gz_server.config`；
3. 启动 ROS 2 相机桥 + `vision_video_node`（ArUco 识别、LiDAR 顶视图、UDP 5602 合成推流）；
4. 在前台启动 `ground/parabola_mission.py`，自动完成起飞→搜索→锁定→最优航线→投放→落点测量→RTL→Hold，同时向 UDP 14550 发送模拟 MAVLink。

启动说明：

- 1 kHz 物理步长 + 软件渲染下，第一批相机帧/状态话题可能需要约 30–90 s 才就绪；任务导演会自动等待 `/parabola/target/status` 就绪后再起飞，期间 QGC 视频可能短暂黑屏/等待，属正常启动过程。
- Gazebo GUI 由 WSLg 显示；无显示环境自动退回 headless server。日志：`/tmp/parabola_gz.log`、`/tmp/parabola_ros2.log`。
- 按 `Ctrl+C` 停止全部进程。
- WSL 使用 NAT 时，用 `QGC_HOST=<Windows 主机 IP> bash scripts/run_strike_demo.sh`（视频和 MAVLink 都会发往该地址；推荐 `.wslconfig` 使用 `networkingMode=mirrored`）。

### 5. 启动 QGC 并观察

Windows PowerShell：

```powershell
.\scripts\run_qgc_windows.ps1
```

QGC 设置 Video 为 `UDP h.264 Video Stream / 0.0.0.0:5602`；MAVLink 自动连接 `udp:14550`。

演示中可以看到：

- 合成视频：下视相机识别靶标 + FPV 画中画 + 右侧 FRONT LIDAR / DOWN LIDAR 面板；
- 模式变化：`Takeoff` → `Mission` → `RTL` → `Hold`；
- 地面端遥测 JSON：`ground/telemetry.json` 实时更新（阶段、目标估计、投放点、落点、脱靶量等）。

## 自主打击任务流程

主世界 `px4_assets/worlds/parabola_open_field.sdf`：

- 1200 m × 1200 m 平坦草地，跑道沿 `x` 轴（`x=-20..220, y=0`）；起飞区无障碍；
- 目标 `parabola_arucotag`（`DICT_4X4_50` ID 0，2 m × 2 m）位于局部坐标 **`(60, 120)`**、高度 `z=0.02`；
- 另有航站楼、指挥塔、村庄、树木和四座山丘，用于 LiDAR 回波与航线避障检查；
- 物理步长 `1 ms`（1000 Hz），PosePublisher 1 kHz，保证投放触发与落点测量时间分辨率。

任务状态机（`ground/parabola_mission.py`）：

| 阶段 | 行为 |
|---|---|
| `INIT` | 等待视觉链路出图，重置飞机/载荷到跑道起点 |
| `TAKEOFF` | 速度控制滑跑并爬升到 30 m |
| `ROUGH_ROUTE` | 粗略搜索航线：`(150,0)→(150,120)→(60,120)→(0,120)→(0,300)→(0,0)`（约五边） |
| `ACQUIRE` | 下视相机识别到目标后保持航向，收集多帧观测并取中值 |
| `STRIKE_ROUTE` | 规划并跟踪最优打击航线（Dubins） |
| `FINAL` | 沿最终攻击航向 120 m 进近，横迹误差闭环修正，预测落点到达目标时投放 |
| `FALL` | 载荷以释放瞬间飞机速度 + 重力 `g=9.80665` 自由下落；1 kHz 检测地面接触并测量实际落点 |
| `RTL` | 从落点区域规划 Dubins 返航航线回起点，模式显示 `RTL` |
| `COMPLETE` | 在起点上空 Hold，载荷保持在实际落点地面 |

关键算法与约定：

- **坐标**：局部 `x=N`、`y=E`、`z=up`；偏航 `0=+x`，正向朝 `+y`；
- **目标定位**：取 `/parabola/target/status` 中的 `image_stamp`，插值该时刻飞机位姿；按 `1280×720`、HFOV 40°（`fx=fy=1758.3`）、下视相机偏移 `(0.03, 0, -0.12)` 构造三维射线，与 `z=0.02` 地面求交；多帧取中值（最近一次验证目标估计误差 **1.25 cm**）；
- **最优打击航线**：枚举最终航向 `0°..355°`（步长 5°），转弯半径 45 m，最终直线段 120 m，对每个候选计算最短 Dubins 路径（LSL/RSR/LSR/RSL/RLR/LRL）并检查山丘安全间距，选择总航程最短的 `STRIKE_ROUTE + FINAL`；
- **投放触发**：`FINAL` 阶段根据实际飞机速度（由位姿历史差分得到，而不是指令值）和当前高度计算落地时间 `t_fall = sqrt(2*(h - r)/g)`，当预测落点沿最终航向到达目标时在 1 kHz 循环中触发释放，不对载荷位置做水平瞬移；
- **载荷模型**：`parabola_payload` 是独立模型；挂载阶段由速度控制跟踪机腹挂点；释放后按 `v_release` + 重力抛物线运动；地面接触用实际仿真位姿插值检测，脱靶量分别对估计目标和真实目标 `(60,120)` 计算；
- **模拟 MAVLink**：`udpout:<QGC_HOST>:14550` 发送 sysid=1 固定翼/PX4 心跳、`GLOBAL_POSITION_INT`、`ATTITUDE`、`VFR_HUD`、`SYS_STATUS`，并响应任务上传请求；PX4 自定义模式编码：Takeoff `(4<<16)|2`、Mission `(4<<16)|4`、RTL `(4<<16)|5`、Hold `(4<<16)|3`。

最近一次完整验证结果（详见 [VALIDATION.md](VALIDATION.md)）：

| 项目 | 数值 |
|---|---|
| 目标真实位置 | `(60.000, 120.000)` m |
| 视觉估计位置（17 帧中值） | `(59.9924, 119.9901)` m（误差 **1.25 cm**） |
| 规划结果 | 航向 **25°**，RSL，Dubins 320.7 m + 最终段 120 m |
| 释放点 | `(15.673, 99.271)`，高度 29.35 m；速度 `(18.14, 8.46)` m/s |
| 自由落体时间 | 2.444 s（实测地面接触 2.445 s） |
| 实际落点 | `(60.0169, 119.9586)` m |
| **落点误差（对真实靶标）** | **4.48 cm（< 0.10 m）** |
| 返航 | Dubins LSL 385.9 m → 起点上空 Hold |
| 载荷静止高度 | 约 0.049 m（保持在地面） |

## 画面布局与 LiDAR

![LiDAR 合成画面](docs/strike_lidar_composite.jpg)

- **主画面**：下视相机，ArUco 识别框/ID/中心点；
- **左下角**：FPV 前视画中画；
- **右上**：`FRONT LIDAR` 顶视图（机头安装，水平 ±60°、垂直 -45°~+15°、量程 0.4–100 m、80 m 距离环；可见前方地面弧线与障碍回波）；
- **右下**：`DOWN LIDAR` 顶视图（机腹安装，水平 360°、垂直 -89°~-35° 地面锥形扫描、量程 0.35–80 m、45 m 距离环；30 m 高度可见多圈地面扫描环）；
- 顶部：`PARABOLA SITL / DOWN + TARGET`；底部：目标状态、高度/地速；右上：FPS 与 UDP 端口。

LiDAR 点云同时发布在 ROS 2 话题：

- `/parabola/lidar/front/annotated`、`/parabola/lidar/down/annotated`（渲染面板图像）；
- `/parabola/composite`（完整 1280×720 合成画面，便于截图/调试）；
- `/parabola/target/status`（JSON：检测像素、`image_stamp`、LiDAR 点数/最近距离、FPS）。

> 说明：本包不改动 Gazebo 自带 LiDAR 驱动；`vision_video_node` 直接通过 `gz.transport13` 订阅 Gazebo `PointCloudPacked` 点云话题 `/parabola/front_lidar/points/points` 与 `/parabola/down_lidar/points/points`，自行绘制顶视图面板，因此不依赖 ROS `ros_gz_bridge` 对点云消息的支持。

## 旧版 PX4 固定翼路径（保留）

旧版路径仍可用：

```bash
bash scripts/run_px4.sh                         # PX4 + Gazebo，默认 parabola_baylands
WORLD=parabola_baylands bash scripts/run_ros2.sh
```

历史文档与截图：

- Baylands 五边脚本化演示截图包：[docs/demo/DEMO.md](docs/demo/DEMO.md)
- 旧版 PX4 任务上传：`ground/fly_mission.py`
- 一键 PARABOLA 模式（RC 第 5 通道第 3 档）：`ground/set_flight_modes.py`、`ground/parabola_mode.py`
- 旧版 `parabola_baylands` 世界和 22000 airframe 默认世界已恢复为 Baylands，避免与开放场地世界中的 `rc_cessna_dual_cam_0` 模型重名冲突。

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

- 本次自主打击演示使用 **standalone Gazebo + 速度控制 + Python 任务导演 + 模拟 MAVLink**；不经过 PX4 飞控动力学。PX4 固定翼 SITL 的自动起飞/长航时飞行在本机实测不稳定，因此旧版 PX4 路径仅作保留。
- 模拟载荷是独立动力学模型由任务导演通过 `VelocityControl` 按重力抛物线驱动（非 Gazebo DetachableJoint 约束分离）；落点误差是实际仿真载荷位姿与真实靶标的距离，不是把载荷直接摆到目标上。
- 本包没有把 Gazebo 图像送回 MATLAB；目标坐标/弹道/航线由 ROS 2 地面端/任务导演求解，`ground/telemetry.json` 可供 MATLAB 或其它监控读取。
- 实机 CUAV V6X v2 + Orange Pi 5 Plus 仍在采购/装配阶段，**尚未上机飞行验证**；`docs/hardware/` 是刷机与接线手册，不是飞行安全认证。
- 当前 `vision_video_node.py` 读取 Gazebo 话题；实机需要改成 V4L2/ROS 2 图像源，这是后续软件适配项。
- 1 kHz 物理步长 + WSLg 软件渲染时，Gazebo 初次出图/状态就绪可能需要约 30–90 s，整体仿真实时因子约 0.85–0.9；这是为 `< 10 cm` 投放精度付出的启动/性能代价。
- QGC 5.1.5 可能弹出“固件缺少参数 `FW_ARP_MODE`、`CBRK_AIRSPD_CHK`”的提示（旧版 PX4 路径）；本演示的模拟 MAVLink 不一定上报完整参数/FW 版本，QGC 若提示参数差异，不影响视频和基本遥测显示。
- 若 QGC 在某些 Windows/远程桌面环境启用视频时崩溃，优先更新显卡驱动，或使用安装程序的 GPU Compatibility / Safe Mode；也可以先在界面里保持 Video=Disabled 启动，再设置 5602。
- PX4 自带的 `GstCameraSystem` 在部分机器上会尝试 `GstNvAutoGpuH264Enc` 并失败（`rc-mode` 属性不存在），只影响 5600/5601 原始流，不影响本包 5602 合成流。

## 后续接入

- 实机侧把下视相机/LiDAR 换成真实设备数据源，并保留 `/parabola/target/status` 与 LiDAR 面板接口；
- 把 ROS 2 的 `/parabola/target/status`、`/parabola/composite`、`ground/telemetry.json` 接到 MATLAB/其它地面端；
- 实机投放机构（舵机/电磁阀）通过 PX4 或伴飞电脑 GPIO 触发，替换当前仿真载荷模型；
- 增加相机 `camera_info` 桥与更精细的内参标定，用于真实镜头畸变校正。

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
