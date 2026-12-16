# 本机部署与验证记录

## 环境

- Windows 11（Build 26300），WSL2，WSLg，16 vCPU / 16 GB
- Ubuntu 24.04.5 LTS
- 项目路径：`D:\parabola\gazebo_sitl_ros2`（WSL 内 `/mnt/d/parabola/gazebo_sitl_ros2`）
- PX4：`main`（提交 `1b9faa6b`），`~/PX4-Autopilot`
- Gazebo：Harmonic 8.16.0（系统 `/usr/bin/gz`）
- ROS 2：Jazzy，`ros_gz_bridge` / `ros_gz_image` / `cv_bridge`
- QGC：5.1.5（Windows，`C:\Users\lee\QGroundControl`）

## 已验证

### 1. PX4 SITL 构建

```text
[1892/1892] Linking CXX shared library src/examples/dyn_hello/examples__dyn_hello.px4mod
```

`make px4_sitl` 完成，生成 `build/px4_sitl_default/bin/px4`。

### 2. 自定义模型 / 世界 / airframe

`scripts/install_px4_assets.sh` 已安装：

- `Tools/simulation/gz/models/rc_cessna_dual_cam`
- `Tools/simulation/gz/models/parabola_arucotag`
- `Tools/simulation/gz/worlds/parabola_aruco.sdf`
- `ROMFS/px4fmu_common/init.d-posix/airframes/22000_gz_rc_cessna_dual_cam`
- `CMakeLists.txt` 已加入 22000

`gz sdf -k` 对模型和世界均返回 **Valid**。

### 3. SITL 启动与相机话题

启动：

```bash
cd ~/PX4-Autopilot/build/px4_sitl_default
source ./gz_env.sh
HEADLESS=1 PX4_SYS_AUTOSTART=22000 PX4_GZ_WORLD=parabola_aruco ./bin/px4 -d
```

日志确认：

```text
INFO [init] Gazebo simulator 8.16.0
INFO [init] Starting gazebo with world: .../parabola_aruco.sdf
INFO [gz_bridge] world: parabola_aruco, model: rc_cessna_dual_cam_0
INFO [init] Setting camera to follow rc_cessna_dual_cam_0
```

`gz topic -l` 包含：

```text
/world/parabola_aruco/model/rc_cessna_dual_cam_0/link/fpv_camera_link/sensor/fpv_camera/image
/world/parabola_aruco/model/rc_cessna_dual_cam_0/link/down_camera_link/sensor/down_camera/image
```

两路相机均实际出图（5 秒内 `gz topic -e` 收到 GB 级图像数据），说明 headless 渲染也正常。

### 4. ROS 2 桥 + 视觉节点

```bash
cd /mnt/d/parabola/gazebo_sitl_ros2
QGC_PORT=5602 bash scripts/run_ros2.sh
```

实测：

- 下视 ROS 话题约 8–18 Hz（受 Gazebo 实时因子影响），节点内部合成 30 fps；
- `/parabola/target/annotated` 正常发布；
- `/parabola/target/status` JSON 示例：

```json
{"detected": true, "stamp": 1797089406.52, "marker_id": 0,
 "pixel_u": 639.5, "pixel_v": 365.0,
 "pixel_size_px": 263.5, "area_px": 69432.0,
 "fps": 30.3, "qgc_host": "127.0.0.1", "qgc_port": 5602}
```

### 5. ArUco 识别（10 m 高度）

为了在静止状态下验证识别，临时将世界重力设为 0，并把飞机 `set_pose` 到目标上方 `(80, 0, 10)`：

```bash
gz service -s /world/parabola_aruco/set_physics --reqtype gz.msgs.Physics \
  --reptype gz.msgs.Boolean --timeout 2000 --req 'gravity: {x: 0, y: 0, z: 0}'
gz service -s /world/parabola_aruco/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "rc_cessna_dual_cam_0", position: {x: 80, y: 0, z: 10}, orientation: {x: 0, y: 0, z: 0, w: 1}'
```

结果：稳定检测到 `DICT_4X4_50` **ID 0**，中心 `(639.5, 365.0)`，边长约 **264 px**，并输出绿色框/中心十字/ID 标签。

![识别画面](docs/tag_detected_annotated.jpg)

> 目标材质最初是纯 PBR `<metal>`，在 Gazebo 里渲染成纯黑；已增加 `<diffuse>1 1 1 1</diffuse>` / `<specular>`，白底和黑格正常显示后识别成功。

### 6. 合成 H.264/RTP（5602）

`vision_video_node` 的流水线：

```text
appsrc(BGR 1280x720@30) → videoconvert(I420) → x264enc(zerolatency, 4000 kbps)
→ rtph264pay(pt=96, config-interval=1) → udpsink(127.0.0.1:5602)
```

WSL 内用 GStreamer 接收：

```bash
gst-launch-1.0 udpsrc port=5602 \
  caps="application/x-rtp,media=video,encoding-name=H264,payload=96" \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert \
  ! jpegenc ! multifilesink location=/tmp/qgc_frames/frame_%03d.jpg max-files=20
```

12 秒收到 **349 帧**（约 29 fps），画面包含标题、识别框、FPV 画中画和 FPS：

![合成流截图](docs/sitl_composite_5602.jpg)

> 关键修复：`Gst.Buffer.new_wrapped()` 会让 Python bytes 生命周期与 GStreamer buffer 脱钩，导致花屏/串帧；已改为 `Gst.Buffer.new_allocate()` + `fill()` 拷贝，并显式设置 PTS/Duration。

### 7. QGC 5.1.5 实时视频

QGC 绑定确认：

```text
Get-NetUDPEndpoint → 0.0.0.0:5602  OwningProcess = QGroundControl
```

`QGroundControl.ini`：

```ini
[Video]
videoSource=UDP h.264 Video Stream
udpUrl=0.0.0.0:5602
```

实测 QGC 正常启动、无 `unhandled SEH`，Fly 视图左下视频小窗实时显示合成画面，检测到目标时可见绿色框：

![QGC 视频小窗](docs/qgc_video_pip.png)

完整桌面截图（QGC 地图 + 视频小窗）：

![QGC 截图](docs/qgc_stream_screenshot.jpg)

> 截图时 PX4 刚重启，QGC 显示 `Comms Lost`；视频链路正常。重启 QGC 或点 Connect 即可恢复 MAVLink。此前 QGC 已成功连接 PX4 并下载参数。

### 8. Gazebo 图形界面

GUI 启动（不带 `HEADLESS=1`）后进程：

```text
gz sim --verbose=1 -r -s .../parabola_aruco.sdf   # server
gz sim -g                                          # GUI
```

WSLg 窗口标题为 `Gazebo Sim (Ubuntu-24.04)`。通过 GUI 的 `/gui/screenshot` 服务保存当前 3D 场景：

```bash
gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg \
  --reptype gz.msgs.Boolean --timeout 5000 --req ''
```

截图：

![Gazebo 场景](docs/gazebo_scene.png)

*`rc_cessna_dual_cam` 在 Gazebo 场景中；本机 WSLg 为软件渲染（copy mode）。*

### 9. Baylands + 五边演示截图包

已把默认世界切换为官方 **Baylands** 模型，并把 2 m ArUco ID 0 放在五边航线**下风边正下方** `(60, 120)`。五边航线为：

```text
HOME(0,0) -> UPWIND(150,0) -> CROSSWIND(150,120)
-> DOWNWIND/TARGET(60,120) -> DOWNWIND_END(0,120)
-> BASE(0,300) -> FINAL/LAND(0,0)
```

在“下风边、靶标正上方”锁定统一状态后保存的截图与数据：

- 高度 **30.0 m**、地速 **20.0 m/s**、航向 **270°**；
- 靶标 `DICT_4X4_50` ID 0，像素中心 `(640, 52)`，边长 `90 px`；
- `T_FALL = 2.47 s`、水平射程 `49.5 m`、当前投放误差 `49.5 m`；
- 截图包：[docs/demo/DEMO.md](docs/demo/DEMO.md)。

![任务总览](docs/demo/05_mission_board.jpg)

### 10. 遥控器一号键进入 PARABOLA 任务模式

PX4 参数映射：

```text
RC_MAP_FLTMODE = 5     # 第 5 通道作为六档模式开关
COM_FLTMODE1   = 0     # Manual
COM_FLTMODE2   = 2     # Position / Cruise
COM_FLTMODE3   = 3     # Mission  <-- PARABOLA 五边任务
COM_FLTMODE4   = 4     # Hold
COM_FLTMODE5   = 5     # Return
COM_FLTMODE6   = 11    # Land
```

SITL 没有真实接收机，`ground/set_flight_modes.py` 同时把模拟 RC 标定为 8 通道（`RC_CHAN_CNT=8`、`RC_MAP_ROLL/PITCH/THROTTLE/YAW=1..4`、`COM_RC_IN_MODE=2`），并用 `MAV_CMD_PREFLIGHT_STORAGE` 持久化。参数写入必须使用 PX4 的 INT32 原始位编码；如果直接把 `float(3.0)` 填进 `PARAM_VALUE`，PX4 会按浮点位模式存成 `1077936128`，模块读回后变成 0，表现为“开关档位对、模式不切换”。

实测（SITL，`RC_CHANNELS_OVERRIDE` 模拟第 5 通道 1000 → 1400）：

```text
manual_control_switches.mode_slot = 3
PX4 navigation mode = MISSION
QGC 顶部状态 = Ready / Mission
```

![QGC Ready / Mission](docs/demo/07_qgc_mission_mode_bar.png)

任务上传为 8 项，第 4 项（下风边靶标正上方）为 `MAV_CMD_DO_GRIPPER`（action=release），PX4 `MISSION_ACK type=0` 接受：

```text
sent item 0: 22 (NAV_TAKEOFF)
sent item 1: 16 (NAV_WAYPOINT, UPWIND)
sent item 2: 16 (NAV_WAYPOINT, CROSSWIND)
sent item 3: 16 (NAV_WAYPOINT, DOWNWIND/TARGET)
sent item 4: 211 (DO_GRIPPER, release)
sent item 5: 16 (NAV_WAYPOINT, DOWNWIND_END)
sent item 6: 16 (NAV_WAYPOINT, BASE)
sent item 7: 21 (NAV_LAND)
```

SITL 一键复现：

```bash
python3 ground/fly_mission.py --target-n 60 --target-e 120 --base-north 300 --upload-only
python3 ground/set_flight_modes.py --channel 5
python3 ground/parabola_mode.py --method switch
```

完整 QGC 截图（模式、五边航线、视频小窗；参数提示框为已知 QGC 版本问题）：

![QGC Mission 模式](docs/demo/07_qgc_mission_mode.jpg)

> 当前 PX4 固定翼自动起飞/着陆仍在调参；本轮验证的是“开关 → Mission 模式 → 已上传任务”这一段，不代表自动起飞已经稳定。

### 11. 实机硬件（设计/采购阶段）

已确定实机核心硬件：

```text
飞控：CUAV Pixhawk V6X v2（FMUv6X，PX4 cuav_fmu-v6x_default，≥1.17.0）
伴飞：Orange Pi 5 Plus 16GB（RK3588，Ubuntu 24.04 arm64 + ROS 2 Jazzy）
链路：V6X TELEM2 <-> Orange Pi UART6_M1（pin 8/10，3.3V，921600）
```

已完成的文档/配置：

- `docs/hardware/BOM.md`：采购清单与预算；
- `docs/hardware/WIRING.md`：供电、TELEM/UART、Ethernet、RC、投放接线；
- `docs/hardware/FLASHING.md`：V6X 刷 PX4、Orange Pi 刷 Ubuntu、ROS 2/mavlink-router 部署、联调与放飞检查；
- `hardware/params/parabola_v6x.params`：实机 PX4 参数模板；
- `hardware/rk3588/mavlink-router.conf`：RK3588 MAVLink 路由配置。

> **状态说明：实机尚未采购完成/未上机，未做台架和飞行验证。** 上述步骤依据 PX4、CUAV、Orange Pi 和 ROS 2 官方文档编写；首次实机操作必须按台架检查表逐项确认。

### 12. 自主打击演示（开放场地，2026-12-16 验证）

为满足“开放无障碍起飞、机腹载荷物理投放、落点误差 < 0.10 m、前/下 LiDAR 在 QGC 可见、发现目标后自动最优打击航线并 RTL”的要求，新增：

- 世界：`px4_assets/worlds/parabola_open_field.sdf`（1200×1200 平坦草地、跑道、靶标 `(60,120)`、航站楼/塔台/村庄/树木/山丘；物理步长 `0.001 s`、`1000 Hz`）；
- 飞机模型：`px4_assets/models/rc_cessna_strike`（合并双相机 + 前向 LiDAR + 下向 LiDAR + VelocityControl + PosePublisher），在世界中实例名 `rc_cessna_dual_cam_0`；
- 载荷模型：`px4_assets/models/parabola_payload`（独立 1.2 kg 惰性训练弹，VelocityControl + PosePublisher，无碰撞体，挂载/投放由任务导演控制）；
- 任务导演：`ground/parabola_mission.py`（起飞→粗略搜索→视觉锁定→Dubins 最优打击航线→最终进近→投放→自由落体→实际落点测量→RTL→Hold；同时发送模拟 MAVLink）；
- standalone 启动：`px4_assets/gz_server.config` + `scripts/run_strike_demo.sh`（`scripts/run_sitl.sh` 现委托给它）。

**LiDAR 修复与验证**：最初下向 LiDAR 旋转 180° 后射束仍接近水平，30 m 高度打不到地面；已改为：前向 LiDAR 水平 ±60°、垂直 -45°~+15°、0.4–100 m；下向 LiDAR 水平 360°、垂直 -89°~-35°、0.35–80 m（朝下锥形扫描）。`vision_video_node` 直接订阅 Gazebo 点云并绘制两个顶视图面板，30 m 高度实测下向点云 1920 点（完整地面圆环）、前向约 960 点；同时新增 `/parabola/composite` 话题便于截图验证。

![目标锁定 + LiDAR 面板](docs/strike_target_detected.jpg)

*1280×720 合成画面：下视相机目标检测（绿框/中心十字/ID 0）、FPV 画中画、前向 LiDAR 地面弧线、下向 LiDAR 地面圆环；目标检测帧同时显示 `ALT 29.5 m / GS 20.0 m/s`。*

![巡航 + LiDAR](docs/strike_lidar_composite.jpg)

**最近一次完整任务实测数据**（改进后复测：目标锁定鲁棒化 + RTL 终端进近；快照：`docs/demo/strike_telemetry.json`）：

| 项目 | 实测值 |
|---|---|
| 视觉锁定样本数 | 24/24 帧（中值），样本散布 **0.30 cm** |
| 目标估计位置 | `(N 59.9906, E 119.9917)` m，对真实 `(60,120)` 误差 **1.26 cm** |
| 最优航线规划 | 最终航向 25°，RSL，Dubins 322.8 m + 最终段 120 m（总 442.8 m）；IP `(-93.47, 48.43)` |
| 释放点 / 速度 | `(N 15.663, E 99.270)` m，高度 29.35 m；`v=(18.14, 8.46)` m/s（由位姿历史差分得到） |
| 理论落体时间 / 实测地面接触 | 2.444 s / 2.445 s |
| 实际落点（仿真载荷位姿插值，地面接触 `z=0.05 m`） | `(N 60.0102, E 119.9587)` m |
| **落点误差（对真实靶标）** | **4.25 cm（< 0.10 m）** |
| 落点误差（对视觉估计） | 3.84 cm |
| 载荷静止高度（RTL/Hold 期间） | 0.0493 m（保持在地面，不下沉穿地） |
| 返航 | Dubins LSL 385.9 m → 终端进近到距 home **1.46 m**（`N=-1.36, E=0.55`）后 Hold |
| LiDAR / 视频 | 前向约 903 点 / 下向 1920 点；合成流约 31.7 fps |
| 模拟 MAVLink | 在 UDP 14550 实测 1.5 s 收到 44–47 个 MAVLink 包（心跳/位置/姿态/状态） |

**最终参数下的重复精度**（1 kHz 物理、120 m 最终段、横迹增益 1.4）：

| 次数 | miss_true |
|---|---:|
| 1 | 4.39 cm |
| 2 | 4.61 cm |
| 3 | 4.48 cm |
| 4 | 4.51 cm |
| 5（QGC 关闭围栏/航线显示 + Gazebo GUI） | 4.06 cm |
| 6（最新，锁定鲁棒化 + RTL 终端进近） | 4.25 cm |
| 平均 / 最大 | **4.38 cm / 4.61 cm** |

对比：早期 250 Hz 版本为 16.95 cm；刚切到 1 kHz 但最终段仍为 100 m 时为 7.31 cm；加长最终段并提高横迹增益后稳定在 4–5 cm。

**改进项复测**：
- 目标锁定（降速 12 m/s、至少 5 帧/0.4 s、离群剔除）本次采用 24/24 帧、散布 0.28 cm、误差 1.26 cm，未再出现 3 帧锁定；
- RTL 终端进近后 Hold 位置为 `N=-1.36 m, E=0.55 m`（距 home 1.46 m），相比旧版提前在 18 m 阈值停住（实测约 17.7 m）明显收紧；
- `run_strike_demo.sh` 增加 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` / `ROS_LOCALHOST_ONLY=1`，本次无界面启动从任务导演就绪到开始起飞约 80 s（旧记录约 242 s）。

**QGC 地理围栏/任务边框与 Gazebo 画面（本次现场验证）**：

- 任务导演的模拟 MAVLink 对所有 `MISSION_REQUEST_LIST` 按 `mission_type` 返回 0 项（mission/fence/rally 均为空），QGC 重连后地图上的橙色任务路线/地理围栏区域消失，只保留飞机位置与视频；
- `run_strike_demo.sh` 默认启动 Gazebo GUI（`gz sim -r`），实时画面显示完整开放场地；GUI 模式下还会自动调用 `/gui/follow` 让视角跟随飞机；
- 现场把 QGC 窗口放左侧、Gazebo 窗口放右侧，两者同时显示；Gazebo `/gui/screenshot` 验证场景与飞机模型渲染正常，QGC 5602 合成流正常出图。

**MATLAB 监视器验证**：重写 `ground/matlab/parabola_monitor.m`（四面板：实测投放剖面、任务俯瞰/Dubins 航线、目标为中心的厘米级精度靶心图 + 10 cm 指标圆、遥测文本）；任务导演 JSON 新增 `planned_ip_north_m/east_m`、`planned_release_north_m/east_m`、`release_alt_m`。用最新遥测快照在 MATLAB R2026b 做 `-batch` 启停与渲染测试通过，导出截图 `docs/matlab_strike_monitor.png`，详细说明见 `docs/MATLAB_MONITOR.md`。

**鲁棒性蒙特卡洛、文献调研与改进（本次新增）**：

- 调研论文/开源项目并整理到 `docs/LITERATURE.md`（Mathisen 2020 真实固定翼视觉投放 3.4 m 定位 / 5.5 m 落点；Beard & McLain 3D Dubins；Moon 2023/trochoids 风场最优路径；AeroThrow 释放窗口/在线重评估/延迟补偿；PX4/Gazebo sensors 等）；
- 新增 `ground/strike_robustness.py` 与 `docs/demo/robustness_summary.json`（每场景 2000 次）：
  - 理想真空同模型（仅约 1 cm 目标估计与 1 ms 触发粒度）：平均 1.13 cm、CEP95 2.19 cm、<10 cm 命中率 100%；
  - 未建模 Cd=0.35 阻力：平均 54.18 cm；Cd 不确定性 ±20%（控制器含标称阻力）：平均 8.90 cm、CEP95 21.59 cm、<10 cm 命中率 63.9%；
  - 50 ms 释放链路延迟未补偿：平均 99.31 cm；补偿均值、残留 10 ms 抖动：平均 15.84 cm、CEP95 38.80 cm；
  - 综合风 5±1.5 m/s + 1 m/s 风估计误差 + Cd ±20% + 50 ms 延迟 + 10 cm 目标误差：平均 100.96 cm、CEP95 145.72 cm、<10 cm 命中率 0.1%；仅补偿平均延迟后平均 28.56 cm、CEP95 58.58 cm、命中率 10.9%。
  - 结论：当前 4 cm 只代表理想同模型闭环；真实/带扰动场景的主导误差是释放链路延迟与阻力模型偏差，必须标定 Cd、补偿总延迟并降低延迟抖动（或采用末端制导/降落伞）。
- 代码改进：
  - `ACQUIRE` 阶段降速 12 m/s、至少 5 帧且持续 ≥0.4 s、坐标中值 + 0.75 m 离群剔除 + 样本散布记录，避免 2–3 帧边缘误锁（复测 24/24 帧、散布 0.28 cm、锁定误差 1.26 cm、落点 4.25 cm）；
  - `RTL` 修正：距 home <35 m 切终端进近（机头指向 home、速度随距离降到 2–20 m/s），距 home ≤1.5 m 才切 Hold，复测停在距 home **1.46 m** 处并 Hold（旧版约 17.7 m）；
  - `run_strike_demo.sh` 将 ROS 2 DDS 发现限制在本机（`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` / `ROS_LOCALHOST_ONLY=1`），本次就绪到起飞约 80 s；若以后需要多机/跨机 ROS 2 通信，需取消该限制或显式配置 `ROS_STATIC_PEERS`；
  - MATLAB 监视器增加显示 `acquire_samples_used` / `target_estimate_spread_m`。

**注意**：同一板块的 PX4 固定翼飞行实测不稳定（自动起飞弹跳，后续出现失控/飞偏），因此新自主打击演示**不再由 PX4 飞控驱动**；`run_px4.sh` 保留为旧版路径并默认回到 `parabola_baylands`。模拟 MAVLink 上行已验证到达 14550 端口，QGC 视频/地图已在本机 QGroundControl 5.1.5 实际运行；飞行模式显示以 QGC 版本为准。

## 已知限制 / 说明

- 自主打击演示使用 standalone Gazebo + VelocityControl + Python 任务导演 + 模拟 MAVLink，不经过 PX4 飞控动力学；旧版 PX4 固定翼自动起飞/五边飞行仍不稳定，仅作保留路径。
- PX4 SITL 自带的 `GstCameraSystem` 会自动把 FPV/下视推到 **5600/5601**；在 GUI 启动时本机遇到 `GstNvAutoGpuH264Enc ... rc-mode` 属性错误并 “Failed to link GStreamer elements”。这只影响 5600/5601 原始流；本包 5602 合成流不受影响。
- QGC 5.1.5 可能提示缺少 `FW_ARP_MODE`、`CBRK_AIRSPD_CHK`：PX4 浅克隆无 tag，`AUTOPILOT_VERSION=0.0.0`，QGC 使用了不匹配的参数元数据。点 OK 即可，不影响模式切换、任务上传和 5602 视频。
- 1 kHz 物理步长 + WSLg 软件渲染时，Gazebo 首次出图/状态就绪可能需要约 30–120 s（同时开 Gazebo GUI 更慢）；任务导演会等待 `/parabola/target/status` 就绪后再起飞。
- QGC 里不显示地理围栏/任务边框是任务导演的模拟 MAVLink 主动返回空列表的结果；如果以后要恢复显示，可修改 `ground/parabola_mission.py` 的 `MISSION_REQUEST_LIST` 分支。
- 历史演示截图包（`docs/demo/DEMO.md` 中的 Baylands 图片）使用**脚本化 SITL 姿态**锁定在下风边，以保证当时四路画面数据一致；新的自主打击任务则是完整自动飞行/投放/RTL 流程。
- 旧版 QGC 截图中的 `Comms Lost` / `Disconnected` 是当时未连接或 PX4 重启导致；新演示启动后任务导演会持续向 UDP 14550 发送模拟 MAVLink 遥测。

## 常用命令

```bash
# WSL
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/check_stack.sh
bash scripts/install_px4_assets.sh
bash scripts/build_ros2.sh
bash scripts/run_strike_demo.sh      # 自主打击一条龙（默认带 Gazebo GUI；run_sitl.sh 等价）
HEADLESS=1 bash scripts/run_strike_demo.sh

# 另开终端运行 MATLAB 监视器（MATLAB 命令窗口）：
# cd('D:/parabola/gazebo_sitl_ros2/ground/matlab'); parabola_monitor
```

```powershell
# Windows
cd D:\parabola\gazebo_sitl_ros2
.\scripts\run_qgc_windows.ps1
```
