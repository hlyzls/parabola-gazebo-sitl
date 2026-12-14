# PARABOLA SITL 演示截图包

本目录是一次**统一状态**的演示记录：固定翼被锁定在经典五边航线的**下风边、靶标正上方**，因此 Gazebo、下视相机、MATLAB 和 QGC 视频中的高度/速度/航向/目标数据一致，便于逐项核对。

![任务总览](docs/demo/05_mission_board.jpg)

## 1. 场景与航线

- Gazebo 地图：官方 **Baylands** 模型（Fuel `OpenRobotics/baylands`），包含跑道、草地、树木、水面和园区建筑；
- 靶标：`DICT_4X4_50` ID 0，2 m × 2 m，放在下风边航线下方的草地上，局部坐标 `(60, 120)`；
- 世界：`px4_assets/worlds/parabola_baylands.sdf`
- 航线：经典五边（起飞→一转弯→二转弯/下风边→三转弯/基线→四转弯/最后进近着陆）。

![五边航线](docs/demo/06_five_leg_route.png)

| 航段 | 局部坐标 (N, E) | 高度 | 说明 |
|---|---|---|---|
| HOME / 起飞 | (0, 0) | 0 → 30 m | 跑道起飞 |
| 1 UPWIND | (150, 0) | 30 m | 起飞上升边 |
| 2 CROSSWIND | (150, 120) | 30 m | 一转弯/侧风边 |
| 3 DOWNWIND / 靶标 | (60, 120) | 30 m | 二转弯/下风边，靶标正下方 |
| 4 BASE | (0, 300) | 30 m | 三转弯/基线边 |
| 5 FINAL / LAND | (0, 0) | 30 → 0 m | 四转弯/最后进近，反向着陆 |

## 2. 本轮锁定的统一数据

| 项目 | 数值 |
|---|---|
| 飞行阶段 | 下风边（二转弯后） |
| 高度 | **30.0 m** |
| 地速 | **20.0 m/s** |
| 航向 | **270°** |
| 靶标 | DICT_4X4_50 **ID 0** |
| 靶标局部坐标 | **(60, 120)** |
| 靶标像素中心 | **(640, 52)** |
| 靶标像素边长 | **90 px** |
| 自由落体时间 | **2.47 s** |
| 当前投放水平射程 | **49.5 m** |
| 当前投放误差 | **49.5 m**（已飞过理想投放点） |
| 理想投放点 | 靶标前 **49.5 m**（图中黄色圆点） |

> 抛物线含义：从当前位置以 20 m/s 水平速度投下，2.47 s 后落地；落点（红色 ×）在靶标（绿色方块）前方 49.5 m。黄色圆点是“如果要在靶标处命中，应当在前方 49.5 m 投放”的理想投放点。

## 3. 各画面

### Gazebo（Baylands + 靶标 + 固定翼）

![Gazebo](docs/demo/01_gazebo_baylands.png)

### QGC 地面站实时视频（靶标锁定）

![QGC](docs/demo/02_qgc_video_downwind.png)

> QGC 视频源：`UDP h.264 Video Stream`，`0.0.0.0:5602`。截图时使用“纯视频”模式，所以顶部显示 `Disconnected`；把 QGC 的 MAVLink 连到 `udp:14550` 即可同时显示飞行遥测。

QGC 与 PX4 的 MAVLink 连接另有一张截图（`Ready / Hold`）：

![QGC 连接](02_qgc_connected.png)

> 这张图里的参数提示框是因为 PX4 源码浅克隆没有 tag，`AUTOPILOT_VERSION` 报告为 `0.0.0`，QGC 因此提示缺少 `FW_ARP_MODE`、`CBRK_AIRSPD_CHK`；不是链路断开。链路状态本身是 `Ready / Hold`。

### 一键 PARABOLA 模式（RC 第 5 通道第 3 档）

![QGC Ready / Mission](07_qgc_mission_mode_bar.png)

- `RC_MAP_FLTMODE=5`，`COM_FLTMODE3=3`（Mission）；
- 遥控器第 5 通道从第 1 档（1000）拨到第 3 档（1400），QGC 顶部从 `Manual`/`Hold` 变为 **`Ready / Mission`**；
- 对应的五边任务已包含第 4 项 `DO_GRIPPER`（下风边靶标正上方投放）；
- SITL 没有物理遥控器时，用 `python3 ground/parabola_mode.py --method switch` 模拟同一动作。

完整截图（模式、五边航线、视频小窗；参数提示框为已知 QGC 版本问题）：

![QGC Mission 模式](07_qgc_mission_mode.jpg)

### 下视相机 + ArUco 识别

![下视相机](docs/demo/03_camera_annotated.jpg)

- 绿框：ArUco ID 0；
- 红色十字：靶标像素中心；
- 左上：`center (640,52) 90px`；
- 左下：`ALT 30.0 m  GS 20.0 m/s`，与 MATLAB/QGC 视频一致。

### MATLAB 地面端实时抛物线

![MATLAB](docs/demo/04_matlab_downwind.png)

- `ALT 30.0 m`、`GS 20.0 m/s`；
- `T_FALL 2.47 s`、`REACH 49.5 m`、`MISS 49.5 m`；
- 左图：高度-沿航程抛物线；
- 右图：地面航迹、靶标与落点；
- `TARGET LOCKED`。

## 4. 备注

- Gazebo 地图使用官方 Baylands 模型；首次在新机器运行会从 Gazebo Fuel 下载约 150 MB 模型，本机已缓存。
- 这套截图使用**脚本化 SITL 姿态**锁定在下风边，以保证四路画面数据完全一致；PX4 固定翼的自动起飞/五边自动飞行仍在调参，尚未作为本轮截图依据。
- 真实飞行时，QGC 连接 `udp:14550`，视频看 `5602`；MATLAB 读取 `ground/telemetry.json`，该文件由 `ground/parabola_ground_node.py` 或 `ground/demo_director.py` 写入。
