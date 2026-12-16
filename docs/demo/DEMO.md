# PARABOLA SITL 演示截图包

本目录包含两部分：

1. **最新（2026-12-16）开放场地自主打击演示**：完整自动起飞、搜索、视觉锁定、Dubins 最优打击航线、物理载荷投放、落点测量、RTL 返航；最终参数连续 6 次实测落点误差 **4.06–4.61 cm**（最新复测 **4.25 cm**，平均 4.38 cm）。
2. **历史 Baylands 脚本化五边演示**：早期用脚本锁定下风边姿态生成的四路一致截图，保留作历史对照。

---

## 最新：开放场地自主打击演示

- 世界：`parabola_open_field`（无障碍跑道 + 靶标 `(60,120)` + 建筑/树木/山丘）
- 目标：`DICT_4X4_50` ID 0，2 m × 2 m，真实位置 `(60, 120, 0.02)`
- 飞机：`rc_cessna_strike`（双相机 + 前/下 LiDAR），机腹独立载荷 `parabola_payload`
- 任务导演：`ground/parabola_mission.py`（sim 1 kHz；模拟 MAVLink → QGC UDP 14550；视频合成 → UDP 5602）

![目标锁定 + LiDAR 合成画面](../strike_target_detected.jpg)

*下视相机检测到 ArUco ID 0；右侧上为 FRONT LIDAR（前向 120°，可见前方地面弧线），下为 DOWN LIDAR（360° 下视地面扫描圆环）；左下为 FPV 画中画。*

![巡航段 LiDAR 合成画面](../strike_lidar_composite.jpg)

### 最近一次完整任务实测（快照见 `strike_telemetry.json`）

| 项目 | 数值 |
|---|---|
| 视觉估计位置（24/24 帧，散布 0.28 cm） | `(N 59.9906, E 119.9917)` m，误差 **1.26 cm** |
| 最优打击航线 | 航向 **25°**，RSL，Dubins 322.8 m + 最终段 120 m |
| 释放点 / 高度 / 速度 | `(15.663, 99.270)` / 29.35 m / `(18.14, 8.46)` m/s |
| 自由落体时间 | 2.444 s（实测地面接触 2.445 s） |
| 实际落点 | `(60.0102, 119.9587)` m |
| **落点误差（真实靶标）** | **4.25 cm（< 0.10 m）**；对视觉估计 3.84 cm |
| 模拟 MAVLink | UDP 14550 实测 44–47 包 / 1.5 s；返回空 mission/fence/rally 列表，QGC 不显示地理围栏/航线边框 |
| 返航 | Dubins LSL 385.9 m → 终端进近至距 home **1.46 m** 后 Hold |

**最终参数下连续 6 次完整任务落点误差**：4.25、4.39、4.61、4.48、4.51、4.06 cm，平均 **4.38 cm**、最大 **4.61 cm**（全部 < 10 cm）。

### MATLAB 实时监视器（新版）

![MATLAB 自主打击监视器](../matlab_strike_monitor.png)

- 读取 `ground/telemetry.json`，四面板显示实测投放剖面、Dubins 航线、以真实靶标为原点的厘米级精度靶心图（含 10 cm 指标圆）和遥测；
- 修改细节与精度核对方法见 [MATLAB_MONITOR.md](../MATLAB_MONITOR.md)。

### 鲁棒性基准与文献

- 新增 `ground/strike_robustness.py`：每场景 2000 次蒙特卡洛（风、阻力/Cd 不确定性、50 ms 延迟、目标误差、速度噪声），结果见 `robustness_summary.json`；
  - 理想真空同模型：平均 1.13 cm、CEP95 2.19 cm；
  - 未建模 Cd=0.35 阻力：平均 54.18 cm；
  - 50 ms 延迟未补偿：平均 99.31 cm；补偿均值后（残留 10 ms 抖动）：CEP95 38.80 cm；
  - 综合真实扰动：平均 100.96 cm、CEP95 145.72 cm；补偿平均延迟后 CEP95 58.58 cm。
- 论文/开源调研与改进路线（Mathisen 2020、Beard & McLain、Moon 2023/trochoids、AeroThrow、PX4/Gazebo sensors 等）见 [LITERATURE.md](../LITERATURE.md)。

---

## 历史：Baylands 脚本化五边演示

以下为早期**统一状态**的脚本化演示记录：固定翼被锁定在经典五边航线的**下风边、靶标正上方**，因此 Gazebo、下视相机、MATLAB 和 QGC 视频中的高度/速度/航向/目标数据一致，便于逐项核对。

![任务总览](05_mission_board.jpg)

## 1. 场景与航线

- Gazebo 地图：官方 **Baylands** 模型（Fuel `OpenRobotics/baylands`），包含跑道、草地、树木、水面和园区建筑；
- 靶标：`DICT_4X4_50` ID 0，2 m × 2 m，放在下风边航线下方的草地上，局部坐标 `(60, 120)`；
- 世界：`px4_assets/worlds/parabola_baylands.sdf`
- 航线：经典五边（起飞→一转弯→二转弯/下风边→三转弯/基线→四转弯/最后进近着陆）。

![五边航线](06_five_leg_route.png)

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

![Gazebo](01_gazebo_baylands.png)

### QGC 地面站实时视频（靶标锁定）

![QGC](02_qgc_video_downwind.png)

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

![下视相机](03_camera_annotated.jpg)

- 绿框：ArUco ID 0；
- 红色十字：靶标像素中心；
- 左上：`center (640,52) 90px`；
- 左下：`ALT 30.0 m  GS 20.0 m/s`，与 MATLAB/QGC 视频一致。

### MATLAB 地面端实时抛物线

![MATLAB](04_matlab_downwind.png)

- `ALT 30.0 m`、`GS 20.0 m/s`；
- `T_FALL 2.47 s`、`REACH 49.5 m`、`MISS 49.5 m`；
- 左图：高度-沿航程抛物线；
- 右图：地面航迹、靶标与落点；
- `TARGET LOCKED`。

## 4. 备注

- Gazebo 地图使用官方 Baylands 模型；首次在新机器运行会从 Gazebo Fuel 下载约 150 MB 模型，本机已缓存。
- 这套截图使用**脚本化 SITL 姿态**锁定在下风边，以保证四路画面数据完全一致；PX4 固定翼的自动起飞/五边自动飞行仍在调参，尚未作为本轮截图依据。
- 真实飞行时，QGC 连接 `udp:14550`，视频看 `5602`；MATLAB 读取 `ground/telemetry.json`，该文件由 `ground/parabola_ground_node.py` 或 `ground/demo_director.py` 写入。
