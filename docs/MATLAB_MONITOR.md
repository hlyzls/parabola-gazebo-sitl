# MATLAB 监视器修改说明与打击精度核对

本文详细说明本仓库中 MATLAB 相关的改动、数据来源、四个显示面板的算法，以及 `< 0.10 m` 落点精度的核对方法。

> 范围说明：本仓库里的 MATLAB 文件是 `ground/matlab/parabola_monitor.m`，职责是**地面端实时监视和独立显示核对**，不参与 Gazebo 中飞机的实时飞控。更高层项目目录 `D:\parabola\matlab\`（`+pb/geolocate_target.m`、`solve_release.m`、`simulate_trajectory.m` 等）是独立的带阻力弹道/散布求解器，不在这个 GitHub 仓库中，本次没有修改它；第 8 节给出它的工作方式以及与当前仿真任务的关系。

## 1. 结论与最新实测

- 最终参数（1 kHz 物理步长、120 m 最终直线段、横迹增益 1.4、1 kHz 快速释放/落地检测）下，连续 6 次完整自主打击任务实测落点误差：
  - **4.25、4.39、4.61、4.48、4.51、4.06 cm**
  - 平均 **4.38 cm**，最大 **4.61 cm**，全部满足 **< 10 cm**。
- 最新一次（目标锁定鲁棒化 + RTL 终端进近后复测）：
  - 目标估计误差 **1.26 cm**（24/24 帧，样本散布 0.28 cm）
  - 实际落点 `(N 60.0102, E 119.9587)` m
  - 对真实靶标 `(60, 120)`：**4.25 cm**；对视觉估计：3.84 cm
  - 载荷静止高度 `0.0493 m`，返航后停在距 home **1.46 m** 处 Hold（`N=-1.36, E=0.55`）。
- 历史对比：250 Hz 物理版本落点误差 16.95 cm → 切到 1 kHz 但最终段 100 m 时 7.31 cm → 加长最终段到 120 m 并提高横迹增益后降到 4–5 cm。

## 2. 旧版 MATLAB 监视器的问题

旧版 `ground/matlab/parabola_monitor.m`（2026-12-13）只读取 `telemetry.json` 的：

- `aircraft`：飞机当前北/东/高度/速度/偏航；
- `target`：目标投影（估计）坐标、方位、距离；
- `ballistic`：当前状态下预测的 `t_fall_s`、`reach_m`、`miss_m` 等。

它假设飞机一直以当前状态飞行，因此只有“当前预测抛物线”和“当前预测落点”。对新的自主打击任务，它看不到：

- 任务阶段/模式（起飞、搜索、锁定、打击航线、最终进近、下落、RTL、Hold）；
- 视觉锁定后的 `target_est_*` 及其与真实坐标的误差；
- Dubins 最优航线、规划航向、最终投放点/IP；
- 实际释放点/速度、理论 vs 实测落体时间；
- **真实仿真载荷落点**、`miss_true` / `miss_est`；
- LiDAR 点数、视频 FPS。

## 3. 数据链路与新增字段

`ground/parabola_mission.py` 每约 0.1 s 写一次 `ground/telemetry.json`（先写 `.tmp` 再 `os.replace` 原子替换，MATLAB 不会读到半截文件）。MATLAB 用 `timer` 以 0.2 s 周期读取。

为让 MATLAB 画出“实测投放→落点”剖面和规划点，本次在任务导演的 JSON `mission` 对象中新增了：

| 字段 | 含义 |
|---|---|
| `planned_ip_north_m` / `planned_ip_east_m` | Dubins 航线终点（IP，最终直线段起点） |
| `planned_release_north_m` / `planned_release_east_m` | 规划的理想投放点 |
| `release_alt_m` | 实际释放瞬间机腹挂点高度（m） |

已有的关键字段（监视器直接使用）：

```text
mission.phase / mode
mission.target_est_north_m / east_m / target_est_error_m / acquire_samples
mission.planned_mode / planned_heading_deg / planned_length_m / planned_route[N,2]
mission.release_north_m / east_m / release_vel_north_mps / release_vel_east_mps
mission.fall_time_s / actual_fall_time_s
mission.impact_north_m / east_m / impact_z_raw_m
mission.miss_true_m / miss_est_m / final_cross_track_m
mission.payload.{north_m,east_m,alt_m,released,impact_north_m,impact_east_m,miss_m,miss_true_m}
aircraft / target / ballistic / lidar / video
```

## 4. `parabola_monitor.m` 具体修改内容

### 4.1 结构与健壮性

- 改为 3 行 × 2 列布局：标题行 + 四个面板（左上侧视图、右上俯瞰图、左下精度靶心图、右下遥测文本）；关闭各 `uiaxes` 默认工具栏，避免遮挡标题。
- 新增 `handles` 结构集中保存路径、坐标轴与图形句柄；`parabolaTimer` 以 5 Hz 调用 `parabola_timer_tick`。
- 启动时先同步执行一次 `parabola_timer_tick`，再启动定时器，保证首帧立即显示。
- JSON 解析增加容错辅助函数：
  - `getStruct`：字段缺失/null 时返回空结构体，不会报错；
  - `numf`：只接受数值/逻辑标量，`null`、`[]`、NaN 用默认值，并兼容 JSON `true/false`（修正了 `payload.released` 逻辑值读取）；
  - `strf`：字符串字段缺失时给默认值；
  - `numf_or_dash`：缺失数值显示 `--`；
  - 通过 `mission.payload` 读取载荷（而不是顶层不存在的 `payload` 字段）。

### 4.2 侧视图（左上）

- **未落地（INIT～FINAL）**：读取当前高度 `h`、地速、`t_fall_s`、`reach_m`，画预测抛物线
  `z(s) = h * (1 - (s/reach)^2)`；把目标、预测落点、理想投放点投影到当前航向轴上显示；文本框给出当前阶段、ALT、GS、T_FALL、REACH、预测 miss（cm）。
- **已落地（RTL/COMPLETE 或任何 `impact_*` 存在时）**：改画**实测释放→落点剖面**：
  - 水平距离 `D = hypot(impact - release)`（本次约 48.9 m）；
  - 起始高度 `H = release_alt_m - 0.05`（29.35 m）；
  - 画 `z(s) = H * (1 - (s/D)^2)`，左端黄圈=释放点，右端红叉=实测落点；
  - 真实靶标按释放→落点水平向量投影显示，文本框显示 release alt / ground distance / fall time。

### 4.3 任务俯瞰图（右上）

- 以 `x=East(m)`、`y=North(m)` 画地图，`daspect([1 1 1])` 保证等比例；
- 橙色实线：`mission.planned_route`（Dubins 最优航线采样点）；
- 青色虚线：规划 IP → 释放点 → 目标估计/真实目标的最终进近段；
- 标记：绿色方块=真实靶标 `(E 120, N 60)`、黄色菱形=视觉估计、橙色圆=实际释放点、红色叉=实测落点、蓝色三角=飞机实时位置；
- 自动按所有点包围盒加 25 m 边距计算等比例坐标范围，并带图例。

### 4.4 精度靶心图（左下，单位 cm）

- 以**真实靶标**为原点：
  - `x_cm = (impact_E - TRUE_E) * 100`
  - `y_cm = (impact_N - TRUE_N) * 100`
- 绿色虚线圆：半径 10 cm，表示 `< 0.10 m` 指标边界；
- 黄色菱形：目标估计相对真实靶标的误差（cm）；
- 红色叉：实测落点，红色连线指向原点（脱靶向量）；
- 文本直接显示：
  - `miss_true = ||impact - true_target||`（cm）
  - `miss_est = ||impact - target_estimate||`（cm）
  - `PASS (miss < 10 cm)` / `FAIL (miss >= 10 cm)`；
- 坐标范围自动取 `max(15 cm, 1.8 × 最大偏差)`，因此 4 cm 脱靶会清晰显示在 10 cm 指标圆内。

### 4.5 遥测文本（右下）

等宽字体逐行显示：

- `TARGET EST`（位置、误差 cm、采用/总帧数；若遥测带 `target_estimate_spread_m` 则显示样本散布 cm）
- `PLAN`（最终航向、Dubins 模式、总长、最终段 120 m）
- `RELEASE`（实际释放 N/E/高度/北东速度）
- `IMPACT`（实际落点、理论落体时间、实测地面接触时间）
- `MISS`（对真实/估计的脱靶量、PASS/FAIL）
- `PAYLOAD`（是否释放、当前高度、记录的实际落点）
- `AIRCRAFT`（当前 N/E/高度/地速/航向）
- `LiDAR`（前向/下向点数、最近距离）
- `VIDEO`（FPS、UDP 端口）
- `TARGET GT`（真实靶标与 10 cm 验收阈值）
- `ROUTE`（规划 IP）
- `STATUS`（阶段与模式）

## 5. 打击精度的定义与核对方法

1. **目标估计精度**：`target_est_error_m = ||target_est - (60,120)||`。
   - 视觉节点用图像时间戳 `image_stamp` 插值飞机位姿，按 1280×720、HFOV 40°（`fx=fy=1758.3`）、下视相机偏移 `(0.03, 0, -0.12)` 构造三维射线与 `z=0.02` 地面求交，多帧取中值；
   - 最新一次 24/24 帧，估计 `(N 59.9906, E 119.9917)`，误差 1.26 cm，样本散布 0.28 cm（`ACQUIRE` 降速 + 至少 5 帧/0.4 s + 离群剔除后）。
2. **投放触发**：`FINAL` 阶段用位姿历史差分得到**实际飞机速度**（不是指令速度），结合挂点高度计算
   `t_fall = sqrt(2*(h - r)/g)`，在 1 kHz 循环中当“当前挂点 + 实际速度 × t_fall”的预测落点沿最终航向到达目标时触发释放；不做水平瞬移。
3. **载荷下落**：`parabola_payload` 是独立 Gazebo 模型。释放后以 `v_release = (17.33, 10.01) m/s` 为初速按 `g=9.80665` 积分下落，1 kHz 位置反馈只抵消离散积分漂移。
4. **实际落地测量**：不把落点直接赋值为目标；`FALL` 阶段以 1 kHz 读取 Gazebo 载荷实际位姿，对相邻两帧在地面接触平面 `z=0.05 m`（载荷半径）处插值，得到 `impact_north_m / impact_east_m`。
5. **脱靶量**：
   - `miss_true = hypot(impact_N - 60, impact_E - 120)` —— 文档和 MATLAB PASS/FAIL 使用的主指标；
   - `miss_est = hypot(impact_N - target_est_N, impact_E - target_est_E)`。
6. **独立核对**：
   - 直接读取 `ground/telemetry.json` 的 `mission.impact_*` 与 `miss_true_m`；
   - 通过 Gazebo 位姿话题 `/model/parabola_payload/pose` 核对落地后载荷静止位置（x/y 等于 impact，z≈0.0493 m）；
   - MATLAB 监视器从同一 JSON 读取并显示在靶心图中；本次复测结果 4.25 cm 位于 10 cm 虚线圆内。
7. **最近一次完整数据**（快照见 `docs/demo/strike_telemetry.json`）：

| 项目 | 数值 |
|---|---|
| 真实靶标 | `(N 60.000, E 120.000)` m |
| 视觉估计 | `(N 59.9906, E 119.9917)` m，误差 **1.26 cm**，24/24 帧，散布 0.28 cm |
| 规划 | 航向 25°，RSL，Dubins 322.8 m + 最终段 120 m = 442.8 m |
| 规划 IP / 理想释放点 | `(-93.47, 48.43)` / `(15.29, 99.15)` |
| 实际释放 | `(N 15.663, E 99.270)`，高度 29.35 m，`v=(18.14, 8.46)` m/s |
| 自由落体 | 理论 2.444 s，实测地面接触 2.445 s |
| 实际落点 | `(N 60.0102, E 119.9587)` m |
| **miss_true / miss_est** | **4.25 cm** / 3.84 cm |
| 载荷静止高度 | 0.0493 m |
| 返航 | Dubins LSL 385.9 m → 终端进近到距 home 1.46 m 后 Hold |

## 6. 如何运行 MATLAB 监视器

```matlab
cd('D:/parabola/gazebo_sitl_ros2/ground/matlab');
parabola_monitor
```

- 先运行 `scripts/run_strike_demo.sh` 产生实时 `ground/telemetry.json`，再启动监视器；
- 停止：

```matlab
stop(parabolaTimer);
clear parabolaTimer;
close all;
```

- 本次已在 MATLAB R2026b 用最新遥测快照（补齐 `release_alt_m`、`planned_ip_*`、`planned_release_*` 后）做 `-batch` 启停与渲染测试，无报错并导出 `docs/matlab_strike_monitor.png`；
- 若你手工用 PowerShell 生成测试 JSON，请注意用**无 BOM 的 UTF-8**（Python `json.dump` 或 .NET `UTF8Encoding(false)`）；PowerShell 5.1 的 `Set-Content -Encoding UTF8` 会写 BOM，MATLAB `jsondecode` 可能解析失败导致界面停在 waiting。实时任务导演写出的 JSON 不含 BOM。

## 7. 常见修改入口（以后改字段时）

| 想改什么 | 改哪里 |
|---|---|
| 任务导演输出新遥测量 | `ground/parabola_mission.py` 的 `_write_json()` 字典 |
| MATLAB 新增文本行 | `parabola_monitor.m` 中 `info = sprintf(...)` 一段 |
| 新增曲线/标记 | 在脚本前部创建句柄，加入 `handles`，在 `parabola_timer_tick` 中 `set(...)` 更新 |
| 修改目标真值 | 脚本顶部 `TRUE_N` / `TRUE_E`（当前 60 / 120） |
| 修改尺寸单位/阈值 | 4.4 节公式和 `verdict` 中的 `0.10`（10 cm） |
| 精度验收口径 | `mission.miss_true_m`（对真实靶标）为主；`miss_est_m` 为辅 |

## 8. 与 `D:\parabola\matlab` 独立求解器的关系（背景）

更高层项目（不在本 GitHub 仓库内）的 MATLAB 求解器负责离线/地面端“权威规划”，与本仓库的 MATLAB 监视器职责不同：

- `+pb/geolocate_target.m`：根据像素、相机位姿和地面高度定位目标；多帧取中值并剔除离群；
- `+pb/simulate_trajectory.m`：带二次阻力、风、ISA 大气密度、RK4 积分的质心弹道；
- `+pb/solve_release.m`：由目标位置/投放高度/速度/风反解投放点和飞行时间；
- `+pb/compute_dispersion.m`：对速度、航向、高度、风、延迟做蒙特卡洛，输出 CEP50/95 和协方差主轴；
- `+pb/plan_drop_mission.m` / `plan_drop.m`：生成 ENTRY/RELEASE/EGRESS 航点；
- Python 端 `MatlabBridge/RemoteMatlabBridge` 调用它，并用 Python 独立实现做交叉校验。

本次 Gazebo 自主打击演示为了让全流程在仿真里闭环且落点误差收敛到 10 cm 内，实时投放触发和 Dubins 航线规划在 `ground/parabola_mission.py` 中完成（无阻力真空抛物线 + 实际仿真位姿反馈）；MATLAB 监视器负责把同一份遥测实时画出来并核对结果。如果后续要把带阻力/风模型的 MATLAB `solve_release` 接进 Gazebo 演示，可以把它的输出（`release_north/east`、`heading`、`t_fall`）写进 `telemetry.json` 的 `mission.planned_*` 字段，MATLAB 监视器当前结构无需重写，只需增加对应显示行。
