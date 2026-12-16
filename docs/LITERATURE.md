# 文献调研、开源项目与鲁棒性改进路线

本文记录 PARABOLA 自主打击演示相关的论文/开源项目调研结论、当前仿真的边界，以及已经落地的改进和后续优先级。公式/数字与 `VALIDATION.md`、`docs/MATLAB_MONITOR.md` 保持一致。

## 1. 关键论文与开源项目

| 来源 | 核心方法/结论 | 对本项目的启示 |
|---|---|---|
| **Mathisen, Leira, Helgesen, Gryte, Johansen (2020)**, *Autonomous ballistic airdrop of objects from a small fixed-wing unmanned aerial vehicle*, Autonomous Robots 44:859–875 — [Springer](https://link.springer.com/article/10.1007/s10514-020-09902-3) | 固定翼完整闭环：机载视觉识别目标 → 地固坐标估计（多帧均值）→ 带二次阻力、风、ISA 大气密度、RK4 积分的弹道模型反解投放点 → 沿**截断 Dubins 路径**迎风对准投放点 → L1 制导；实测视觉目标估计平均误差 **3.4 m**、落点平均误差 **5.5 m**（风速最高约 10 m/s）。指出**释放速度误差是沿航迹主要误差源**，并用试飞数据反演阻力系数、释放前关电机并对速度损失做补偿 | 最贴近本任务的工程参考。真实系统误差是米级，说明当前 4 cm 是理想同模型闭环结果；必须补上阻力/风/释放速度误差/延迟，并用试飞标定阻力系数 |
| **Beard & McLain**, *Implementing Dubins Airplane Paths on Fixed-wing UAVs* — [RPI PDF](https://wcl.cs.rpi.edu/pilots/library/papers/Trajectory/flight_path_uav_dubin_beard-mclain.pdf), [BYU](https://scholarsarchive.byu.edu/facpub/1900/) | 将平面 Dubins 扩展为考虑高度、空速、最小转弯半径的 **3D Dubins airplane** 路径，并给出路径跟踪 | 当前规划是恒定 30 m、恒定 20 m/s 的平面 Dubins；后续应升级到 3D 或至少统一空速/转弯动力学和高度约束 |
| **Moon, Sachdev, Yuan, Scherer (2023)**, *Time-Optimal Path Planning in a Constant Wind for Uncrewed Aerial Vehicles using Dubins Set Classification*, IEEE RA-L — [arXiv:2306.11845](https://arxiv.org/abs/2306.11845)，开源代码 **[castacks/trochoids](https://github.com/castacks/trochoids)**（BSD-3-Clause-Clear，C++/ROS） | 常值风下以 **trochoid（摆线）+ Dubins 集合分类**求时间最优路径；无风时退化为快速 Dubins 求解器；相比穷举减少约 37% 计算 | 引入风后无风 Dubins 不再最优；可以复用该仓库的 C++ 求解器或算法做风场下的最优打击航线 |
| **Li, Chen, Lin, Ye, Lyu (2025)**, *AeroThrow: An Autonomous Aerial Throwing System for Precise Payload Delivery* — [arXiv:2507.13903](https://arxiv.org/html/2507.13903v1) | 多旋翼+机械臂抛投；对**释放时刻附近的时间区间**施加连续落点约束，降低对释放时刻的敏感性；NMPC + 层次扰动补偿（NDOB/INDI）；用预测在线重评估释放时刻并补偿执行延迟；真实实验最优轨迹平均约 3.3–4 cm | 可迁移思想：把单点过零触发升级为释放窗口 + 在线重评估 + 延迟补偿；关注释放后的模型变化（载荷分离扰动） |
| **NandanV23/dubins-uav-planner** — [GitHub](https://github.com/NandanV23/dubins-uav-planner) | ROS 2 + 3DOF 固定翼运动学 + 6 类 Dubins + **L1 制导** + RViz2；示例转弯处 CTE 会到 ~40 m | 轻量 ROS 2 参考实现；我们的纯追踪/横迹反馈在加入风与动力学后应换成 L1/矢量场制导，并监控 CTE |
| **PX4 Gazebo 文档** — [docs.px4.io](https://docs.px4.io/main/en/sim_gazebo_gz/)；**Gazebo Sensors** — [gz-sensors](https://github.com/gazebosim/gz-sensors) | PX4 SITL 支持 lockstep、固定翼模型、相机/GPU LiDAR 传感器和噪声配置 | 当前 VelocityControl 运动学飞机与无噪声传感器只适合验证任务逻辑；下一阶段应接入带气动/传感器噪声/延迟的模型或 HITL |
| **AIAA G001157**, *Release Point Determination and Dispersion Reduction for Ballistic Airdrop* — [AIAA](https://arc.aiaa.org/doi/10.2514/1.G001157)；**Wiley ET 2025**, *Optimizing Release Points for Precise Payload Delivery by UAVs Under Wind Variability* — [Wiley](https://onlinelibrary.wiley.com/doi/10.1002/ett.70345) | 风/大气密度估计、投放点优化、散布减小与蒙特卡洛评估 | 支持我们用蒙特卡洛 CEP/命中率评估而不是只看 5 次确定性均值 |
| **Barber, Redding, McLain, Beard, Taylor (2006)**, *Vision-based Target Geo-location Using a Fixed-wing Miniature Air Vehicle* — [BYU PDF](https://scholarsarchive.byu.edu/cgi/viewcontent.cgi?article=2509&context=facpub) | 地固定位误差与高度、姿态误差、相机安装误差、时间同步误差成正比 | 当前 1.09 cm 理想像素投影需要加入姿态/时间戳/安装误差和相机畸变后再评估 |

## 2. 当前仿真结果与文献的差距

最新理想模型结果（见 `VALIDATION.md`）：6 次最终参数任务落点误差 4.06–4.61 cm（平均 4.38 cm；改进后复测 4.25 cm，视觉目标估计误差 1.26 cm、24/24 帧散布 0.28 cm），RTL Hold 位置距 home 1.46 m。它证明的是：

- 任务状态机、图像时间戳插值、Dubins 航线、1 kHz 释放/着地事件测量是自洽的；
- 在无风、无阻力、理想位姿和零执行延迟下，系统能稳定达到亚 5 cm。

文献与工程现实提示的差距：

- Mathisen 等真实固定翼系统视觉定位平均误差 3.4 m、落点误差 5.5 m；即使 AeroThrow 用多旋翼机械臂 + NMPC + 在线重评估，真实实验也只在特定较好轨迹达到约 3–4 cm。
- 当前航迹规划固定 30 m 高度、20 m/s 地速，飞机通过 VelocityControl 瞬时改速改向，未建模滚转/空速/失速/阵风；
- 载荷为运动学驱动，无阻力、无角速度、分离无扰动；释放为 1 kHz 过零触发，无舵机/电磁阀延迟；
- 下视相机 40° HFOV 在 30 m 高度地面足印仅约 21.8 m × 12.2 m，20 m/s 下目标只可见约 0.6 s，目标锁定帧数波动（3–26 帧）；
- 仅 5 次确定性试验，没有 CEP/命中率统计。

## 3. 鲁棒性蒙特卡洛工具与结果

新增 `ground/strike_robustness.py`（纯 Python 标准库），用与任务导演最终段一致的思路模拟：

- 控制器根据测量速度、风估计、阻力模型计算标称水平位移并反解释放点；
- 实际载荷用 RK2 积分二次阻力 + 常值风 + ISA 密度下落；
- 可叠加：目标估计高斯误差、速度测量噪声、释放链路延迟（可均值补偿）、触发更新粒度、Cd 不确定性；
- 输出平均/中位/CEP50/CEP90/CEP95/最大误差与 `<0.1/0.5/1/2/3/5 m` 命中率，写入 JSON。

运行：

```bash
python3 ground/strike_robustness.py --all-presets --trials 2000 \
    --out docs/demo/robustness_summary.json
```

最新结果（2000 次/预设，`docs/demo/robustness_summary.json`；默认 1.2 kg、Cd 0.35、迎风面积 0.0064 m²、高度 29.35 m、速度 20 m/s、航向 30°）：

| 预设 | 平均误差 | CEP50 | CEP95 | 最大 | 命中 `<10 cm` | 说明 |
|---|---:|---:|---:|---:|---:|---|
| `ideal_current` | 1.13 cm | 1.05 cm | 2.19 cm | 3.74 cm | 100% | 无风/无阻力/无延迟，仅有目标估计与 1 ms 触发粒度 |
| `drag_nominal_ideal` | 1.14 cm | 1.06 cm | 2.24 cm | 3.55 cm | 100% | 控制器与载荷都用标称阻力 Cd=0.35 |
| `drag_not_modelled_cd35` | **54.18 cm** | 54.17 cm | 55.82 cm | 57.82 cm | 0% | 真实载荷有 Cd=0.35 阻力，控制器按真空算（当前实时任务的做法） |
| `drag_nominal_model_cd_20pct` | 8.90 cm | 7.54 cm | 21.59 cm | 36.30 cm | 63.9% | 控制器含标称阻力，但真实 Cd 有 20% 不确定性 |
| `latency_50ms_uncompensated` | **99.31 cm** | 99.49 cm | 131.52 cm | 161.50 cm | 0% | 50 ms 释放链路延迟（σ=10 ms），未补偿 |
| `latency_50ms_compensated` | 15.84 cm | 13.41 cm | 38.80 cm | 61.23 cm | 39.1% | 补偿均值 50 ms，剩余 10 ms 抖动 |
| `wind5_unknown` | 6.41 cm | 6.30 cm | 12.57 cm | 18.80 cm | 82.8% | 随机 5±1.5 m/s 风、控制器忽略风；因该 1.2 kg 密集载荷的弹道系数较大，风漂移较小 |
| `wind5_estimated_1ms` | 1.95 cm | 1.68 cm | 4.30 cm | 7.11 cm | 100% | 控制器使用风估计（每分量 1 m/s 误差） |
| `combined_realistic` | **100.96 cm** | 101.47 cm | 145.72 cm | 210.97 cm | 0.1% | 风+风估计误差+Cd ±20%+50 ms 未补偿延迟+10 cm 目标误差+速度噪声 |
| `combined_latency_compensated` | 28.56 cm | 26.18 cm | 58.58 cm | 98.12 cm | 10.9% | 同上但补偿平均延迟；剩余主要由 Cd 不确定性与目标误差主导 |

关键结论：

1. **对当前密集小载荷，未建模阻力就会把误差推到 ~54 cm**；释放链路 50 ms 未补偿延迟会带 ~1 m 沿航迹误差，是比风更大的主导项；
2. **只补偿平均延迟仍不够**：10 ms 抖动即可产生 ~20 cm 量级误差；
3. **风漂移强烈依赖弹道系数** `Cd·A/m`：当前 1.2 kg、0.0064 m² 训练弹在 5 m/s 风下仅厘米级；若载荷更轻/面积更大（或带降落伞），风漂移会显著增大，可用脚本 `--mass/--area` 重新评估；
4. 若要在真实/带扰动仿真中稳定 `<10 cm`，必须：阻力建模 + 标称 Cd 标定、释放总延迟标定与补偿、足够小的延迟抖动、高精度目标定位/风估计。

## 4. 已落地的改进（本次提交）

1. **目标锁定鲁棒化**（`ground/parabola_mission.py`）
   - `ACQUIRE` 阶段降速到 12 m/s，延长目标在 40° 下视相机足印内的可见时间；
   - 锁定时增加 `TARGET_OUTLIER_RADIUS=0.75 m` 离群剔除、坐标中值 + 样本散布 `target_estimate_spread_m`，并记录 `acquire_samples_used`；
   - 要求至少 `TARGET_MIN_SAMPLES=5` 帧且持续 `TARGET_MIN_TIME=0.4 s` 后才锁定；不足时标记低置信度/继续搜索，避免 2–3 帧边缘锁定直接投放。
2. **RTL 精确回 home**
   - 修正旧逻辑“距 home <18 m 就切 Hold”导致停在约 17.7 m 外的问题；
   - 距 home <35 m 后进入终端进近：机头指向 home、速度随距离降至最低 2 m/s，距 home ≤1.5 m 时停止并进入 `COMPLETE/Hold`；Gazebo 全流程复测停在距 home **1.46 m**（`N=-1.36, E=0.55`）并 Hold。
3. **蒙特卡洛鲁棒性工具与数据**
   - 新增 `ground/strike_robustness.py`、`docs/demo/robustness_summary.json`；
   - 把风、阻力、延迟、目标误差、Cd 不确定性的影响变成可重复的量化基准（见第 3 节）。
4. **MATLAB 监视器**（上一提交已加，本次继续配合新字段）：新增显示 `acquire_samples_used` 与 `target_estimate_spread_m`（旧 JSON 缺少字段时自动回退，向后兼容）；已用最新 4.25 cm 复测遥测重新导出 `docs/matlab_strike_monitor.png`。
5. **QGC 去围栏显示、Gazebo GUI 跟随**：见 README/VALIDATION，演示时 QGC 不再画任务围栏，Gazebo GUI 默认启动并自动 `/gui/follow`。
6. **本机 DDS 发现**：`run_strike_demo.sh` 设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 与 `ROS_LOCALHOST_ONLY=1`，避免 WSL 多网卡下 ROS 2 发现缓慢；本次复测从任务导演就绪到开始起飞约 80 s（旧记录约 242 s）。若以后做多机 ROS 2，请改回 SUBNET 或配置 `ROS_STATIC_PEERS`。

## 5. 后续路线（按优先级）

**P0：把模型误差纳入实时仿真**
- 在任务导演的载荷下落和释放预测中接入同一套带阻力 + 风 + ISA 密度 RK4 模型（或调用 `D:\parabola\matlab\+pb\simulate_trajectory.m` / 独立 Python 实现）；默认风=0、Cd 可配置，并与 `strike_robustness.py` 结果对齐。
- 给相机/位姿/检测时间戳/释放执行链路加可标定延迟与噪声参数；对总延迟做被控量提前量，记录实际落点分布。
- 飞行器方面接入固定翼气动/滚转约束（修复 PX4 固定翼 SITL 或使用 Gazebo lift/drag 模型），用 L1 制导 + 3D Dubins / 风场 trochoid 路径替换纯追踪。

**P1：释放与感知升级**
- 从单点触发升级为释放时间窗 + 预测重评估（参考 AeroThrow），释放前若预测误差超阈值则复飞；
- 相机：更宽视场/云台/斜视相机、`solvePnP` 与目标尺寸一致性、观测质量驱动自适应降速；
- LiDAR 点云用于地形/障碍与高度，而不只是可视化；MATLAB 监视器与根目录带阻力/散布求解器对接。

**P2：实机与工程化**
- Orange Pi 5 Plus + CUAV V6X v2 的相机/LiDAR/舵机链路、真实 MAVLink 参数与 QGC 模式显示、恢复真实飞控 geofence 与独立安全联锁；
- 自动回归（rosbag/CSV/种子固定）、蒙特卡洛门槛纳入 CI、HITL 测试与飞行试验大纲。

## 6. 参考链接汇总

- Mathisen et al. 2020: https://link.springer.com/article/10.1007/s10514-020-09902-3
- Beard & McLain Dubins airplane: https://wcl.cs.rpi.edu/pilots/library/papers/Trajectory/flight_path_uav_dubin_beard-mclain.pdf
- Moon et al. 2023: https://arxiv.org/abs/2306.11845 ; https://github.com/castacks/trochoids
- AeroThrow 2025: https://arxiv.org/html/2507.13903v1
- NandanV23/dubins-uav-planner: https://github.com/NandanV23/dubins-uav-planner
- PX4 Gazebo: https://docs.px4.io/main/en/sim_gazebo_gz/
- Gazebo Sensors: https://github.com/gazebosim/gz-sensors
- AIAA G001157: https://arc.aiaa.org/doi/10.2514/1.G001157
- Wiley ET 2025: https://onlinelibrary.wiley.com/doi/10.1002/ett.70345
- Barber et al. 2006: https://scholarsarchive.byu.edu/cgi/viewcontent.cgi?article=2509&context=facpub
