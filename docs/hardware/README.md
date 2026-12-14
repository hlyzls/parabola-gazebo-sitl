# 实机硬件、接线与刷机

> **状态：设计与采购阶段，尚未上机飞行验证。**  
> SITL（Gazebo/PX4/ROS 2/QGC）已经验证的内容见 [VALIDATION.md](../../VALIDATION.md)。本文是实机采购、接线和刷机手册，不能替代台架测试、遥控链路测试和逐项放飞检查。

你给的 **RK35588** 按 **Rockchip RK3588** 记录；飞控按 **CUAV / 雷迅** 记录。当前确定的两件核心硬件是：

| 角色 | 选定型号 | 关键理由 |
|---|---|---|
| 飞控 | **CUAV Pixhawk V6X v2**（FMUv6X，STM32H7） | 3 路 TELEM、100 Mbps Ethernet、16 路 PWM、CAN，和 RK3588 伴飞电脑搭配方便 |
| 伴飞电脑 | **Orange Pi 5 Plus 16GB**（RK3588） | 8 核 A76/A55、16GB、双 2.5G 网口、M.2 NVMe、MIPI CSI，Ubuntu 24.04 可跑 ROS 2 Jazzy |

> **V6X v1 / v2 的固件不通用。** 下单时确认是 **V6X v2**；本文以 V6X v2 为主线。v2 的 PX4 目标是 `cuav_fmu-v6x_default`（PX4 ≥ 1.17.0）；v1 是 `px4_fmu-v6x_default`（PX4 ≥ 1.13.3）。如果买到 v1，按 [FLASHING.md](FLASHING.md) 里的 v1 分支操作。

## 目录

| 文档 | 内容 |
|---|---|
| [BOM.md](BOM.md) | 采购清单、参考价格、下单前确认项 |
| [WIRING.md](WIRING.md) | 供电、TELEM/UART、Ethernet、RC、云台/相机、投放舵机接线 |
| [FLASHING.md](FLASHING.md) | CUAV V6X 刷 PX4、Orange Pi 5 Plus 刷 Ubuntu、ROS 2 伴飞环境、联调与放飞检查 |
| [parabola_v6x.params](../../hardware/params/parabola_v6x.params) | 实机 PX4 参数模板（QGC 加载） |
| [mavlink-router.conf](../../hardware/rk3588/mavlink-router.conf) | RK3588 上 PX4 ↔ QGC 的 MAVLink 路由配置 |

## 总体链路

```mermaid
flowchart LR
    BAT[6S 动力电池] --> PMU[CUAV CAN PMU lite]
    PMU --> FC[CUAV V6X v2]
    BAT --> BEC5[5V/4A BEC]
    BEC5 --> PI[Orange Pi 5 Plus 16GB]
    BAT --> BEC6[5V/6V 舵机 BEC]
    BEC6 --> SERVO[舵机/投放机构]

    RC[遥控器 + SBUS 接收机] --> FC
    GPS[CUAV NEO 3 Pro / GPS] --> FC
    FC <-->|TELEM2: UART 3.3V, 921600| PI
    FC <-->|ETH 100M, 可选| PI
    FC -->|AUX5 PWM| REL[投放舵机]
    FC -->|M1-M8| SURF[油门/舵面]

    PI --> CAM[下视 USB/CSI 相机]
    PI --> FPV[FPV 相机/图传]
    PI -->|UDP 14550 / Wi-Fi/LTE| QGC[QGroundControl]
```

## 推荐采购顺序

1. **先买核心两件**：CUAV V6X v2（含 CAN PMU lite）+ Orange Pi 5 Plus 16GB（含 5V/4A 电源、散热片/风扇、存储）。
2. **再买台架联调件**：GPS/罗盘、SBUS 接收机、TELEM 线、USB-TTL、5V/6V BEC、投放舵机。
3. **最后买飞行件**：载机、动力、电池、桨、相机/图传。先在地面完成飞控、RK3588、QGC、遥控模式开关和投放测试，再装到飞机上。

## 和 SITL 的边界

- `px4_assets/airframes/22000_gz_rc_cessna_dual_cam` 是 **Gazebo SITL 专用** 的 airframe，里面有仿真输出和 Gazebo 双相机配置；**不要直接刷到实机飞控**。
- 实机用 PX4 标准固定翼 airframe（Generic Fixed Wing 或与实际机型对应的 airframe），再加载本项目的任务/模式/投放参数。SITL 里的五边任务、`RC_MAP_FLTMODE=5`、`COM_FLTMODE3=3`、`DO_GRIPPER` 仍然适用。
- 实机的下视相机不再走 Gazebo 话题；`vision_video_node.py` 需要改为 V4L2/ROS 2 图像源。这是后续软件适配项，本文先给出相机和 RK3588 的部署/测试方法。

## 安全提醒

- 所有舵机、电机测试必须 **拆桨**，飞机固定，电池远离可燃物。
- V6X **不给舵机供电**；必须给 M1~M8/A1~A8 的 `+` 排供给合适的 5V/6V BEC，否则舵机不动作或反向倒灌。
- V6X 的模拟电池监测不走 ADC，必须用 **CAN PMU lite**（或 DroneCAN 电源模块）接 `POWER C1/C2`；不要拿普通分压模块接 ADC。
- Orange Pi 的 GPIO/UART 是 **3.3V**，只接 V6X TELEM 的 TX/RX/GND，**不要接 TELEM 的 5V**，也不要把 5V 灌进 40Pin。
- 首次通电、首次刷机、首次解锁都按 [FLASHING.md](FLASHING.md) 的台架检查表逐项打勾。
