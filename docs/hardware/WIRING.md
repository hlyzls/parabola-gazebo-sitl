# PARABOLA 实机接线

> 目标配置：**CUAV Pixhawk V6X v2 + Orange Pi 5 Plus 16GB**。  
> 先完成台架接线和万用表检查，再装机体。所有 UART 都是 **3.3V TTL**，不要接 5V。  
> 文中 `hardware/...` 路径默认相对于 **仓库根目录**。

## 1. 总体接线图

```mermaid
flowchart TB
    BAT[6S LiPo] --> PMU[CUAV CAN PMU lite]
    PMU -->|POWER C1 6Pin| FC[CUAV V6X v2]

    BAT --> BEC5[5V/4A BEC]
    BEC5 -->|Type-C 电源口| PI[Orange Pi 5 Plus]
    BAT --> BEC6[5V/6V 舵机 BEC]
    BEC6 -->|舵机排 +| SERVO[舵面/投放舵机]

    RC[SBUS 接收机] -->|SBUS| FC
    GPS[CUAV NEO 3 Pro] -->|CAN1 或 GPS1| FC

    FC -->|TELEM2 TX/RX/GND| PI
    FC -.->|ETH 100M 可选| PI

    FC -->|M1-M8| SURF[油门/副翼/升降/方向]
    FC -->|AUX5 信号| REL[投放舵机]

    PI -->|USB| CAM[下视相机]
    PI -->|USB/采集| FPV[FPV 图传]
    PI -->|UDP 14550| QGC[QGC 地面站]
```

## 2. 关键连线表

| 从 | 到 | 信号 | 说明 |
|---|---|---|---|
| V6X `POWER C1` | CAN PMU lite 6Pin | 5.2V / CAN | **必须用 CAN PMU**；V6X 不支持 ADC 模拟电池监测 |
| V6X `TELEM2` pin 2 (TX) | Orange Pi 40Pin **pin 10** (UART6_RX) | 3.3V UART | 交叉：飞控 TX → Pi RX |
| V6X `TELEM2` pin 3 (RX) | Orange Pi 40Pin **pin 8** (UART6_TX) | 3.3V UART | 交叉：飞控 RX → Pi TX |
| V6X `TELEM2` pin 6 (GND) | Orange Pi 40Pin GND（pin 6/9/14/20/25/30/34/39） | GND | **共地必须接** |
| V6X `TELEM2` pin 1 (5V) | 不接 | — | 不要用飞控 TELEM 5V 给 Pi 供电 |
| V6X `TELEM2` pin 4/5 (CTS/RTS) | 不接 | — | 首版不用硬件流控 |
| V6X `DSM/SBUS` | SBUS 接收机 | SBUS | 5V/GND/SBUS；确认接收机支持 SBUS |
| V6X `GPS1` | NEO 3 Pro / GPS+安全开关 | UART/I2C/CAN | 按 GPS 接口选；NEO 3 Pro 可用 CAN1 |
| V6X `AUX5` 信号 | 投放舵机信号 | PWM | 舵机 +/− 由外部 BEC 供电，见第 5 节 |
| V6X `M1–M8` | 油门/舵面舵机 | PWM | 按实际 airframe 的输出映射 |
| Orange Pi Type-C 电源口 | 5V/4A BEC | 5V | **网口旁边那个 Type-C 才是电源口**；另一个没有供电功能 |
| Orange Pi USB | 下视 UVC 相机 | USB | 1080p/MJPG；先 `v4l2-ctl` 验证 |
| Orange Pi `eth0`（可选） | V6X `ETH` | 100M | 首次联调优先用 UART，Ethernet 作为后续高速链路 |

### Orange Pi 5 Plus UART6_M1 引脚

官方 40Pin 复用表中，**UART6_M1**：

| 信号 | 40Pin 物理引脚 | 设备节点 | dtbo |
|---|---|---|---|
| UART6_TX | **pin 8** | `/dev/ttyS6` | `rk3588-uart6-m1` |
| UART6_RX | **pin 10** | `/dev/ttyS6` | `rk3588-uart6-m1` |
| GND | pin 6/9/14/20/25/30/34/39 | — | — |

默认 UART 是关闭的，必须启用：

```bash
# Ubuntu Rockchip / 部分 Orange Pi Ubuntu：
sudo nano /boot/orangepiEnv.txt
# 加入或修改：
overlays=uart6-m1
sudo reboot

# 官方 Orange Pi OS 也可以：
sudo orangepi-config
# System -> Hardware -> 选中 uart6-m1 -> Save -> Back -> Reboot

# 重启后确认：
ls -l /dev/ttyS6
sudo systemctl disable --now serial-getty@ttyS6.service 2>/dev/null || true
sudo usermod -aG dialout "$USER"
```

> Armbian 的配置文件是 `/boot/armbianEnv.txt`，同样加 `overlays=uart6-m1`。  
> 如果 `/dev/ttyS6` 不存在，先用 `dmesg | grep ttyS` 和 `ls /dev/ttyS*` 确认实际节点，不要盲接。

### 线序和电平检查

1. 断电，用万用表确认 V6X TELEM2 pin 1 是 5V、pin 6 是 GND（不要凭颜色）。
2. 只接 **TX/RX/GND** 三根；先不接 CTS/RTS。
3. 上电前用通断档确认：
   - V6X TX（pin 2）→ Pi pin 10；
   - V6X RX（pin 3）→ Pi pin 8；
   - GND ↔ GND；
   - 5V 没有短到 Pi 的 3.3V/信号脚。
4. 首次上电先用 57600 或 115200 低速，确认能收到心跳后再改 921600。

## 3. 供电设计

| 负载 | 电源 | 电流预算 | 说明 |
|---|---|---:|---|
| V6X + GPS/RC | CAN PMU lite | 5.2V / ≥3A | V6X 电源口要求；PMU 支持 3–14S |
| Orange Pi 5 Plus | 独立 5V/4A BEC | 5V / 4A | 峰值含 NVMe/相机/无线；不要从 TELEM 5V 取电 |
| 舵机/投放 | 独立 5V/6V 5–10A BEC | 按舵机堵转电流 | V6X 不给舵机供电；舵机排 `+` 接 BEC |
| 图传/相机 | 按模块规格 | — | 单独滤波，避免污染飞控/ Pi |

布线原则：

- **单点共地**：电池负极 → PMU/电调/BEC 的 GND → 飞控 GND → Pi GND → 舵机 BEC GND，避免地环路。
- 动力线（电池→电调）和信号线（UART/RC/GPS）分开走，交叉处尽量 90°。
- Pi 的 5V 输入加保险丝/自恢复保险，Type-C 线用短而粗的。
- 舵机 BEC 的 `+` 只接舵机排，不要反灌到飞控 5V。
- 所有插头做防松（热熔胶/扎带），机上振动会导致 JST-GH 松动。

## 4. MAVLink / 伴飞链路

### 方案 A：MAVLink（首飞推荐）

- PX4：`TELEM2` 配成 MAVLink，波特率 921600：
  - QGC → Vehicle Setup → MAVLink：
    - `MAV_1_CONFIG = TELEM2`
    - `MAV_1_MODE = Onboard`（或 Normal，按需要）
    - `SER_TEL2_BAUD = 921600`
  - 保存后重启飞控。
- Pi：`mavlink-router` 从 `/dev/ttyS6` 读 MAVLink，向 UDP 14550 转发：

```bash
# 如果 Ubuntu 源里有包：
sudo apt install -y mavlink-router
# 没有包时按 FLASHING.md 从源码编译，再执行下面两步
sudo mkdir -p /etc/mavlink-router/config.d
sudo cp hardware/rk3588/mavlink-router.conf /etc/mavlink-router/config.d/parabola.conf
sudo systemctl enable --now mavlink-router
```

- QGC 在同一个网络里连 `udp://<Pi_IP>:14550`。
- 验证：

```bash
sudo systemctl status mavlink-router --no-pager
sudo journalctl -u mavlink-router -n 50 --no-pager
```

QGC 能看到心跳、姿态、GPS；`mavlink status` 里 TELEM2 有收发。

> `mavlink-router` 的包名/版本在不同 Ubuntu 源可能不同；如果没有 apt 包，按 [FLASHING.md](FLASHING.md) 从源码编译。

### 方案 B：uXRCE-DDS（后续 ROS 2 自主）

- PX4：`UXRCE_DDS_CFG = TELEM2`，`SER_TEL2_BAUD = 921600`，重启。
- Pi：

```bash
# 安装/编译 MicroXRCEAgent 后：
MicroXRCEAgent serial --dev /dev/ttyS6 -b 921600
```

- 验证：`ros2 topic list` 能看到 `/fmu/out/...`。
- **同一个 TELEM 不能同时跑 MAVLink 和 uXRCE-DDS**。如果 QGC 也要连，给 QGC 用 TELEM1 数传，或让 Pi 额外转发 MAVLink。

### 方案 C：Ethernet（可选，高速）

- V6X ETH（100M）↔ Pi `eth0`，静态 IP，例如 Pi `192.168.10.2/24`。
- 可跑 uXRCE-DDS UDP 或 MAVLink UDP；具体 PX4 网络参数按 `UXRCE_DDS_PRT`/`UXRCE_DDS_AG_IP` 配置。
- **首飞不要依赖 Ethernet**；先把 UART 链路跑通，Ethernet 作为备份/高带宽通道。

## 5. 投放机构（DO_GRIPPER）

实机把 `DO_GRIPPER` 映射到 **AUX5** 的舵机输出：

1. 舵机信号 → V6X `AUX5` 信号脚；舵机 `+`/`−` → 外部 5V/6V BEC（共地）。
2. QGC → Vehicle Setup → Actuators：
   - 把 `AUX5` 的功能设为 **Gripper**；
   - 确认 PWM 行程（例如 1000–2000）和机械开/闭位置。
3. 参数：
   - `PD_GRIPPER_TYPE = 0`（Binary Grab/Release）
   - `PD_GRIPPER_TO = 1.0`（无位置反馈时等待 1s）
   - 台架测试可设 `COM_PREARM_MODE = Always`，让电机不转但舵机可动。
4. 用 QGC MAVLink Shell 测试：

```text
payload_deliverer gripper_test
```

5. 任务里的 `DO_GRIPPER`（action=release）会触发同一个输出；先地面空载测试，再装投放机构。

> 如果投放机构是电磁铁/大电流负载，不要直接由飞控 AUX 供电；用继电器/MOS 管，飞控只给信号，负载独立供电并加续流二极管。

## 6. 遥控器与模式开关

- 接收机用 **SBUS** 接 V6X `DSM/SBUS`；QGC → Radio 校准。
- 第 5 通道设 6 档开关；参数：
  - `RC_MAP_FLTMODE = 5`
  - `COM_FLTMODE1..6 = 0,2,3,4,5,11`
- 第 3 档 = Mission = PARABOLA 五边任务。QGC 顶部应显示 `Mission`。
- 实机 **不要** 加载 SITL 的 `RC_CHAN_CNT`/`COM_RC_IN_MODE` 标定；让 QGC 的 RC 校准写入。
- 设置并测试遥控失效保护（`NAV_RCL_ACT` 建议 Return 或 Hold），在地面关遥控器验证模式/报警。

## 7. 台架通电顺序

1. 拆桨，飞机固定，舵机连杆断开或留空行程。
2. 只接飞控 + GPS + RC + USB（不接动力电池），QGC 检查传感器/遥控。
3. 接 CAN PMU + 电池，检查电压/电流读数；确认无过流。
4. 接 Pi 5V/4A BEC，先空载测 5.0–5.2V，再接 Pi；SSH 登录。
5. 接 TELEM2 三根线，确认 Pi `/dev/ttyS6` 有数据、QGC 有心跳。
6. 接舵机 BEC，逐路测试舵机方向/行程；最后接投放舵机。
7. 全部通过后装桨，做系留/地面滑跑测试。
