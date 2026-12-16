# Windows：WSL2、WSLg、QGC 防火墙

## 1. 系统要求

- Windows 11（当前 Build 26300 满足）；
- BIOS 开启 VT-x/SVM（当前 HypervisorPresent=True，通常已开启）；
- 建议 WSL 16GB / 16 核，Windows 留 16GB；
- 磁盘：WSL + PX4 + Gazebo 约 30–40GB；C 盘当前 81GB 空闲够，建议把 WSL 发行版放 D:。

## 2. 安装 WSL2

管理员 PowerShell：

```powershell
cd D:\parabola\gazebo_sitl_ros2
Set-ExecutionPolicy -Scope Process Bypass
.\scripts\setup_wsl.ps1
```

脚本会：

- `wsl --install -d Ubuntu-24.04`；
- `wsl --set-default-version 2`；
- 写 `C:\Users\<你>\.wslconfig`（16GB/16核/8GB swap/mirrored 网络/WSLg）；
- 添加入站防火墙规则 UDP 5600-5602（QGC 视频）和 14550（MAVLink）。

安装完成后**重启 Windows**，再从开始菜单打开 Ubuntu 24.04，创建 Linux 用户。

检查：

```powershell
wsl -l -v
wsl --status
```

## 3. WSLg 图形界面

Windows 11 自带 WSLg（`guiApplications=true`）。在 Ubuntu 里：

```bash
echo $DISPLAY
sudo apt update && sudo apt install -y mesa-utils
glxinfo -B | head
```

- `DISPLAY` 非空、`glxinfo` 有输出 → Gazebo GUI 可显示；
- 若 Gazebo 黑屏/OpenGL 报错：
  ```bash
  export LIBGL_ALWAYS_SOFTWARE=1
  ```
  仍会显示 GUI，只是软件渲染；你的 20 核 CPU 足够跑 720p。

## 4. QGC Windows

安装 QGroundControl（Windows 64 位）。QGC 会：

- 通过 UDP 14550 接收任务导演发送的模拟 PX4 MAVLink 遥测（`networkingMode=mirrored` 自动连上；旧版 PX4 路径则连接 PX4 SITL）；
- 通过 UDP 5602 接收 ROS 2 合成的 H.264 视频（下视识别 + FPV + LiDAR 面板）。

### 防火墙

管理员 PowerShell：

```powershell
.\scripts\allow_qgc_firewall.ps1
```

或手动：

```powershell
New-NetFirewallRule -DisplayName "Parabola QGC Video" -Direction Inbound -Protocol UDP -LocalPort 5600-5602 -Action Allow
New-NetFirewallRule -DisplayName "Parabola PX4 MAVLink" -Direction Inbound -Protocol UDP -LocalPort 14550 -Action Allow
```

### 网络模式

- 推荐 `.wslconfig` 的 `networkingMode=mirrored`：WSL 与 Windows 共享 localhost，QGC 连 `udp:14550`、视频 `127.0.0.1:5602` 最省事；
- 如果改回 NAT：用 `QGC_HOST` 指向 Windows 主机 IP（视频和模拟 MAVLink 都会发往该地址）：
  ```bash
  QGC_HOST=192.168.x.x bash scripts/run_strike_demo.sh
  ```
  QGC 的 MAVLink 连接可能也需要手动添加 WSL IP:14550。

## 5. QGC 视频设置

1. QGC → 左上角 Q → Application Settings；
2. Video；
3. Source：**UDP h.264 Video Stream**；
4. UDP URL/Port：`0.0.0.0:5602` 或 `5602`；
5. 回到 Fly 视图，点击视频小窗放大/交换。

如果视频窗口黑屏：

- 确认 WSL 里 `gst-inspect-1.0 x264enc rtph264pay udpsink` 都有输出；
- 确认 QGC 设置的是 UDP H.264，不是 RTSP；
- 确认 Windows 防火墙允许 UDP 5600-5602；
- 确认没有另一个程序占用 5602；
- 确认 QGC 与 WSL 网络模式匹配（mirrored 或 QGC_HOST 指向 Windows IP）。

## 6. 磁盘

WSL 默认在 C:。若空间紧张，可把发行版移到 D:：

```powershell
wsl --manage Ubuntu-24.04 --move D:\WSL\Ubuntu-24.04
```

或使用 `wsl --export` / `wsl --import`。至少保留 20GB 空闲给 WSL、PX4 build 和 Gazebo 日志。
