# QGroundControl 实时视频设置

本项目把 **下视识别主画面 + FPV 前视画中画 + 前向/下向 LiDAR 扫描图** 合成为一路 H.264 RTP，通过 UDP **5602** 发给 QGC。

QGC 的 Fly 视图可以同时看到：

- 下视相机主画面；
- ArUco 绿色识别框、ID、中心像素；
- 左下角 FPV 前视画中画；
- 右侧上下两个 LiDAR 顶视图面板（FRONT LIDAR / DOWN LIDAR，含距离环与点云）；
- 顶部标题、底部目标状态/FPS/端口。

自主打击演示中，`ground/parabola_mission.py` 还会通过 UDP **14550** 向 QGC 发送模拟 PX4 MAVLink 心跳/位置/姿态/模式（起飞、任务、投放后 RTL、返航完成 Hold）；QGC 的 MAVLink 自动连接即可看到飞行状态。任务导演对 QGC 的任务/围栏/集结点查询返回空列表（0 项），所以 QGC 地图不会叠加地理围栏或橙色任务航线，只显示飞机与视频。

## 1. QGC 设置

1. 打开 QGroundControl（Windows 64 位，已验证 5.1.5）；
2. 左上角 **Q** → **Application Settings**；
3. 选择 **Video**；
4. Source：**UDP h.264 Video Stream**；
5. UDP URL：`0.0.0.0:5602`（新版）或 UDP Port：`5602`；
6. Aspect Ratio：Auto；
7. 回到 Fly 视图，左下视频小窗应出现；点击可放大/与地图交换。

> 5600 是 PX4 SITL 自带的原始 FPV 推流，5601 是原始下视；它们没有识别框，而且依赖 PX4 的 NVIDIA/软件编码器。**QGC 请使用 5602**。

### 直接写 INI（可选）

本机 QGC 5.1.5 已验证以下配置可正常启动并播放：

```ini
[Video]
videoSource=UDP h.264 Video Stream
udpUrl=0.0.0.0:5602
```

文件位置：`C:\Users\<用户名>\AppData\Roaming\QGroundControl\QGroundControl.ini`。

如果 QGC 在启动时崩溃，删除 `[Video]` 段，先让 QGC 以 Video=Disabled 启动，再在界面里设置 5602；或使用安装程序的 GPU Compatibility / Safe Mode。

## 2. Windows 防火墙

管理员 PowerShell：

```powershell
New-NetFirewallRule -DisplayName "Parabola QGC Video" -Direction Inbound -Protocol UDP -LocalPort 5600-5602 -Action Allow
New-NetFirewallRule -DisplayName "Parabola PX4 MAVLink" -Direction Inbound -Protocol UDP -LocalPort 14550 -Action Allow
```

或运行 `scripts/allow_qgc_firewall.ps1`。

## 3. 网络模式

### 推荐：mirrored

`.wslconfig`：

```ini
[wsl2]
memory=16GB
processors=16
swap=8GB
networkingMode=mirrored
guiApplications=true
```

- QGC 连 `udp:14550`；
- 视频发到 `127.0.0.1:5602`；
- WSL 与 Windows 共享网络栈。

本机用 mirrored 模式验证通过：QGC 绑定 `0.0.0.0:5602`，WSL 内发送端推流，QGC 实时显示。

### NAT

如果使用默认 NAT：

```bash
# 在 WSL 里查看 Windows 主机 IP（默认网关）
ip route | awk '/^default/ {print $3}'
```

启动时指定：

```bash
QGC_HOST=172.x.x.x bash scripts/run_strike_demo.sh
```

QGC 的 MAVLink 连接可能也要手动添加 WSL IP:14550，或改用 mirrored。

## 4. 画面布局

- 主画面：下视相机，ArUco 识别框、ID、中心点；
- 左下角：FPV 前视画中画；
- 右侧：上为 `FRONT LIDAR`（前向 120°、俯仰 -45°~+15°，80 m 距离环），下为 `DOWN LIDAR`（360° 地面扫描环，45 m 距离环）；
- 顶部：`PARABOLA SITL / DOWN + TARGET`，右上 FPS/端口；
- 底部：目标检测状态、高度/地速。

QGC 只接收一路视频，所以用合成流同时显示相机、目标识别和 LiDAR；同样的合成画面也发布在 ROS 话题 `/parabola/composite`，单独面板在 `/parabola/lidar/front/annotated` 与 `/parabola/lidar/down/annotated`。

## 5. 黑屏排查

```bash
# WSL 内
gst-inspect-1.0 x264enc
gst-inspect-1.0 rtph264pay
gst-inspect-1.0 udpsink
echo $DISPLAY
glxinfo -B | head
ros2 topic list | grep camera
ros2 topic echo /parabola/target/status --once
```

- 没有 `x264enc`：安装 `gstreamer1.0-plugins-ugly`；
- 没有 `rtph264pay`/`udpsink`：安装 `gstreamer1.0-plugins-good`；
- 接收端解码需要 `h264parse`：安装 `gstreamer1.0-plugins-bad`；
- 有相机话题但 QGC 黑：检查 Windows 防火墙、QGC 源类型/端口（**5602**）、WSL 网络模式；
- 另一个程序占用 5602：关闭测试用的 `gst-launch-1.0` 或 `ffplay`，QGC 才能监听；
- QGC 自身 GStreamer 故障：可尝试 QGC 设置 Video backend 切换到 Qt Multimedia（但推荐默认 GStreamer）。

## 6. 测试流（可选）

在 WSL 内用 GStreamer 发测试画面到 **5603**（避免和 QGC 的 5602 冲突）：

```bash
gst-launch-1.0 videotestsrc pattern=ball ! video/x-raw,width=1280,height=720,framerate=30/1 \
  ! x264enc tune=zerolatency speed-preset=ultrafast \
  ! rtph264pay config-interval=1 pt=96 \
  ! udpsink host=127.0.0.1 port=5603 sync=false
```

把 QGC 的 UDP URL 临时改成 `0.0.0.0:5603`，应显示小球；测完改回 5602。不要占用 5602，否则 QGC 无法绑定。
