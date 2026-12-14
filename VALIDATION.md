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

## 已知限制 / 说明

- PX4 SITL 自带的 `GstCameraSystem` 会自动把 FPV/下视推到 **5600/5601**；在 GUI 启动时本机遇到 `GstNvAutoGpuH264Enc ... rc-mode` 属性错误并 “Failed to link GStreamer elements”。这只影响 5600/5601 原始流；本包 5602 合成流不受影响。
- QGC 截图时 `Comms Lost` 是因为 PX4 重启；QGC 重启/Connect 后恢复。
- QGC 5.1.5 可能提示缺少 `FW_ARP_MODE`、`CBRK_AIRSPD_CHK`：PX4 浅克隆无 tag，`AUTOPILOT_VERSION=0.0.0`，QGC 使用了不匹配的参数元数据。点 OK 即可，不影响 RC 模式切换、任务上传和 5602 视频。
- Gazebo GUI 窗口在 WSLg + 远程桌面环境下可能被其他窗口遮挡或最小化；任务栏/Alt+Tab 切回即可。即使窗口不可见，`/gui/screenshot` 仍能证明渲染正常。
- 演示截图包使用**脚本化 SITL 姿态**锁定在下风边，以保证四路画面数据完全一致；PX4 固定翼自动起飞/五边自动飞行仍在调参，不能把截图当作已经完成真实自动起降的证据。
- QGC 画面为“纯视频”模式截图，顶部 `Disconnected` 表示未接 MAVLink；连接 `udp:14550` 后才会同时显示飞行遥测。

## 常用命令

```bash
# WSL
cd /mnt/d/parabola/gazebo_sitl_ros2
bash scripts/check_stack.sh
bash scripts/install_px4_assets.sh
bash scripts/build_ros2.sh
bash scripts/run_sitl.sh
```

```powershell
# Windows
cd D:\parabola\gazebo_sitl_ros2
.\scripts\run_qgc_windows.ps1
```
