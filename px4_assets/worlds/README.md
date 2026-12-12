# Worlds

- `parabola_aruco.sdf`（由 `install_px4_assets.sh` 安装到 PX4）：地面 + 2m ArUco `DICT_4X4_50` ID 0 目标。
- 世界名：`parabola_aruco`；默认启动 `PX4_GZ_WORLD=parabola_aruco`。
- 目标模型：`parabola_arucotag`，纹理 `aruco_0.png`。
- 目标放在起飞方向前方 80m：`<include><pose>80 0 0.002 0 0 0</pose></include>`。
- 如果要改目标位置/尺寸，编辑 `parabola_aruco.sdf` 的 include pose，或 `models/parabola_arucotag/model.sdf` 的 `<size>`；纹理尺寸按实际打印比例换算。
- PX4 的 `server.config` 已启用 `gz-sim-sensors-system`，相机应自动发布图像；若没有话题，检查 `gz topic -l` 和 PX4 版本。
