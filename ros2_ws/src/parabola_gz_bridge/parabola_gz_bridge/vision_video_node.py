#!/usr/bin/env python3
"""Gazebo fixed-wing dual-camera overlay + QGC H.264 stream.

Subscribes to the ROS 2 images bridged from Gazebo:
  * down camera  -> ArUco detection, annotated target image
  * FPV camera   -> picture-in-picture
Composites a 1280x720 frame and sends H.264/RTP to QGroundControl over UDP
(port 5602 by default).  The annotated down image is also published on
``/parabola/target/annotated`` for future ground-side processing.
"""

from __future__ import annotations

import json
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10 import pointcloud_packed_pb2 as PointCloudPacked
except Exception:  # pragma: no cover - depends on Gazebo Python bindings
    GzNode = None
    PointCloudPacked = None

try:
    import gi

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
except Exception:  # pragma: no cover - depends on system GStreamer
    Gst = None


def _fit_letterbox(image: np.ndarray, width: int, height: int) -> np.ndarray:
    """Resize preserving aspect ratio into a black canvas."""
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    if image is None or image.size == 0:
        return canvas
    h, w = image.shape[:2]
    scale = min(width / max(w, 1), height / max(h, 1))
    nw, nh = max(1, int(w * scale)), max(1, int(h * scale))
    resized = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_AREA)
    x0 = (width - nw) // 2
    y0 = (height - nh) // 2
    canvas[y0 : y0 + nh, x0 : x0 + nw] = resized
    return canvas


def _put(image, text, xy, scale=0.55, color=(240, 245, 250), thickness=1):
    cv2.putText(
        image,
        str(text),
        (int(xy[0]), int(xy[1])),
        cv2.FONT_HERSHEY_SIMPLEX,
        float(scale),
        color,
        int(thickness),
        cv2.LINE_AA,
    )


class VisionVideoNode(Node):
    def __init__(self):
        super().__init__("parabola_vision_video")

        self.declare_parameter("fpv_topic", "/parabola/fpv/image")
        self.declare_parameter("down_topic", "/parabola/down/image")
        self.declare_parameter("qgc_host", "127.0.0.1")
        self.declare_parameter("qgc_port", 5602)
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 30)
        self.declare_parameter("bitrate_kbps", 4000)
        self.declare_parameter("aruco_dictionary", "DICT_4X4_50")
        self.declare_parameter("target_id", -1)
        self.declare_parameter("enable_qgc_stream", True)
        self.declare_parameter(
            "telemetry_json", "/mnt/d/parabola/gazebo_sitl_ros2/ground/telemetry.json"
        )
        self.declare_parameter("front_lidar_topic", "/parabola/front_lidar/points/points")
        self.declare_parameter("down_lidar_topic", "/parabola/down_lidar/points/points")
        self.declare_parameter("enable_lidar", True)

        self.fpv_topic = str(self.get_parameter("fpv_topic").value)
        self.down_topic = str(self.get_parameter("down_topic").value)
        self.qgc_host = str(self.get_parameter("qgc_host").value)
        self.qgc_port = int(self.get_parameter("qgc_port").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = max(5, int(self.get_parameter("fps").value))
        self.bitrate_kbps = int(self.get_parameter("bitrate_kbps").value)
        self.target_id = int(self.get_parameter("target_id").value)
        self.enable_qgc_stream = bool(self.get_parameter("enable_qgc_stream").value)
        self.telemetry_json = str(self.get_parameter("telemetry_json").value)
        self.front_lidar_topic = str(self.get_parameter("front_lidar_topic").value)
        self.down_lidar_topic = str(self.get_parameter("down_lidar_topic").value)
        self.enable_lidar = bool(self.get_parameter("enable_lidar").value)

        self.bridge = CvBridge()
        self.latest_fpv: np.ndarray | None = None
        self.latest_down: np.ndarray | None = None
        self.latest_down_stamp: float | None = None
        self.last_detection: dict = {}
        self.fps_measured = 0.0
        self._last_frame_time = time.monotonic()
        self._gst_pts = 0

        self._lidar_lock = threading.Lock()
        self.front_lidar_points = np.zeros((0, 3), dtype=np.float32)
        self.down_lidar_points = np.zeros((0, 3), dtype=np.float32)
        self.front_lidar_stamp = 0.0
        self.down_lidar_stamp = 0.0
        self.front_lidar_min = None
        self.down_lidar_min = None
        self._gz_node = None

        self.create_subscription(
            Image, self.fpv_topic, self._fpv_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, self.down_topic, self._down_cb, qos_profile_sensor_data
        )
        self.annotated_pub = self.create_publisher(
            Image, "/parabola/target/annotated", qos_profile_sensor_data
        )
        self.composite_pub = self.create_publisher(
            Image, "/parabola/composite", qos_profile_sensor_data
        )
        self.status_pub = self.create_publisher(String, "/parabola/target/status", 10)
        self.front_lidar_pub = self.create_publisher(
            Image, "/parabola/lidar/front/annotated", qos_profile_sensor_data
        )
        self.down_lidar_pub = self.create_publisher(
            Image, "/parabola/lidar/down/annotated", qos_profile_sensor_data
        )
        if self.enable_lidar:
            self._start_lidar()

        self.detector = self._make_detector(
            str(self.get_parameter("aruco_dictionary").value)
        )
        self.pipeline = None
        self.appsrc = None
        if self.enable_qgc_stream:
            self._start_gstreamer()

        self.timer = self.create_timer(1.0 / self.fps, self._render)
        self.get_logger().info(
            f"FPV={self.fpv_topic}  DOWN={self.down_topic}  "
            f"QGC={self.qgc_host}:{self.qgc_port}  fps={self.fps}"
        )
        if self.detector is None:
            self.get_logger().warn(
                "cv2.aruco is unavailable; video will stream without target overlay"
            )

    # ------------------------------------------------------------------ lidar
    def _start_lidar(self) -> None:
        if GzNode is None or PointCloudPacked is None:
            self.get_logger().warn(
                "Gazebo Python transport not available; LiDAR panels disabled"
            )
            return
        try:
            node = GzNode()
            node.subscribe(
                PointCloudPacked.PointCloudPacked,
                self.front_lidar_topic,
                lambda msg: self._lidar_cb(msg, "front"),
            )
            node.subscribe(
                PointCloudPacked.PointCloudPacked,
                self.down_lidar_topic,
                lambda msg: self._lidar_cb(msg, "down"),
            )
            self._gz_node = node
            self.get_logger().info(
                f"LiDAR topics: front={self.front_lidar_topic}  down={self.down_lidar_topic}"
            )
        except Exception as exc:
            self.get_logger().warn(f"LiDAR subscription failed: {exc}")

    def _lidar_cb(self, msg, which: str) -> None:
        try:
            step = int(msg.point_step)
            n = int(msg.width) * int(msg.height)
            if step <= 0 or n <= 0:
                return
            offsets = {f.name: int(f.offset) for f in msg.field}
            if not all(k in offsets for k in ("x", "y", "z")):
                return
            raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
            raw = raw[: n * step].reshape(n, step)
            cols = []
            for key in ("x", "y", "z"):
                off = offsets[key]
                cols.append(raw[:, off : off + 4].copy().view("<f4").reshape(-1))
            pts = np.stack(cols, axis=1)
            valid = np.isfinite(pts).all(axis=1) & (np.abs(pts) < 500.0).all(axis=1)
            pts = pts[valid]
            # Drop the all-zero sentinel points some Gazebo lidar configs emit.
            pts = pts[np.linalg.norm(pts, axis=1) > 0.05]
            ranges = np.linalg.norm(pts, axis=1)
            min_range = float(ranges.min()) if ranges.size else None
            stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
            with self._lidar_lock:
                if which == "front":
                    self.front_lidar_points = pts.astype(np.float32, copy=False)
                    self.front_lidar_stamp = stamp
                    self.front_lidar_min = min_range
                else:
                    self.down_lidar_points = pts.astype(np.float32, copy=False)
                    self.down_lidar_stamp = stamp
                    self.down_lidar_min = min_range
        except Exception as exc:
            self.get_logger().warn(f"LiDAR parse failed ({which}): {exc}")

    # ------------------------------------------------------------------ inputs
    def _fpv_cb(self, msg: Image) -> None:
        try:
            self.latest_fpv = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"FPV image conversion failed: {exc}")

    def _down_cb(self, msg: Image) -> None:
        try:
            self.latest_down_stamp = float(msg.header.stamp.sec) + float(
                msg.header.stamp.nanosec
            ) * 1e-9
            self.latest_down = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            if not getattr(self, "_down_logged", False):
                self._down_logged = True
                self.get_logger().info(f"first down frame: {self.latest_down.shape}")
        except Exception as exc:
            self.get_logger().warn(f"down image conversion failed: {exc}")

    # ------------------------------------------------------------------ vision
    def _make_detector(self, dictionary_name: str):
        if not hasattr(cv2, "aruco"):
            return None
        name = dictionary_name.upper()
        if not hasattr(cv2.aruco, name):
            self.get_logger().warn(f"unknown ArUco dictionary {name}; using DICT_4X4_50")
            name = "DICT_4X4_50"
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        if hasattr(cv2.aruco, "ArucoDetector"):
            params = cv2.aruco.DetectorParameters()
            try:
                params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            except Exception:
                pass
            return cv2.aruco.ArucoDetector(dictionary, params)
        return {"dictionary": dictionary}

    def _detect(self, image: np.ndarray) -> tuple[np.ndarray, dict]:
        annotated = image.copy()
        status: dict = {"detected": False, "stamp": time.time()}
        if self.detector is None:
            _put(annotated, "cv2.aruco unavailable", (20, 72), 0.7, (0, 0, 255), 2)
            return annotated, status
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        try:
            if isinstance(self.detector, dict):
                # OpenCV 4.6 on Ubuntu 24.04 segfaults when DetectorParameters
                # is passed by keyword here; the defaults are sufficient.
                corners, ids, _ = cv2.aruco.detectMarkers(
                    gray, self.detector["dictionary"]
                )
            else:
                corners, ids, _ = self.detector.detectMarkers(gray)
        except Exception as exc:
            _put(annotated, f"ArUco error: {exc}", (20, 72), 0.5, (0, 0, 255), 2)
            return annotated, status

        if ids is None or not corners:
            _put(annotated, "TARGET: SEARCHING", (20, 72), 0.7, (0, 190, 255), 2)
            return annotated, status

        chosen = None
        ids_flat = np.asarray(ids, dtype=int).reshape(-1)
        for marker, marker_id in zip(corners, ids_flat):
            pts = np.asarray(marker, dtype=float).reshape(4, 2)
            area = abs(cv2.contourArea(pts.astype(np.float32)))
            if self.target_id >= 0 and int(marker_id) != self.target_id:
                continue
            if chosen is None or area > chosen[0]:
                chosen = (area, int(marker_id), pts)
        if chosen is None:
            _put(annotated, f"TARGET: ID {self.target_id} NOT FOUND", (20, 72), 0.65, (0, 190, 255), 2)
            return annotated, status

        area, marker_id, pts = chosen
        center = pts.mean(axis=0)
        side = float(np.mean([np.linalg.norm(pts[(i + 1) % 4] - pts[i]) for i in range(4)]))
        cv2.polylines(
            annotated,
            [pts.astype(np.int32).reshape(-1, 1, 2)],
            True,
            (0, 255, 120),
            2,
            cv2.LINE_AA,
        )
        cv2.drawMarker(
            annotated,
            (int(center[0]), int(center[1])),
            (0, 0, 255),
            cv2.MARKER_CROSS,
            24,
            2,
        )
        _put(annotated, f"TARGET ID {marker_id}", (max(10, int(center[0]) + 14), max(24, int(center[1]) - 12)), 0.65, (0, 255, 120), 2)
        _put(annotated, f"center ({center[0]:.0f},{center[1]:.0f})  {side:.0f}px", (20, 72), 0.6, (0, 255, 120), 2)
        status = {
            "detected": True,
            "stamp": time.time(),
            "marker_id": int(marker_id),
            "pixel_u": float(center[0]),
            "pixel_v": float(center[1]),
            "pixel_size_px": side,
            "area_px": float(area),
        }
        return annotated, status

    # ------------------------------------------------------------------ compose
    def _telemetry_text(self) -> tuple[str, str]:
        try:
            with open(self.telemetry_json, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            ac = data.get("aircraft", {})
            return f"{float(ac.get('alt_m', 0.0)):.1f} m", f"{float(ac.get('speed_mps', 0.0)):.1f} m/s"
        except Exception:
            return "--", "--"

    def _lidar_panel(self, pts: np.ndarray, which: str, width: int = 360, height: int = 210) -> np.ndarray:
        img = np.zeros((height, width, 3), dtype=np.uint8)
        img[:] = (17, 21, 29)
        if which == "front":
            max_range = 80.0
            scale = (height - 40) / max_range
            cx, cy = width // 2, height - 18
        else:
            max_range = 45.0
            scale = (height - 28) / (2.0 * max_range)
            cx, cy = width // 2, height // 2 + 4

        # Range rings and cross-hairs.
        ring_step = 20.0 if which == "front" else 15.0
        r = ring_step
        while r <= max_range + 0.1:
            radius = int(round(r * scale))
            cv2.circle(img, (cx, cy), radius, (45, 58, 72), 1, cv2.LINE_AA)
            _put(img, f"{int(r)}m", (cx + radius - 22, cy - 4), 0.30, (90, 110, 130), 1)
            r += ring_step
        cv2.line(img, (cx, 22), (cx, cy), (45, 58, 72), 1)
        cv2.line(img, (cx - (width // 2 - 8), cy), (cx + (width // 2 - 8), cy), (45, 58, 72), 1)

        if pts.size:
            if which == "front":
                valid = (pts[:, 0] > -2.0) & (pts[:, 0] <= max_range) & (np.abs(pts[:, 1]) <= max_range)
                px = cx + pts[:, 1] * scale
                py = cy - pts[:, 0] * scale
            else:
                valid = (np.abs(pts[:, 0]) <= max_range) & (np.abs(pts[:, 1]) <= max_range)
                px = cx + pts[:, 1] * scale
                py = cy - pts[:, 0] * scale
            valid &= np.isfinite(pts).all(axis=1)
            if valid.any():
                ranges = np.linalg.norm(pts[valid], axis=1)
                norm = np.clip(ranges / max_range, 0.0, 1.0)
                lut = cv2.applyColorMap(np.arange(256, dtype=np.uint8).reshape(256, 1), cv2.COLORMAP_TURBO)
                colors = lut[(norm * 255).astype(np.uint8), 0]
                px = np.clip(np.rint(px[valid]).astype(int), 0, width - 2)
                py = np.clip(np.rint(py[valid]).astype(int), 0, height - 2)
                for dx, dy in ((0, 0), (1, 0), (0, 1), (1, 1)):
                    img[py + dy, px + dx] = colors
        else:
            _put(img, "WAITING FOR SCAN", (width // 2 - 92, height // 2), 0.5, (120, 140, 160), 1)

        # Vehicle marker.
        if which == "front":
            cv2.fillPoly(img, [np.array([[cx, cy], [cx - 6, cy + 10], [cx + 6, cy + 10]])], (60, 220, 255))
            title = "FRONT LIDAR  (top view, x=forward)"
        else:
            cv2.drawMarker(img, (cx, cy), (60, 220, 255), cv2.MARKER_TRIANGLE_UP, 14, 2)
            title = "DOWN LIDAR  (top view, ground scan)"
        cv2.rectangle(img, (0, 0), (width - 1, height - 1), (80, 110, 140), 1)
        _put(img, title, (10, 18), 0.42, (210, 230, 245), 1)
        min_r = self.front_lidar_min if which == "front" else self.down_lidar_min
        if min_r is not None:
            _put(img, f"nearest {min_r:5.1f} m   pts {len(pts)}", (10, height - 8), 0.40, (120, 230, 255), 1)
        return img

    def _render(self) -> None:
        if self.latest_down is None and self.latest_fpv is None:
            return

        down_annotated, detection = (
            self._detect(self.latest_down)
            if self.latest_down is not None
            else (None, {"detected": False, "stamp": time.time()})
        )
        detection["image_stamp"] = self.latest_down_stamp
        self.last_detection = detection

        canvas = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        if down_annotated is not None:
            canvas[:] = _fit_letterbox(down_annotated, self.width, self.height)
        else:
            _put(canvas, "DOWN CAMERA WAITING", (30, 60), 0.8, (0, 190, 255), 2)

        # FPV picture-in-picture, bottom-left.
        if self.latest_fpv is not None:
            inset_w, inset_h = 380, 214
            inset = _fit_letterbox(self.latest_fpv, inset_w, inset_h)
            x0, y0 = 18, self.height - inset_h - 18
            canvas[y0 : y0 + inset_h, x0 : x0 + inset_w] = inset
            cv2.rectangle(canvas, (x0, y0), (x0 + inset_w, y0 + inset_h), (80, 220, 255), 2)
            _put(canvas, "FPV", (x0 + 10, y0 + 28), 0.62, (80, 220, 255), 2)
        else:
            _put(canvas, "FPV WAITING", (30, self.height - 30), 0.6, (0, 190, 255), 2)

        # LiDAR scan panels, right side: front lidar (top) and downward lidar (bottom).
        if self.enable_lidar:
            with self._lidar_lock:
                front_pts = self.front_lidar_points.copy()
                down_pts = self.down_lidar_points.copy()
            front_panel = self._lidar_panel(front_pts, "front")
            down_panel = self._lidar_panel(down_pts, "down")
            px0 = self.width - front_panel.shape[1] - 16
            py0 = 56
            canvas[py0 : py0 + front_panel.shape[0], px0 : px0 + front_panel.shape[1]] = front_panel
            py1 = py0 + front_panel.shape[0] + 10
            canvas[py1 : py1 + down_panel.shape[0], px0 : px0 + down_panel.shape[1]] = down_panel
            for topic, panel in ((self.front_lidar_pub, front_panel), (self.down_lidar_pub, down_panel)):
                try:
                    msg = self.bridge.cv2_to_imgmsg(panel, encoding="bgr8")
                    msg.header.stamp = self.get_clock().now().to_msg()
                    topic.publish(msg)
                except Exception as exc:
                    self.get_logger().warn(f"lidar image publish failed: {exc}")

        _put(canvas, "PARABOLA SITL  /  DOWN + TARGET", (18, 30), 0.68, (240, 245, 250), 2)
        alt_txt, spd_txt = self._telemetry_text()
        _put(canvas, f"ALT {alt_txt}   GS {spd_txt}", (18, self.height - 48), 0.62, (120, 230, 255), 2)
        if detection.get("detected"):
            text = (
                f"TARGET id={detection.get('marker_id')}  "
                f"px=({detection.get('pixel_u', 0):.0f},{detection.get('pixel_v', 0):.0f})"
            )
        else:
            text = "TARGET: SEARCHING"
        _put(canvas, text, (460, self.height - 16), 0.55, (0, 255, 120) if detection.get("detected") else (0, 190, 255), 2)

        now = time.monotonic()
        dt = now - self._last_frame_time
        self._last_frame_time = now
        if dt > 1e-6:
            instant = 1.0 / dt
            self.fps_measured = 0.9 * self.fps_measured + 0.1 * instant if self.fps_measured else instant
        _put(canvas, f"{self.fps_measured:4.1f} fps  UDP {self.qgc_port}", (self.width - 260, 30), 0.5, (180, 200, 215), 1)

        # Publish the annotated down image and the full QGC composite (camera + LiDAR panels).
        try:
            annotated_down = down_annotated if down_annotated is not None else canvas
            msg = self.bridge.cv2_to_imgmsg(annotated_down, encoding="bgr8")
            msg.header.stamp = self.get_clock().now().to_msg()
            self.annotated_pub.publish(msg)
            comp_msg = self.bridge.cv2_to_imgmsg(canvas, encoding="bgr8")
            comp_msg.header.stamp = msg.header.stamp
            self.composite_pub.publish(comp_msg)
        except Exception as exc:
            self.get_logger().warn(f"annotated publish failed: {exc}")

        status = dict(detection)
        status["fps"] = float(self.fps_measured)
        status["qgc_host"] = self.qgc_host
        status["qgc_port"] = self.qgc_port
        status["front_lidar_min_m"] = self.front_lidar_min
        status["down_lidar_min_m"] = self.down_lidar_min
        status["front_lidar_points"] = int(len(self.front_lidar_points))
        status["down_lidar_points"] = int(len(self.down_lidar_points))
        try:
            self.status_pub.publish(String(data=json.dumps(status)))
        except Exception:
            pass

        self._push_gst(canvas)

    # ------------------------------------------------------------------ QGC UDP
    def _start_gstreamer(self) -> None:
        if Gst is None:
            self.get_logger().error(
                "GStreamer Python bindings unavailable; QGC video disabled. "
                "Install python3-gi and gstreamer plugins."
            )
            return
        Gst.init(None)
        desc = (
            f"appsrc name=src is-live=true block=true format=time "
            f"max-bytes=10000000 max-buffers=4 leaky-type=downstream "
            f"caps=video/x-raw,format=BGR,width={self.width},height={self.height},framerate={self.fps}/1 "
            f"! videoconvert ! video/x-raw,format=I420 "
            f"! x264enc tune=zerolatency speed-preset=ultrafast bitrate={self.bitrate_kbps} key-int-max=15 "
            f"! rtph264pay config-interval=1 pt=96 "
            f"! udpsink host={self.qgc_host} port={self.qgc_port} sync=false"
        )
        try:
            self.pipeline = Gst.parse_launch(desc)
            self.appsrc = self.pipeline.get_by_name("src")
            if self.appsrc is None:
                raise RuntimeError("appsrc missing")
            self.pipeline.set_state(Gst.State.PLAYING)
            bus = self.pipeline.get_bus()
            bus.add_signal_watch()
            bus.connect("message::error", self._on_gst_error)
            bus.connect("message::warning", self._on_gst_warning)
            self.get_logger().info(
                f"QGC H.264/RTP stream -> {self.qgc_host}:{self.qgc_port} "
                f"({self.width}x{self.height}@{self.fps})"
            )
        except Exception as exc:
            self.get_logger().error(f"GStreamer pipeline failed: {exc}")
            self.pipeline = None
            self.appsrc = None

    def _on_gst_error(self, bus, message):
        err, debug = message.parse_error()
        self.get_logger().error(f"GStreamer error: {err} ({debug})")

    def _on_gst_warning(self, bus, message):
        warn, debug = message.parse_warning()
        self.get_logger().warn(f"GStreamer warning: {warn} ({debug})")

    def _push_gst(self, frame: np.ndarray) -> None:
        if self.appsrc is None:
            return
        try:
            data = np.ascontiguousarray(frame).tobytes()
            # Copy into a Gst-owned buffer.  Gst.Buffer.new_wrapped() can keep
            # a pointer to the Python bytes object after it is freed, which
            # produced torn/corrupted H.264 frames on some GStreamer builds.
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            buf.pts = self._gst_pts
            buf.duration = Gst.util_uint64_scale_int(1, Gst.SECOND, self.fps)
            self._gst_pts += buf.duration
            ret = self.appsrc.emit("push-buffer", buf)
            self._push_count = getattr(self, "_push_count", 0) + 1
            if self._push_count in (1, 30, 60) or self._push_count % 300 == 0:
                self.get_logger().info(
                    f"gst push #{self._push_count} rc={ret} bytes={len(data)}"
                )
            if ret != Gst.FlowReturn.OK:
                self.get_logger().warn(
                    f"GStreamer push returned {ret}"
                )
        except Exception as exc:
            self.get_logger().warn(f"GStreamer push failed: {exc}")

    def destroy_node(self):
        if self.pipeline is not None:
            try:
                self.pipeline.set_state(Gst.State.NULL)
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisionVideoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
