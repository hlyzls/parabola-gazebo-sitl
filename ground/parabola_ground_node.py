#!/usr/bin/env python3
"""Ground-side telemetry bridge for the PARABOLA fixed-wing demo.

Subscribes to the ROS 2 ArUco status topic, reads PX4 MAVLink telemetry from
the SITL onboard link, projects the detected target pixel onto the ground,
computes the current ballistic parabola / impact point, and writes a small
JSON snapshot that the MATLAB ground station polls in real time.
"""

from __future__ import annotations

import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

try:
    from pymavlink import mavutil
except Exception:  # pragma: no cover
    mavutil = None


G = 9.80665
IMAGE_W = 1280.0
IMAGE_H = 720.0
DOWN_HFOV = 0.6981317  # matches px4_assets/models/rc_cessna_dual_cam/model.sdf


class GroundTelemetry(Node):
    def __init__(self) -> None:
        super().__init__("parabola_ground_telemetry")

        self.declare_parameter("status_topic", "/parabola/target/status")
        self.declare_parameter("mavlink_url", "udpin:0.0.0.0:14540")
        self.declare_parameter("json_path", "/mnt/d/parabola/gazebo_sitl_ros2/ground/telemetry.json")
        self.declare_parameter("target_n", 0.0)
        self.declare_parameter("target_e", 0.0)
        self.declare_parameter("rate_hz", 10.0)

        self.status_topic = str(self.get_parameter("status_topic").value)
        self.mavlink_url = str(self.get_parameter("mavlink_url").value)
        self.json_path = str(self.get_parameter("json_path").value)
        self.known_target_n = float(self.get_parameter("target_n").value)
        self.known_target_e = float(self.get_parameter("target_e").value)
        rate = max(2.0, float(self.get_parameter("rate_hz").value))

        self.detection: dict = {}
        self.last_detection_time = 0.0
        self.n = 0.0
        self.e = 0.0
        self.alt = 0.0
        self.vn = 0.0
        self.ve = 0.0
        self.yaw = 0.0
        self.groundspeed = 0.0
        self.airborne = False
        self.last_target_n = self.known_target_n
        self.last_target_e = self.known_target_e

        self.create_subscription(
            String, self.status_topic, self._status_cb, qos_profile_sensor_data
        )

        self.mav = None
        if mavutil is not None:
            try:
                self.mav = mavutil.mavlink_connection(self.mavlink_url, source_system=250)
                self.get_logger().info(f"MAVLink telemetry: {self.mavlink_url}")
            except Exception as exc:
                self.get_logger().warn(f"MAVLink open failed: {exc}")

        os.makedirs(os.path.dirname(self.json_path), exist_ok=True)
        self.create_timer(1.0 / rate, self._tick)
        self._last_log = 0.0

    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if data.get("detected"):
                self.detection = data
                self.last_detection_time = time.time()
        except Exception:
            pass

    def _read_mavlink(self) -> None:
        if self.mav is None:
            return
        for _ in range(200):
            msg = self.mav.recv_match(
                type=["LOCAL_POSITION_NED", "ATTITUDE", "VFR_HUD"], blocking=False
            )
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "LOCAL_POSITION_NED":
                self.n = float(msg.x)
                self.e = float(msg.y)
                self.alt = max(0.0, -float(msg.z))
                self.vn = float(msg.vx)
                self.ve = float(msg.vy)
            elif kind == "ATTITUDE":
                self.yaw = float(msg.yaw)
            elif kind == "VFR_HUD":
                self.groundspeed = max(0.0, float(msg.groundspeed))
        # MAVLink LOCAL_POSITION_NED is NED, so x=north, y=east.
        if self.groundspeed < 0.1:
            self.groundspeed = math.hypot(self.vn, self.ve)

    def _project_target(self) -> tuple[float, float, bool]:
        detected = bool(self.detection) and (time.time() - self.last_detection_time) < 2.0
        if not detected:
            return self.last_target_n, self.last_target_e, False

        u = float(self.detection.get("pixel_u", IMAGE_W / 2.0))
        v = float(self.detection.get("pixel_v", IMAGE_H / 2.0))
        h = max(self.alt, 0.1)

        fx = (IMAGE_W / 2.0) / math.tan(DOWN_HFOV / 2.0)
        vfov = 2.0 * math.atan(math.tan(DOWN_HFOV / 2.0) * IMAGE_H / IMAGE_W)
        fy = (IMAGE_H / 2.0) / math.tan(vfov / 2.0)

        ax = math.atan((u - IMAGE_W / 2.0) / fx)
        ay = math.atan((v - IMAGE_H / 2.0) / fy)
        forward = h * math.tan(ay)
        right = h * math.tan(ax)

        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        dn = forward * cy - right * sy
        de = forward * sy + right * cy
        self.last_target_n = self.n + dn
        self.last_target_e = self.e + de
        return self.last_target_n, self.last_target_e, True

    def _tick(self) -> None:
        self._read_mavlink()
        target_n, target_e, detected = self._project_target()

        speed = max(self.groundspeed, 0.0)
        h = max(self.alt, 0.1)
        t_fall = math.sqrt(2.0 * h / G)
        reach = speed * t_fall
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)

        impact_n = self.n + reach * cy
        impact_e = self.e + reach * sy
        miss = math.hypot(impact_n - target_n, impact_e - target_e)

        release_n = target_n - reach * cy
        release_e = target_e - reach * sy
        # Positive means the aircraft still has this much distance to the
        # ideal release point along its ground track.
        release_ahead = (release_n - self.n) * cy + (release_e - self.e) * sy
        target_range = math.hypot(target_n - self.n, target_e - self.e)
        target_bearing = math.degrees(
            math.atan2(target_e - self.e, target_n - self.n)
        ) % 360.0

        snapshot = {
            "stamp": time.time(),
            "aircraft": {
                "north_m": self.n,
                "east_m": self.e,
                "alt_m": h,
                "speed_mps": speed,
                "yaw_rad": self.yaw,
                "heading_deg": (math.degrees(self.yaw) + 360.0) % 360.0,
                "airborne": h > 3.0,
            },
            "target": {
                "detected": detected,
                "known_north_m": self.known_target_n,
                "known_east_m": self.known_target_e,
                "projected_north_m": target_n,
                "projected_east_m": target_e,
                "range_m": target_range,
                "bearing_deg": target_bearing,
                "pixel_u": self.detection.get("pixel_u"),
                "pixel_v": self.detection.get("pixel_v"),
                "pixel_size_px": self.detection.get("pixel_size_px"),
            },
            "ballistic": {
                "g": G,
                "t_fall_s": t_fall,
                "reach_m": reach,
                "impact_north_m": impact_n,
                "impact_east_m": impact_e,
                "miss_m": miss,
                "release_north_m": release_n,
                "release_east_m": release_e,
                "release_ahead_m": release_ahead,
            },
            "video": {
                "qgc_port": int(self.detection.get("qgc_port", 5602) or 5602),
                "fps": float(self.detection.get("fps", 0.0) or 0.0),
            },
        }

        tmp = self.json_path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(snapshot, fh, ensure_ascii=False, indent=2)
            os.replace(tmp, self.json_path)
        except Exception as exc:
            self.get_logger().warn(f"JSON write failed: {exc}")

        now = time.time()
        if now - self._last_log > 2.0:
            self._last_log = now
            self.get_logger().info(
                f"alt={h:5.1f}m speed={speed:5.1f}m/s target={'YES' if detected else 'no'} "
                f"range={target_range:5.1f}m miss={miss:5.1f}m release_ahead={release_ahead:5.1f}m"
            )


def main() -> None:
    rclpy.init()
    node = GroundTelemetry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
