#!/usr/bin/env python3
"""PARABOLA autonomous strike mission director (Gazebo + ROS 2 + MAVLink).

What it does
------------
* Takes off from the open-field runway (velocity-controlled Cessna).
* Flies the rough five-leg route until the downward camera reports the ArUco
  target (``/parabola/target/status`` from vision_video_node).
* Converts the pixel detection to a ground coordinate using the timestamped
  aircraft pose (full 3-D ray / ground-plane intersection).
* Plans the shortest Dubins route to a final attack line that releases a single
  belly payload at the computed ballistic release point.
* Releases the payload, integrates its free-fall parabola (gravity + inherited
  release velocity), stops it at ground contact and records the impact error.
* Switches to RTL, follows a Dubins route back to the start point and holds.

The document also publishes MAVLink telemetry/mode to QGroundControl and writes
``ground/telemetry.json`` for the MATLAB monitor.

Usage (ROS 2 + Gazebo already running):
    python3 ground/parabola_mission.py
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node as RosNode
from std_msgs.msg import String

from gz.transport13 import Node as GzNode
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.boolean_pb2 import Boolean

from pymavlink import mavutil

# --------------------------------------------------------------------------- geometry
G = 9.80665
WORLD = "parabola_open_field"
AC = "rc_cessna_dual_cam_0"
PAYLOAD = "parabola_payload"

HOME_LAT = 37.4121731
HOME_LON = -121.9988790
HOME_ELEV = 38.0
TARGET_N = 60.0
TARGET_E = 120.0
TARGET_Z = 0.02

# Base_link frame: payload centre is slightly behind and below the belly.
BOMB_OFFSET = (-0.16, 0.0, -0.13)
PAYLOAD_RADIUS = 0.05
ALT_CRUISE = 30.0
TAKEOFF_BASE_Z = 0.24
CRUISE_SPEED = 20.0
CLIMB_RATE = 4.5
TURN_RADIUS = 45.0
MAX_YAW_RATE = 0.60
YAW_GAIN = 2.6
ALT_GAIN = 1.8
FINAL_LENGTH = 120.0
FINAL_TRACK_GAIN = 1.4
# Target acquisition quality control (avoid a 2-3 frame lock on the footprint edge).
ACQUIRE_SPEED = 12.0
TARGET_MIN_SAMPLES = 5
TARGET_MIN_TIME = 0.40
TARGET_OUTLIER_RADIUS = 0.75
# Terminal RTL: follow the Dubins route, then slow down and home in on (0,0).
RTL_APPROACH_RADIUS = 35.0
RTL_HOME_RADIUS = 1.5

# Camera model (matches rc_cessna_dual_cam down camera: 1280x720, HFOV 40 deg).
IMG_W = 1280.0
IMG_H = 720.0
CX = IMG_W / 2.0
CY = IMG_H / 2.0
HFOV = 0.6981317
FX = (IMG_W / 2.0) / math.tan(HFOV / 2.0)
FY = FX
CAM_OFFSET = (0.03, 0.0, -0.12)

# Obstacles that are tall enough to matter at 30 m: (north, east, radius).
HILLS = [(250.0, 160.0, 28.0), (120.0, 280.0, 35.0), (160.0, -120.0, 30.0), (-90.0, 220.0, 32.0)]

# Rough manually-drawn circuit before target detection (north, east).
ROUGH_WAYPOINTS = [
    (150.0, 0.0),
    (150.0, 120.0),
    (60.0, 120.0),
    (0.0, 120.0),
    (0.0, 300.0),
    (0.0, 0.0),
]


# --------------------------------------------------------------------------- quaternion / angle
def qrot(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    ix = w * vx + y * vz - z * vy
    iy = w * vy + z * vx - x * vz
    iz = w * vz + x * vy - y * vx
    iw = -x * vx - y * vy - z * vz
    return (
        ix * w + iw * -x + iy * -z - iz * -y,
        iy * w + iw * -y + iz * -x - ix * -z,
        iz * w + iw * -z + ix * -y - iy * -x,
    )


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def qconj(q):
    return (-q[0], -q[1], -q[2], q[3])


def yaw_from_quat(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def latlon(north_m, east_m):
    lat = HOME_LAT + north_m / 111320.0
    lon = HOME_LON + east_m / (111320.0 * max(0.2, math.cos(math.radians(HOME_LAT))))
    return lat, lon


# --------------------------------------------------------------------------- Dubins
def _mod2pi(theta):
    return theta % (2.0 * math.pi)


def _trig(alpha, beta):
    return math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta), math.cos(alpha - beta)


def _LSL(alpha, beta, d):
    sa, sb, ca, cb, cab = _trig(alpha, beta)
    p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb)
    if p2 < 0:
        return None
    tmp = math.atan2(cb - ca, d + sa - sb)
    return _mod2pi(-alpha + tmp), math.sqrt(p2), _mod2pi(beta - tmp), ["L", "S", "L"]


def _RSR(alpha, beta, d):
    sa, sb, ca, cb, cab = _trig(alpha, beta)
    p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa)
    if p2 < 0:
        return None
    tmp = math.atan2(ca - cb, d - sa + sb)
    return _mod2pi(alpha - tmp), math.sqrt(p2), _mod2pi(-beta + tmp), ["R", "S", "R"]


def _LSR(alpha, beta, d):
    sa, sb, ca, cb, cab = _trig(alpha, beta)
    p2 = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb)
    if p2 < 0:
        return None
    p = math.sqrt(p2)
    tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
    return _mod2pi(-alpha + tmp), p, _mod2pi(-_mod2pi(beta) + tmp), ["L", "S", "R"]


def _RSL(alpha, beta, d):
    sa, sb, ca, cb, cab = _trig(alpha, beta)
    p2 = d * d - 2.0 + 2.0 * cab - 2.0 * d * (sa + sb)
    if p2 < 0:
        return None
    p = math.sqrt(p2)
    tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
    return _mod2pi(alpha - tmp), p, _mod2pi(beta - tmp), ["R", "S", "L"]


def _RLR(alpha, beta, d):
    sa, sb, ca, cb, cab = _trig(alpha, beta)
    tmp = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0
    if abs(tmp) > 1.0:
        return None
    p = _mod2pi(2.0 * math.pi - math.acos(tmp))
    d1 = _mod2pi(alpha - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
    d3 = _mod2pi(alpha - beta - d1 + p)
    return d1, p, d3, ["R", "L", "R"]


def _LRL(alpha, beta, d):
    sa, sb, ca, cb, cab = _trig(alpha, beta)
    tmp = (6.0 - d * d + 2.0 * cab + 2.0 * d * (-sa + sb)) / 8.0
    if abs(tmp) > 1.0:
        return None
    p = _mod2pi(2.0 * math.pi - math.acos(tmp))
    d1 = _mod2pi(-alpha - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
    d3 = _mod2pi(_mod2pi(beta) - alpha - d1 + _mod2pi(p))
    return d1, p, d3, ["L", "R", "L"]


_PLANNERS = (_LSL, _RSR, _LSR, _RSL, _RLR, _LRL)


def _interp_seg(length, mode, curv, ox, oy, oyaw):
    if mode == "S":
        return ox + length / curv * math.cos(oyaw), oy + length / curv * math.sin(oyaw), oyaw
    ldx = math.sin(length) / curv
    ldy = (1.0 - math.cos(length)) / curv if mode == "L" else -(1.0 - math.cos(length)) / curv
    gdx = math.cos(oyaw) * ldx - math.sin(oyaw) * ldy
    gdy = math.sin(oyaw) * ldx + math.cos(oyaw) * ldy
    nyaw = oyaw + length if mode == "L" else oyaw - length
    return ox + gdx, oy + gdy, nyaw


def plan_dubins(sx, sy, syaw, gx, gy, gyaw, radius=TURN_RADIUS, step=1.0):
    """Shortest Dubins path, sampled about every ``step`` metres."""
    curv = 1.0 / radius
    dx, dy = gx - sx, gy - sy
    c, s = math.cos(syaw), math.sin(syaw)
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    lyaw = gyaw - syaw
    d = math.hypot(lx, ly) * curv
    theta = _mod2pi(math.atan2(ly, lx))
    alpha = _mod2pi(-theta)
    beta = _mod2pi(lyaw - theta)
    best = None
    for planner in _PLANNERS:
        res = planner(alpha, beta, d)
        if res is None:
            continue
        d1, d2, d3, modes = res
        cost = abs(d1) + abs(d2) + abs(d3)
        if best is None or cost < best[4]:
            best = (d1, d2, d3, modes, cost)
    if best is None:
        return None
    lengths, modes = best[:3], best[3]
    # sample local course
    px, py, pyaw = 0.0, 0.0, 0.0
    xs, ys, yaws = [0.0], [0.0], [0.0]
    for mode, length in zip(modes, lengths):
        if length <= 1e-9:
            continue
        sx0, sy0, syaw0 = px, py, pyaw
        cur = step * curv
        while cur < length:
            nx, ny, nyaw = _interp_seg(cur, mode, curv, sx0, sy0, syaw0)
            xs.append(nx)
            ys.append(ny)
            yaws.append(nyaw)
            cur += step * curv
        px, py, pyaw = _interp_seg(length, mode, curv, sx0, sy0, syaw0)
        xs.append(px)
        ys.append(py)
        yaws.append(pyaw)
    cw, sw = math.cos(syaw), math.sin(syaw)
    wx = [sx + x * cw - y * sw for x, y in zip(xs, ys)]
    wy = [sy + x * sw + y * cw for x, y in zip(xs, ys)]
    wyaw = [wrap_pi(a + syaw) for a in yaws]
    total = sum(lengths) / curv
    return wx, wy, wyaw, total, "".join(modes)


# --------------------------------------------------------------------------- mission node
class ParabolaMission(RosNode):
    def __init__(self, json_path: str, qgc_host: str = "127.0.0.1"):
        super().__init__("parabola_mission")
        self.json_path = json_path
        self.qgc_host = qgc_host
        self.declare_parameter("status_topic", "/parabola/target/status")
        self.status_topic = str(self.get_parameter("status_topic").value)

        self.lock = threading.RLock()
        self.hist = []  # (sim_time, base_pos, base_quat)
        self.ac_model = None
        # base_link is 0.246 m above the model frame origin (verified from Pose_V).
        self.base_local = (0.0, 0.0, 0.246, 0.0, 0.0, 0.0, 1.0)
        self.payload = None
        self.payload_stamp = 0.0
        self.sim_time = 0.0
        self.last_det_sim = -1e9
        self.last_status_wall = 0.0
        self.latest_det = {}
        self.det_queue = []

        self.phase = "INIT"
        self.phase_t0 = 0.0
        self.mode_name = "Hold"
        self.takeoff_t0 = 0.0
        self.rough_idx = 0
        self.acquire_t0 = 0.0
        self.acquire_heading = 0.0
        self.target_samples = []
        self.target_est = None
        self.target_err_true = None
        self.target_spread = None
        self.target_samples_used = 0
        self.strike_plan = None
        self.path = None
        self.path_idx = 0
        self.final_psi = 0.0
        self.final_cross_track = None
        self.release_pos = None
        self.release_vel = None
        self.release_t_sim = 0.0
        self.fall_time = 0.0
        self.release_target = None
        self.release_snap = 0.0
        self.release_track_err = 0.0
        self.release_track_err_xyz = None
        self.release_payload_pos = None
        self._fall_prev = None
        self.actual_fall_time = None
        self.impact_pos = None
        self.impact_z_raw = None
        self.miss_est = None
        self.miss_true = None
        self.impact_sim = None
        self.rtl_path = None
        self.rtl_idx = 0
        self.last_json = 0.0
        self.last_log = 0.0
        self.last_heartbeat = 0.0
        self.last_pos_msg = 0.0
        self.last_att_msg = 0.0
        self.last_status_msg = 0.0
        self.t0_wall = time.time()
        self.extra_initialized = False
        self.release_events = []

        # ROS detection subscription
        self.create_subscription(String, self.status_topic, self._status_cb, 10)

        # Gazebo transport
        self.gz = GzNode()
        self.gz.subscribe(Pose, f"/model/{AC}/pose", self._ac_cb)
        self.gz.subscribe(Pose, f"/model/{PAYLOAD}/pose", self._payload_cb)
        self.ac_vel_pub = self.gz.advertise(f"/model/{AC}/cmd_vel", Twist)
        self.payload_vel_pub = self.gz.advertise(f"/model/{PAYLOAD}/cmd_vel", Twist)
        self._cmd = (0.0, 0.0, 0.0, 0.0)
        self._payload_cmd = (0.0, 0.0, 0.0, 0.0)

        # MAVLink telemetry to QGC.  QGC listens for vehicle telemetry on
        # UDP 14550, so this side must be a udpout link (a udpin link would
        # only answer after the GCS has sent something to our port first).
        self.mav = mavutil.mavlink_connection(
            f"udpout:{qgc_host}:14550", source_system=1, source_component=1
        )
        self.mav.destination_addr = (qgc_host, 14550)
        self.mission_items = self._build_rough_mission()

        self.get_logger().info("PARABOLA mission director ready")

    # ------------------------------------------------------------------ callbacks
    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self.lock:
            self.last_status_wall = time.time()
            self.latest_det = data
            if data.get("detected"):
                t = data.get("image_stamp")
                if t is not None:
                    self.last_det_sim = max(self.last_det_sim, float(t))
                self.det_queue.append(dict(data))
                if len(self.det_queue) > 300:
                    del self.det_queue[:100]

    def _ac_cb(self, msg: Pose) -> None:
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
        model = (
            msg.position.x, msg.position.y, msg.position.z,
            msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w,
        )
        off = qrot(model[3:], self.base_local[:3])
        pb = (model[0] + off[0], model[1] + off[1], model[2] + off[2])
        qb = qmul(model[3:], self.base_local[3:])
        with self.lock:
            self.ac_model = model
            self.sim_time = stamp
            if not self.hist or stamp >= self.hist[-1][0]:
                self.hist.append((stamp, pb, qb))
                if len(self.hist) > 12000:
                    del self.hist[:4000]
            else:
                # Keep sorted if a callback arrives slightly out of order.
                idx = bisect.bisect_left([h[0] for h in self.hist], stamp)
                self.hist.insert(idx, (stamp, pb, qb))

    def _payload_cb(self, msg: Pose) -> None:
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
        with self.lock:
            self.payload_stamp = stamp
            self.payload = (
                msg.position.x, msg.position.y, msg.position.z,
                msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w,
            )

    # ------------------------------------------------------------------ state helpers
    def _base_now(self):
        with self.lock:
            if not self.hist:
                return None
            return self.hist[-1][1], self.hist[-1][2]

    def _pose_at(self, t):
        with self.lock:
            hist = list(self.hist)
        if not hist:
            return None
        if t <= hist[0][0]:
            return hist[0][1], hist[0][2]
        if t >= hist[-1][0]:
            return hist[-1][1], hist[-1][2]
        # binary search
        lo, hi = 0, len(hist) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if hist[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = hist[lo], hist[hi]
        f = (t - a[0]) / max(1e-9, b[0] - a[0])
        p = tuple(a[1][k] * (1 - f) + b[1][k] * f for k in range(3))
        q = tuple(a[2][k] * (1 - f) + b[2][k] * f for k in range(4))
        n = math.sqrt(sum(v * v for v in q)) or 1.0
        q = tuple(v / n for v in q)
        return p, q

    def _bomb_center(self, pb, qb):
        o = qrot(qb, BOMB_OFFSET)
        return (pb[0] + o[0], pb[1] + o[1], pb[2] + o[2])

    def _set_pose(self, name, pos, quat=(0.0, 0.0, 0.0, 1.0)):
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = float(pos[0]), float(pos[1]), float(pos[2])
        (
            req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w,
        ) = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
        try:
            ok, _ = self.gz.request(
                f"/world/{WORLD}/set_pose", req, Pose, Boolean, 1000
            )
            return bool(ok)
        except Exception as exc:
            self.get_logger().warn(f"set_pose {name} failed: {exc}")
            return False

    def _current_aircraft_yaw(self):
        with self.lock:
            if self.hist:
                return yaw_from_quat(self.hist[-1][2])
        return 0.0

    def _current_payload_yaw(self):
        with self.lock:
            pp = self.payload
        if pp is not None:
            return yaw_from_quat(pp[3:])
        return self._current_aircraft_yaw()

    def _publish_vel(self, vx, vy, vz, wz=0.0):
        """Publish a WORLD-frame velocity; Gazebo VelocityControl expects body frame."""
        vx, vy, vz, wz = float(vx), float(vy), float(vz), float(wz)
        self._cmd = (vx, vy, vz, wz)
        yaw = self._current_aircraft_yaw()
        c, s = math.cos(yaw), math.sin(yaw)
        tw = Twist()
        tw.linear.x = c * vx + s * vy       # body forward
        tw.linear.y = -s * vx + c * vy      # body left
        tw.linear.z = vz
        tw.angular.z = wz
        self.ac_vel_pub.publish(tw)

    def _publish_payload_vel(self, vx, vy, vz, wz=0.0):
        """Publish a WORLD-frame payload velocity (converted to payload body frame)."""
        vx, vy, vz, wz = float(vx), float(vy), float(vz), float(wz)
        self._payload_cmd = (vx, vy, vz, wz)
        yaw = self._current_payload_yaw()
        c, s = math.cos(yaw), math.sin(yaw)
        tw = Twist()
        tw.linear.x = c * vx + s * vy
        tw.linear.y = -s * vx + c * vy
        tw.linear.z = vz
        tw.angular.z = wz
        self.payload_vel_pub.publish(tw)

    @staticmethod
    def _yaw_quat(yaw):
        return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

    def _velocity_est(self, window=0.08):
        """Aircraft ground velocity from the pose history (honest, not the command)."""
        with self.lock:
            hist = self.hist
            if len(hist) < 2:
                return 0.0, 0.0
            t1, p1, _ = hist[-1]
            idx = len(hist) - 2
            while idx > 0 and t1 - hist[idx][0] < window:
                idx -= 1
            t0, p0, _ = hist[idx]
        dt = t1 - t0
        if dt < 1e-3:
            return 0.0, 0.0
        return (p1[0] - p0[0]) / dt, (p1[1] - p0[1]) / dt

    def _payload_now(self):
        """Payload pose extrapolated from its last callback to the current sim time."""
        with self.lock:
            pp = self.payload
            ps = self.payload_stamp
            cmd = self._payload_cmd
        if pp is None:
            return None
        dt = clamp(self.sim_time - ps, 0.0, 0.05)
        return (
            pp[0] + cmd[0] * dt,
            pp[1] + cmd[1] * dt,
            pp[2] + cmd[2] * dt,
            pp[3], pp[4], pp[5], pp[6],
        )

    def _plane_pose(self, pb, qb):
        yaw = yaw_from_quat(qb)
        return pb, qb, yaw

    # ------------------------------------------------------------------ target estimation
    def _estimate_from_detection(self, det):
        t = det.get("image_stamp")
        if t is None:
            return None
        pose = self._pose_at(float(t))
        if pose is None:
            return None
        pb, qb = pose
        cam_off = qrot(qb, CAM_OFFSET)
        cam = (pb[0] + cam_off[0], pb[1] + cam_off[1], pb[2] + cam_off[2])
        u = float(det.get("pixel_u", CX))
        v = float(det.get("pixel_v", CY))
        dir_base = ((CY - v) / FY, (CX - u) / FX, -1.0)
        n = math.sqrt(sum(c * c for c in dir_base))
        dir_world = qrot(qb, tuple(c / n for c in dir_base))
        if abs(dir_world[2]) < 1e-6:
            return None
        scale = (TARGET_Z - cam[2]) / dir_world[2]
        if scale <= 0:
            return None
        return (cam[0] + scale * dir_world[0], cam[1] + scale * dir_world[1])

    # ------------------------------------------------------------------ planning
    def _segment_clear(self, x0, y0, x1, y1):
        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(2, int(dist / 5.0))
        for i in range(steps + 1):
            f = i / steps
            x = x0 + (x1 - x0) * f
            y = y0 + (y1 - y0) * f
            for hx, hy, hr in HILLS:
                if math.hypot(x - hx, y - hy) < hr + 12.0:
                    return False
        return True

    def _plan_strike(self, pxy, yaw, target):
        h_bomb = ALT_CRUISE + BOMB_OFFSET[2]
        t_fall = math.sqrt(2.0 * max(h_bomb - PAYLOAD_RADIUS, 0.1) / G)
        reach = CRUISE_SPEED * t_fall
        best = None
        for deg in range(0, 360, 5):
            psi = math.radians(deg)
            ux, uy = math.cos(psi), math.sin(psi)
            rpt = (target[0] - reach * ux, target[1] - reach * uy)
            ip = (rpt[0] - FINAL_LENGTH * ux, rpt[1] - FINAL_LENGTH * uy)
            # Final leg clearance vs tall hills (sample IP -> target).
            if not self._segment_clear(ip[0], ip[1], target[0], target[1]):
                continue
            res = plan_dubins(pxy[0], pxy[1], yaw, ip[0], ip[1], psi, TURN_RADIUS, step=2.0)
            if res is None:
                continue
            xs, ys, yaws, length, mode = res
            # Coarse clearance for the Dubins path as well.
            clear = True
            for i in range(0, len(xs), 4):
                for hx, hy, hr in HILLS:
                    if math.hypot(xs[i] - hx, ys[i] - hy) < hr + 12.0:
                        clear = False
                        break
                if not clear:
                    break
            if not clear:
                continue
            cost = length + FINAL_LENGTH
            if best is None or cost < best["cost"]:
                best = dict(
                    psi=psi, deg=deg, u=(ux, uy), rpt=rpt, ip=ip,
                    xs=xs, ys=ys, yaws=yaws, length=length, mode=mode,
                    cost=cost, t_fall=t_fall, reach=reach,
                )
        return best

    def _plan_rtl(self, pxy, yaw):
        res = plan_dubins(pxy[0], pxy[1], yaw, 0.0, 0.0, 0.0, TURN_RADIUS, step=2.0)
        if res is None:
            return None
        xs, ys, yaws, length, mode = res
        return dict(xs=xs, ys=ys, yaws=yaws, length=length, mode=mode)

    # ------------------------------------------------------------------ MAVLink
    def _build_rough_mission(self):
        pts = [(0.0, 0.0, 30.0, 22)] + [(n, e, 30.0, 16) for n, e in ROUGH_WAYPOINTS]
        items = []
        for n, e, alt, cmd in pts:
            lat, lon = latlon(n, e)
            items.append(
                dict(
                    frame=6, command=cmd, current=1 if cmd == 22 else 0,
                    autocontinue=1, p1=10.0 if cmd == 22 else 0.0, p2=0.0, p3=0.0, p4=0.0,
                    lat=int(round(lat * 1e7)), lon=int(round(lon * 1e7)), alt=float(alt),
                )
            )
        return items

    def _custom_mode(self):
        if self.phase in ("INIT", "TAKEOFF"):
            return (4 << 16) | 2  # AUTO.TAKEOFF
        if self.phase == "RTL":
            return (4 << 16) | 5  # AUTO.RTL
        if self.phase in ("COMPLETE",):
            return (4 << 16) | 3  # AUTO.LOITER/Hold
        return (4 << 16) | 4      # AUTO.MISSION

    def _mode_label(self):
        if self.phase in ("INIT", "TAKEOFF"):
            return "Takeoff"
        if self.phase == "RTL":
            return "RTL"
        if self.phase == "COMPLETE":
            return "Hold"
        return "Mission"

    def _handle_mavlink(self, now, pb, qb, yaw, speed, vz):
        # Receive GCS requests without blocking.
        try:
            while True:
                msg = self.mav.recv_match(blocking=False)
                if msg is None:
                    break
                kind = msg.get_type()
                if kind == "MISSION_REQUEST_LIST":
                    # Report an empty mission / geofence / rally list for every
                    # MAV_MISSION_TYPE.  This keeps QGC's map free of the orange
                    # mission-route and GeoFence overlays during the live demo.
                    mtype = int(getattr(msg, "mission_type", 0))
                    self.mav.mav.mission_count_send(1, 1, 0, mtype)
                elif kind in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
                    # No items stored on the simulated vehicle (count is 0).
                    pass
        except Exception:
            pass
        if now - self.last_heartbeat > 0.5:
            self.last_heartbeat = now
            base_mode = (
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
            self.mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_FIXED_WING,
                mavutil.mavlink.MAV_AUTOPILOT_PX4,
                base_mode, self._custom_mode(), mavutil.mavlink.MAV_STATE_ACTIVE,
            )
        if pb is None:
            return
        t_ms = int((time.time() - self.t0_wall) * 1000)
        lat, lon = latlon(pb[0], pb[1])
        alt_msl = HOME_ELEV + pb[2]
        vn = speed * math.cos(yaw)
        ve = speed * math.sin(yaw)
        if now - self.last_pos_msg > 0.1:
            self.last_pos_msg = now
            self.mav.mav.global_position_int_send(
                t_ms, int(lat * 1e7), int(lon * 1e7), int(alt_msl * 1000),
                int(pb[2] * 1000), int(vn * 100), int(ve * 100), int(-vz * 100),
                int(math.degrees(yaw) % 360.0 * 100),
            )
            self.mav.mav.vfr_hud_send(
                float(speed), float(speed), int(math.degrees(yaw) % 360.0), 55,
                float(alt_msl), float(vz),
            )
        if now - self.last_att_msg > 0.1:
            self.last_att_msg = now
            self.mav.mav.attitude_send(t_ms, 0.0, 0.0, float(yaw), 0.0, 0.0, 0.0)
        if now - self.last_status_msg > 1.0:
            self.last_status_msg = now
            self.mav.mav.sys_status_send(0, 0, 0, 0, 12000, 5000, 85, 0, 0, 0, 0, 0, 0)

    # ------------------------------------------------------------------ telemetry
    def _write_json(self, pb, qb, yaw, speed, vz):
        if pb is None:
            return
        now = time.time()
        if now - self.last_json < 0.1:
            return
        self.last_json = now
        # Ballistic preview from current attitude/altitude.
        bp = self._bomb_center(pb, qb)
        t_fall = math.sqrt(2.0 * max(bp[2] - PAYLOAD_RADIUS, 0.05) / G)
        vx, vy = speed * math.cos(yaw), speed * math.sin(yaw)
        impact = (bp[0] + vx * t_fall, bp[1] + vy * t_fall)
        target = self.target_est if self.target_est is not None else (TARGET_N, TARGET_E)
        miss = math.hypot(impact[0] - target[0], impact[1] - target[1])
        rel_n = target[0] - bp[0]
        rel_e = target[1] - bp[1]
        target_range = math.hypot(rel_n, rel_e)
        bearing = math.degrees(math.atan2(rel_e, rel_n)) % 360.0
        release_point = (target[0] - vx * t_fall, target[1] - vy * t_fall)
        release_ahead = (release_point[0] - bp[0]) * math.cos(yaw) + (release_point[1] - bp[1]) * math.sin(yaw)
        with self.lock:
            det = dict(self.latest_det)
            payload = self.payload
        det_active = bool(det.get("detected")) and (self.sim_time - self.last_det_sim) < 0.6
        payload_obj = None
        if payload is not None:
            payload_obj = {
                "north_m": payload[0], "east_m": payload[1], "alt_m": payload[2],
                "released": self.phase in ("FALL", "RTL", "COMPLETE") or self.impact_pos is not None,
                "impact_north_m": None if self.impact_pos is None else self.impact_pos[0],
                "impact_east_m": None if self.impact_pos is None else self.impact_pos[1],
                "miss_m": self.miss_est,
                "miss_true_m": self.miss_true,
            }
        mission = {
            "phase": self.phase,
            "mode": self.mode_name,
            "target_est_north_m": None if self.target_est is None else self.target_est[0],
            "target_est_east_m": None if self.target_est is None else self.target_est[1],
            "target_est_error_m": self.target_err_true,
            "target_estimate_spread_m": self.target_spread,
            "acquire_samples": len(self.target_samples),
            "acquire_samples_used": self.target_samples_used,
            "planned_mode": None if self.strike_plan is None else self.strike_plan["mode"],
            "planned_heading_deg": None if self.strike_plan is None else self.strike_plan["deg"],
            "planned_length_m": None if self.strike_plan is None else self.strike_plan["length"] + FINAL_LENGTH,
            "planned_ip_north_m": None if self.strike_plan is None else self.strike_plan["ip"][0],
            "planned_ip_east_m": None if self.strike_plan is None else self.strike_plan["ip"][1],
            "planned_release_north_m": None if self.strike_plan is None else self.strike_plan["rpt"][0],
            "planned_release_east_m": None if self.strike_plan is None else self.strike_plan["rpt"][1],
            "final_cross_track_m": self.final_cross_track,
            "planned_route": [] if self.strike_plan is None else [
                [round(self.strike_plan["xs"][i], 2), round(self.strike_plan["ys"][i], 2)]
                for i in range(0, len(self.strike_plan["xs"]), 8)
            ],
            "release_north_m": None if self.release_pos is None else self.release_pos[0],
            "release_east_m": None if self.release_pos is None else self.release_pos[1],
            "release_alt_m": None if self.release_pos is None else self.release_pos[2],
            "release_vel_north_mps": None if self.release_vel is None else self.release_vel[0],
            "release_vel_east_mps": None if self.release_vel is None else self.release_vel[1],
            "release_snap_m": self.release_snap,
            "release_track_err_m": self.release_track_err,
            "release_track_err_xyz_m": self.release_track_err_xyz,
            "release_payload_north_m": None if self.release_payload_pos is None else self.release_payload_pos[0],
            "release_payload_east_m": None if self.release_payload_pos is None else self.release_payload_pos[1],
            "release_payload_alt_m": None if self.release_payload_pos is None else self.release_payload_pos[2],
            "fall_time_s": self.fall_time,
            "actual_fall_time_s": self.actual_fall_time,
            "impact_north_m": None if self.impact_pos is None else self.impact_pos[0],
            "impact_east_m": None if self.impact_pos is None else self.impact_pos[1],
            "impact_z_raw_m": self.impact_z_raw,
            "miss_est_m": self.miss_est,
            "miss_true_m": self.miss_true,
            "impact_sim_time": self.impact_sim,
            "payload": payload_obj,
        }
        payload_json = {
            "stamp": now,
            "sim_time": self.sim_time,
            "aircraft": {
                "north_m": pb[0], "east_m": pb[1], "alt_m": pb[2],
                "speed_mps": speed, "yaw_rad": yaw,
                "heading_deg": math.degrees(yaw) % 360.0, "airborne": pb[2] > 3.0,
            },
            "target": {
                "detected": det_active, "known_north_m": TARGET_N, "known_east_m": TARGET_E,
                "projected_north_m": target[0], "projected_east_m": target[1],
                "range_m": target_range, "bearing_deg": bearing,
                "pixel_u": det.get("pixel_u"), "pixel_v": det.get("pixel_v"),
                "pixel_size_px": det.get("pixel_size_px"),
            },
            "ballistic": {
                "g": G, "t_fall_s": t_fall, "reach_m": speed * t_fall,
                "impact_north_m": impact[0], "impact_east_m": impact[1], "miss_m": miss,
                "release_north_m": release_point[0], "release_east_m": release_point[1],
                "release_ahead_m": release_ahead,
            },
            "mission": mission,
            "lidar": {
                "front_min_m": det.get("front_lidar_min_m"),
                "down_min_m": det.get("down_lidar_min_m"),
                "front_points": det.get("front_lidar_points"),
                "down_points": det.get("down_lidar_points"),
            },
            "video": {"qgc_port": 5602, "fps": float(det.get("fps", 0.0) or 0.0)},
        }
        try:
            os.makedirs(os.path.dirname(self.json_path), exist_ok=True)
            tmp = self.json_path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(payload_json, fh, ensure_ascii=False, indent=2)
            os.replace(tmp, self.json_path)
        except Exception as exc:
            self.get_logger().warn(f"telemetry json write failed: {exc}")

    # ------------------------------------------------------------------ control primitives
    def _altitude_vz(self, z, z_ref=ALT_CRUISE, ff=0.0):
        return clamp(ff + ALT_GAIN * (z_ref - z), -3.5, 6.0)

    def _heading_rate(self, yaw, desired):
        return clamp(YAW_GAIN * wrap_pi(desired - yaw), -MAX_YAW_RATE, MAX_YAW_RATE)

    def _hold_landed_payload(self):
        """Keep the landed payload resting at its measured impact point.

        The payload has no collision geometry, and VelocityControl with a zero
        command still lets it creep downward; closed-loop hold keeps it on the
        ground at its actual measured x/y.
        """
        if self.impact_pos is None:
            return
        pp = self._payload_now()
        if pp is None:
            return
        ix, iy, iz = self.impact_pos
        vx = clamp(12.0 * (ix - pp[0]), -3.0, 3.0)
        vy = clamp(12.0 * (iy - pp[1]), -3.0, 3.0)
        vz = clamp(15.0 * (iz - pp[2]), -3.0, 3.0)
        self._publish_payload_vel(vx, vy, vz, 0.0)

    def _hold_attached_payload(self, pb, qb):
        """Keep the payload at the belly using its VelocityControl plugin."""
        bp = self._bomb_center(pb, qb)
        vx, vy, vz, wz = self._cmd
        rx, ry = bp[0] - pb[0], bp[1] - pb[1]
        # Rigid-body velocity of the belly point = v_base + omega x r.
        ffx = vx - wz * ry
        ffy = vy + wz * rx
        ffz = vz
        pp = self._payload_now()
        yaw_ac = yaw_from_quat(qb)
        if pp is not None:
            ex, ey, ez = bp[0] - pp[0], bp[1] - pp[1], bp[2] - pp[2]
            ffx += clamp(20.0 * ex, -5.0, 5.0)
            ffy += clamp(20.0 * ey, -5.0, 5.0)
            ffz += clamp(20.0 * ez, -5.0, 5.0)
            yaw_p = yaw_from_quat(pp[3:])
        else:
            yaw_p = yaw_ac
        # Keep the bomb nose-down (its identity orientation), rotating only in yaw.
        wz_p = wz + clamp(8.0 * wrap_pi(yaw_ac - yaw_p), -2.0, 2.0)
        self._publish_payload_vel(ffx, ffy, ffz, wz_p)
        return bp

    def _follow_path(self, pb, yaw, path, idx):
        """Pure-pursuit on a Dubins path; returns (desired_heading, new_idx, at_end)."""
        xs, ys = path["xs"], path["ys"]
        n = len(xs)
        while idx < n - 1 and math.hypot(xs[idx] - pb[0], ys[idx] - pb[1]) < 10.0:
            idx += 1
        look = min(idx + 10, n - 1)
        dx, dy = xs[look] - pb[0], ys[look] - pb[1]
        if math.hypot(dx, dy) < 1e-3:
            desired = path["yaws"][-1]
        else:
            desired = math.atan2(dy, dx)
        at_end = idx >= n - 2 or math.hypot(xs[-1] - pb[0], ys[-1] - pb[1]) < 5.0
        return desired, idx, at_end

    # ------------------------------------------------------------------ phase logic
    def _tick_control(self, dt):
        base = self._base_now()
        if base is None:
            return
        pb, qb = base
        yaw = yaw_from_quat(qb)
        now_sim = self.sim_time

        phase = self.phase
        if phase == "INIT":
            # Wait until the camera/vision pipeline is actually producing frames;
            # otherwise a fast takeoff could overfly the target before the first image.
            if not self.extra_initialized and (time.time() - self.last_status_wall) > 1.0:
                self._publish_vel(0.0, 0.0, self._altitude_vz(pb[2], TAKEOFF_BASE_Z))
                return
            # Position aircraft/payload cleanly and activate velocity control.
            if not self.extra_initialized:
                self.extra_initialized = True
                bl = self.base_local[2] if self.base_local is not None else 0.246
                self._set_pose(AC, (0.0, 0.0, TAKEOFF_BASE_Z - bl), (0.0, 0.0, 0.0, 1.0))
                self._set_pose(
                    PAYLOAD,
                    (BOMB_OFFSET[0], BOMB_OFFSET[1], TAKEOFF_BASE_Z + BOMB_OFFSET[2]),
                    (0.0, 0.0, 0.0, 1.0),
                )
                self._publish_vel(0.0, 0.0, 0.0)
                self._publish_payload_vel(0.0, 0.0, 0.0, 0.0)
                self.phase_t0 = now_sim
                self.get_logger().info("INIT: reset aircraft to open-field runway")
            self._publish_vel(0.0, 0.0, self._altitude_vz(pb[2], TAKEOFF_BASE_Z))
            self._hold_attached_payload(pb, qb)
            if now_sim - self.phase_t0 > 0.8:
                self.phase = "TAKEOFF"
                self.takeoff_t0 = now_sim
                self.get_logger().info("TAKEOFF: rolling and climbing")
            self._write_json(pb, qb, yaw, 0.0, 0.0)
            return

        if phase == "TAKEOFF":
            dt_t = now_sim - self.takeoff_t0
            speed = min(CRUISE_SPEED, 12.0 * dt_t) if dt_t < 1.0 else min(CRUISE_SPEED, 12.0 + 8.0 * (dt_t - 1.0))
            z_ref = min(ALT_CRUISE, TAKEOFF_BASE_Z + CLIMB_RATE * max(0.0, dt_t - 1.0))
            ff = CLIMB_RATE if z_ref < ALT_CRUISE - 0.05 and dt_t > 1.0 else 0.0
            vz = clamp(ff + 1.6 * (z_ref - pb[2]), -2.0, 6.5)
            desired = 0.0
            wz = self._heading_rate(yaw, desired)
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            self._hold_attached_payload(pb, qb)
            if pb[2] >= ALT_CRUISE - 0.5 and dt_t > 2.0:
                self.phase = "ROUGH_ROUTE"
                self.rough_idx = 0
                self.get_logger().info(f"ROUGH_ROUTE: airborne at {pb[0]:.1f},{pb[1]:.1f},{pb[2]:.1f}")
            self._write_json(pb, qb, yaw, speed, vz)
            return

        if phase == "ROUGH_ROUTE":
            if self.rough_idx >= len(ROUGH_WAYPOINTS):
                self.phase = "RTL"
                self._start_rtl(pb, yaw)
                return
            wx, wy = ROUGH_WAYPOINTS[self.rough_idx]
            dist = math.hypot(wx - pb[0], wy - pb[1])
            if dist < 14.0:
                self.rough_idx += 1
                self._write_json(pb, qb, yaw, CRUISE_SPEED, 0.0)
                return
            desired = math.atan2(wy - pb[1], wx - pb[0])
            speed = CRUISE_SPEED
            wz = self._heading_rate(yaw, desired)
            vz = self._altitude_vz(pb[2])
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            self._hold_attached_payload(pb, qb)
            self._write_json(pb, qb, yaw, speed, vz)
            # Vision trigger: start collecting target detections.
            with self.lock:
                has_new = len(self.det_queue) > 0
                det_active = self.sim_time - self.last_det_sim < 0.5
            if (has_new or det_active) and self.rough_idx >= 2:
                self.phase = "ACQUIRE"
                self.acquire_t0 = now_sim
                self.acquire_heading = yaw
                self.target_samples = []
                self.get_logger().info(f"ACQUIRE: vision trigger at N={pb[0]:.1f} E={pb[1]:.1f}")
            return

        if phase == "ACQUIRE":
            # Slow down while collecting observations so the target stays inside
            # the narrow down-camera footprint longer (~1.0 s instead of ~0.6 s).
            speed = ACQUIRE_SPEED
            wz = self._heading_rate(yaw, self.acquire_heading)
            vz = self._altitude_vz(pb[2])
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            self._hold_attached_payload(pb, qb)
            self._consume_detections()
            elapsed = now_sim - self.acquire_t0
            since_det = now_sim - self.last_det_sim
            enough = (len(self.target_samples) >= TARGET_MIN_SAMPLES and elapsed >= TARGET_MIN_TIME)
            done = (enough and (since_det > 0.35 or elapsed >= 0.95)) or elapsed > 3.0
            if done:
                est, spread, used, total = self._robust_target_estimate()
                if est is not None and total >= 2:
                    self.target_est = est
                    self.target_spread = spread
                    self.target_samples_used = used
                    self.target_err_true = math.hypot(
                        self.target_est[0] - TARGET_N, self.target_est[1] - TARGET_E
                    )
                    quality = "LOCK" if total >= TARGET_MIN_SAMPLES else "LOW-CONFIDENCE LOCK"
                    self.get_logger().info(
                        f"TARGET {quality} {self.target_est[0]:.3f},{self.target_est[1]:.3f} "
                        f"from {used}/{total} samples, spread={spread:.3f}m, "
                        f"err_true={self.target_err_true:.3f}m"
                    )
                    self.strike_plan = self._plan_strike((pb[0], pb[1]), yaw, self.target_est)
                    if self.strike_plan is not None:
                        p = self.strike_plan
                        self.get_logger().info(
                            f"STRIKE PLAN: heading={p['deg']}deg mode={p['mode']} "
                            f"dubins={p['length']:.1f}m final={FINAL_LENGTH:.0f}m "
                            f"IP=({p['ip'][0]:.1f},{p['ip'][1]:.1f}) R=({p['rpt'][0]:.1f},{p['rpt'][1]:.1f})"
                        )
                        self.path = p
                        self.path_idx = 0
                        self.final_psi = p["psi"]
                        self.phase = "STRIKE_ROUTE"
                    else:
                        self.get_logger().warn("no valid strike path; returning to RTL")
                        self.phase = "RTL"
                        self._start_rtl(pb, yaw)
                else:
                    # Lost target without a usable estimate: keep flying rough route.
                    self.get_logger().warn("ACQUIRE failed: insufficient valid samples")
                    self.phase = "ROUGH_ROUTE"
            self._write_json(pb, qb, yaw, speed, vz)
            return

        if phase == "STRIKE_ROUTE":
            speed = CRUISE_SPEED
            desired, self.path_idx, at_end = self._follow_path(pb, yaw, self.path, self.path_idx)
            vz = self._altitude_vz(pb[2])
            wz = self._heading_rate(yaw, desired)
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            self._hold_attached_payload(pb, qb)
            if at_end:
                self.phase = "FINAL"
                self.get_logger().info(
                    f"FINAL: heading={math.degrees(self.final_psi):.0f}deg at N={pb[0]:.1f} E={pb[1]:.1f}"
                )
            self._write_json(pb, qb, yaw, speed, vz)
            return

        if phase == "FINAL":
            speed = CRUISE_SPEED
            ux, uy = math.cos(self.final_psi), math.sin(self.final_psi)
            nx, ny = -uy, ux
            bp = self._bomb_center(pb, qb)
            e_ct = (bp[0] - self.target_est[0]) * nx + (bp[1] - self.target_est[1]) * ny
            self.final_cross_track = e_ct
            delta = clamp(-FINAL_TRACK_GAIN * e_ct / max(speed, 1.0), -0.45, 0.45)
            desired = self.final_psi + delta
            vz = self._altitude_vz(pb[2])
            wz = self._heading_rate(yaw, desired)
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            self._hold_attached_payload(pb, qb)
            # Predicted impact at the current yaw/speed.
            t_fall = math.sqrt(2.0 * max(bp[2] - PAYLOAD_RADIUS, 0.05) / G)
            vx, vy = speed * math.cos(yaw), speed * math.sin(yaw)
            along = (bp[0] + vx * t_fall - self.target_est[0]) * ux + (
                bp[1] + vy * t_fall - self.target_est[1]
            ) * uy
            if along > -7.0:
                self._fast_release(speed, ux, uy)
            self._write_json(pb, qb, yaw, speed, vz)
            return

        if phase == "FALL":
            speed = CRUISE_SPEED
            # Keep the aircraft straight while the bomb falls.
            desired = self.final_psi
            vz = self._altitude_vz(pb[2])
            wz = self._heading_rate(yaw, desired)
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            dt = max(0.0, now_sim - self.release_t_sim)
            ref = self.payload_ballistic_pose(dt)
            pp = self._payload_now()
            # Free-fall parabola: inherited horizontal velocity + gravity -g*t.
            # The small feedback terms only cancel discrete-time integration drift.
            vx, vy = self.release_vel
            vz_b = -G * dt
            if pp is not None and ref is not None:
                vx += clamp(20.0 * (ref[0] - pp[0]), -2.5, 2.5)
                vy += clamp(20.0 * (ref[1] - pp[1]), -2.5, 2.5)
                vz_b += clamp(30.0 * (ref[2] - pp[2]), -4.0, 4.0)
            self._publish_payload_vel(vx, vy, vz_b, 0.0)
            # Ground contact is detected from the ACTUAL simulated payload pose
            # (fast loop runs at physics rate ~1 kHz). Interpolate the exact
            # crossing of the ground-contact plane between the last two samples.
            prev = self._fall_prev
            impact_now = False
            ix = iy = iz = None
            qt = self._yaw_quat(yaw)
            if pp is not None:
                if (
                    prev is not None
                    and prev[2] > PAYLOAD_RADIUS
                    and pp[2] <= PAYLOAD_RADIUS
                ):
                    f = (prev[2] - PAYLOAD_RADIUS) / max(prev[2] - pp[2], 1e-9)
                    ix = prev[0] + f * (pp[0] - prev[0])
                    iy = prev[1] + f * (pp[1] - prev[1])
                    iz = PAYLOAD_RADIUS
                    impact_now = True
                elif dt > self.fall_time + 0.5:
                    # Safety timeout only (e.g. if tracking was interrupted).
                    ix, iy, iz = pp[0], pp[1], pp[2]
                    impact_now = True
                qt = pp[3:]
                self._fall_prev = (pp[0], pp[1], pp[2])
            if impact_now:
                self.impact_z_raw = iz
                self.impact_pos = (ix, iy, PAYLOAD_RADIUS)
                self.impact_sim = now_sim
                self.actual_fall_time = dt
                self.miss_est = math.hypot(
                    self.impact_pos[0] - self.target_est[0], self.impact_pos[1] - self.target_est[1]
                )
                self.miss_true = math.hypot(
                    self.impact_pos[0] - TARGET_N, self.impact_pos[1] - TARGET_E
                )
                self.get_logger().info(
                    f"IMPACT at N={self.impact_pos[0]:.3f} E={self.impact_pos[1]:.3f} "
                    f"t_fall_actual={dt:.3f}s miss_est={self.miss_est*100:.2f}cm "
                    f"miss_true={self.miss_true*100:.2f}cm"
                )
                self.release_events.append(
                    dict(sim_time=now_sim, miss_est=self.miss_est, miss_true=self.miss_true)
                )
                self._publish_payload_vel(0.0, 0.0, 0.0, 0.0)
                # Settle the resting visual on the ground at its actual impact x/y.
                self._set_pose(PAYLOAD, self.impact_pos, qt)
                self.phase = "RTL"
                self._start_rtl(pb, yaw)
            self._write_json(pb, qb, yaw, speed, vz)
            return

        if phase == "RTL":
            dist_home = math.hypot(pb[0], pb[1])
            vz = self._altitude_vz(pb[2])
            if dist_home <= RTL_HOME_RADIUS:
                # Terminal hold near home: stop and maintain altitude.
                self._publish_vel(0.0, 0.0, vz, 0.0)
                self._hold_landed_payload()
                self.phase = "COMPLETE"
                self.get_logger().info(
                    f"RTL complete: holding {dist_home*100:.0f}cm from home at "
                    f"N={pb[0]:.2f} E={pb[1]:.2f} alt={pb[2]:.1f}"
                )
                self._write_json(pb, qb, yaw, 0.0, vz)
                return
            if dist_home < RTL_APPROACH_RADIUS:
                # Terminal approach: steer directly at home and reduce speed with
                # distance (cap 20 m/s) so the aircraft can actually stop near home.
                desired = math.atan2(-pb[1], -pb[0])
                speed = clamp(1.2 * dist_home, 2.0, CRUISE_SPEED)
            else:
                speed = CRUISE_SPEED
                if self.rtl_path is None:
                    desired = math.atan2(-pb[1], -pb[0])
                else:
                    desired, self.rtl_idx, at_end = self._follow_path(pb, yaw, self.rtl_path, self.rtl_idx)
            wz = self._heading_rate(yaw, desired)
            self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
            # Hold the landed payload in place.
            self._hold_landed_payload()
            self._write_json(pb, qb, yaw, speed, vz)
            return

        if phase == "COMPLETE":
            # Hold over the start point; mode is Hold.
            speed = 0.0
            vz = self._altitude_vz(pb[2], ALT_CRUISE)
            self._publish_vel(0.0, 0.0, vz, 0.0)
            self._hold_landed_payload()
            self._write_json(pb, qb, yaw, speed, vz)
            return

    def _consume_detections(self):
        with self.lock:
            queue = self.det_queue
            self.det_queue = []
        for det in queue:
            est = self._estimate_from_detection(det)
            if est is not None:
                self.target_samples.append(est)

    def _robust_target_estimate(self):
        """Median target position with outlier rejection and sample spread.

        Returns (estimate_or_None, spread_m, samples_used, samples_total).
        """
        samples = self.target_samples
        total = len(samples)
        if total == 0:
            return None, 0.0, 0, 0
        xs = sorted(s[0] for s in samples)
        ys = sorted(s[1] for s in samples)
        med = (xs[total // 2], ys[total // 2])
        inliers = [
            (x, y) for x, y in samples
            if math.hypot(x - med[0], y - med[1]) <= TARGET_OUTLIER_RADIUS
        ]
        if not inliers:
            inliers = list(samples)
        xi = sorted(s[0] for s in inliers)
        yi = sorted(s[1] for s in inliers)
        n = len(inliers)
        est = (xi[n // 2], yi[n // 2])
        spread = math.sqrt(
            sum((x - est[0]) ** 2 + (y - est[1]) ** 2 for x, y in inliers) / n
        )
        return est, spread, n, total

    def _start_rtl(self, pb, yaw):
        self.rtl_path = self._plan_rtl((pb[0], pb[1]), yaw)
        self.rtl_idx = 0
        if self.rtl_path is not None:
            self.get_logger().info(
                f"RTL: path {self.rtl_path['mode']} length={self.rtl_path['length']:.1f}m"
            )
        else:
            self.get_logger().warn("RTL: Dubins path failed, using direct heading")

    def payload_ballistic_pose(self, dt):
        if self.release_pos is None or self.release_vel is None:
            return None
        x = self.release_pos[0] + self.release_vel[0] * dt
        y = self.release_pos[1] + self.release_vel[1] * dt
        z = self.release_pos[2] - 0.5 * G * dt * dt
        if z <= PAYLOAD_RADIUS:
            z = PAYLOAD_RADIUS
        return (x, y, z)

    def _fast_release(self, speed, ux, uy):
        """High-rate release check near the computed release point (no snapping)."""
        deadline = time.time() + 1.2
        released = False
        while time.time() < deadline and self.phase == "FINAL":
            self._tick_final_fast(speed)
            base = self._base_now()
            if base is None:
                time.sleep(0.001)
                continue
            pb, qb = base
            bp = self._bomb_center(pb, qb)
            vx, vy = self._velocity_est(0.08)
            t_fall = math.sqrt(2.0 * max(bp[2] - PAYLOAD_RADIUS, 0.05) / G)
            impact_n = bp[0] + vx * t_fall
            impact_e = bp[1] + vy * t_fall
            along = (impact_n - self.target_est[0]) * ux + (impact_e - self.target_est[1]) * uy
            if along >= 0.0:
                pp = self._payload_now()
                if pp is None:
                    self.release_track_err = 0.0
                    self.release_track_err_xyz = (0.0, 0.0, 0.0)
                    self.release_payload_pos = None
                else:
                    ex, ey, ez = pp[0] - bp[0], pp[1] - bp[1], pp[2] - bp[2]
                    self.release_track_err_xyz = (ex, ey, ez)
                    self.release_track_err = math.sqrt(ex * ex + ey * ey + ez * ez)
                    self.release_payload_pos = (pp[0], pp[1], pp[2])
                # Release from the actual belly point at the current simulated
                # velocity; the payload becomes ballistic from here (no pose snap).
                self.release_pos = (bp[0], bp[1], bp[2])
                self.release_vel = (vx, vy)
                self.release_t_sim = self.sim_time
                self.fall_time = t_fall
                self.release_target = (self.target_est[0], self.target_est[1])
                self.release_snap = 0.0
                self._fall_prev = None
                self.phase = "FALL"
                self.get_logger().info(
                    f"RELEASE at N={self.release_pos[0]:.3f} E={self.release_pos[1]:.3f} "
                    f"z={self.release_pos[2]:.3f} t_fall={t_fall:.3f}s "
                    f"v=({vx:.2f},{vy:.2f}) along_err={along*100:.1f}cm "
                    f"track_xyz=({self.release_track_err_xyz[0]*100:.1f},"
                    f"{self.release_track_err_xyz[1]*100:.1f},"
                    f"{self.release_track_err_xyz[2]*100:.1f})cm"
                )
                released = True
                break
            time.sleep(0.001)
        return released

    def _tick_final_fast(self, speed):
        """Publish aircraft velocity/yaw at high rate during the release window."""
        base = self._base_now()
        if base is None:
            return
        pb, qb = base
        yaw = yaw_from_quat(qb)
        ux, uy = math.cos(self.final_psi), math.sin(self.final_psi)
        nx, ny = -uy, ux
        bp = self._bomb_center(pb, qb)
        e_ct = (bp[0] - self.target_est[0]) * nx + (bp[1] - self.target_est[1]) * ny
        self.final_cross_track = e_ct
        delta = clamp(-FINAL_TRACK_GAIN * e_ct / max(speed, 1.0), -0.45, 0.45)
        desired = self.final_psi + delta
        vz = self._altitude_vz(pb[2])
        wz = self._heading_rate(yaw, desired)
        self._publish_vel(speed * math.cos(yaw), speed * math.sin(yaw), vz, wz)
        self._hold_attached_payload(pb, qb)

    # ------------------------------------------------------------------ main loop
    def spin(self):
        next_t = time.monotonic()
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.0)
                base = self._base_now()
                speed = 0.0
                vz = 0.0
                if base is not None:
                    pb, qb = base
                    yaw = yaw_from_quat(qb)
                    # derive approximate active speed from phase for telemetry
                    speed = 0.0 if self.phase in ("INIT", "COMPLETE") else CRUISE_SPEED
                    if self.phase == "TAKEOFF":
                        dt_t = self.sim_time - self.takeoff_t0
                        speed = min(CRUISE_SPEED, max(0.0, 12.0 * dt_t if dt_t < 1.0 else 12.0 + 8.0 * (dt_t - 1.0)))
                    vz = self._altitude_vz(pb[2]) if self.phase not in ("INIT",) else 0.0
                    self._tick_control(self.sim_time)
                    self._handle_mavlink(time.time(), pb, qb, yaw, speed, vz)
                self.mode_name = self._mode_label()
                now = time.time()
                if now - self.last_log > 2.0 and base is not None:
                    self.last_log = now
                    pb, qb = base
                    yaw = yaw_from_quat(qb)
                    self.get_logger().info(
                        f"{self.phase:11s} N={pb[0]:6.1f} E={pb[1]:6.1f} alt={pb[2]:5.1f} "
                        f"hdg={math.degrees(yaw)%360:5.1f} target={'-' if self.target_est is None else f'{self.target_est[0]:.1f},{self.target_est[1]:.1f}'}"
                    )
                period = 0.001 if self.phase == "FALL" else 0.02
                next_t += period
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(min(delay, period))
                else:
                    next_t = time.monotonic()
        finally:
            self._publish_vel(0.0, 0.0, 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--json", default="/mnt/d/parabola/gazebo_sitl_ros2/ground/telemetry.json",
        help="telemetry JSON output path",
    )
    ap.add_argument(
        "--qgc-host",
        default=os.environ.get("QGC_HOST", "127.0.0.1"),
        help="QGroundControl host for fake MAVLink telemetry (UDP 14550)",
    )
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = ParabolaMission(args.json, qgc_host=args.qgc_host)
    try:
        node.spin()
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
