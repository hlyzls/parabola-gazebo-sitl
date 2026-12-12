#!/usr/bin/env python3
"""Scripted SITL demo director.

Holds the Gazebo fixed-wing model at a selected point of a five-leg circuit,
sends matching MAVLink telemetry to QGC, and writes the same state to the JSON
file consumed by the MATLAB ground station.  This gives a repeatable set of
screenshots with consistent altitude, speed and target data even when the PX4
fixed-wing auto-takeoff is being tuned.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import time

from pymavlink import mavutil

G = 9.80665
HOME_LAT = 37.4121731
HOME_LON = -121.9988790
TARGET_N = 60.0
TARGET_E = 120.0
WORLD = "parabola_baylands"
MODEL = "rc_cessna_dual_cam_0"
JSON_PATH = "/mnt/d/parabola/gazebo_sitl_ros2/ground/telemetry.json"

STATES = {
    "upwind": dict(n=80.0, e=0.0, alt=30.0, speed=18.0, heading=0.0,
                   label="五边 1：起飞/上升边"),
    "crosswind": dict(n=150.0, e=60.0, alt=30.0, speed=20.0, heading=90.0,
                      label="五边 2：一转弯/侧风边"),
    "downwind": dict(n=60.0, e=120.0, alt=30.0, speed=20.0, heading=270.0,
                     label="五边 3：二转弯/下风边（靶标正下方）"),
    "base": dict(n=0.0, e=220.0, alt=24.0, speed=18.0, heading=180.0,
                 label="五边 4：三转弯/基线边"),
    "final": dict(n=0.0, e=100.0, alt=12.0, speed=15.0, heading=180.0,
                  label="五边 5：四转弯/最后进近"),
}

# Five-leg circuit sent to QGC as the vehicle mission.
MISSION_LOCAL = [
    ("TAKEOFF", 0.0, 0.0, 30.0, 22),
    ("UPWIND", 150.0, 0.0, 30.0, 16),
    ("CROSSWIND", 150.0, 120.0, 30.0, 16),
    ("DOWNWIND_TARGET", 60.0, 120.0, 30.0, 16),
    ("DOWNWIND_END", 0.0, 120.0, 30.0, 16),
    ("BASE", 0.0, 300.0, 30.0, 16),
    ("LAND", 0.0, 0.0, 0.0, 21),
]


def set_gz_pose(n: float, e: float, alt: float, heading_deg: float) -> None:
    yaw = math.radians(heading_deg)
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    req = (
        f'name: "{MODEL}", position: {{x: {n:.3f}, y: {e:.3f}, z: {alt:.3f}}}, '
        f"orientation: {{x: 0, y: 0, z: {qz:.6f}, w: {qw:.6f}}}"
    )
    env = dict(os.environ)
    env.pop("GZ_CONFIG_PATH", None)
    try:
        subprocess.run(
            [
                "/usr/bin/gz", "service", "-s", f"/world/{WORLD}/set_pose",
                "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                "--timeout", "500", "--req", req,
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=env,
            timeout=2,
        )
    except Exception:
        pass


def latlon(n: float, e: float) -> tuple[float, float]:
    dlat = n / 111320.0
    dlon = e / (111320.0 * max(0.2, math.cos(math.radians(HOME_LAT))))
    return HOME_LAT + dlat, HOME_LON + dlon


def build_mission_items():
    items = []
    for name, n, e, alt, cmd in MISSION_LOCAL:
        lat, lon = latlon(n, e)
        items.append(
            dict(
                frame=6, command=cmd, current=1 if cmd == 22 else 0,
                autocontinue=1, p1=10.0 if cmd == 22 else 0.0,
                p2=0.0, p3=0.0, p4=0.0,
                lat=int(round(lat * 1e7)), lon=int(round(lon * 1e7)),
                alt=alt, name=name,
            )
        )
    return items


MISSION_ITEMS = build_mission_items()
PARAMS = [
    ("FW_LND_ANG", 20.0, 9),
    ("FW_USE_AIRSPD", 0.0, 6),
    ("RWTO_TKOFF", 1.0, 6),
    ("MIS_TAKEOFF_ALT", 30.0, 9),
    ("NAV_ACC_RAD", 15.0, 9),
]


def _param_value(mav, name, value, ptype, index):
    pid = name.encode()[:16].ljust(16, b"\x00")
    mav.mav.param_value_send(pid, float(value), ptype, len(PARAMS), index)


def handle_messages(mav):
    while True:
        msg = mav.recv_match(blocking=False)
        if msg is None:
            return
        kind = msg.get_type()
        if kind in ("MISSION_REQUEST_LIST", "MISSION_REQUEST", "MISSION_REQUEST_INT",
                    "MISSION_ACK", "PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"):
            print(f"RX {kind} {msg.to_dict()}", flush=True)
        if kind == "MISSION_REQUEST_LIST":
            mav.mav.mission_count_send(1, 1, len(MISSION_ITEMS), 0)
        elif kind in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
            seq = msg.seq
            if 0 <= seq < len(MISSION_ITEMS):
                it = MISSION_ITEMS[seq]
                mav.mav.mission_item_int_send(
                    1, 1, seq, it["frame"], it["command"], it["current"],
                    it["autocontinue"], it["p1"], it["p2"], it["p3"], it["p4"],
                    it["lat"], it["lon"], it["alt"], 0,
                )
        elif kind == "PARAM_REQUEST_LIST":
            for i, (name, value, ptype) in enumerate(PARAMS):
                _param_value(mav, name, value, ptype, i)
        elif kind == "PARAM_REQUEST_READ":
            pid = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else ""
            for i, (name, value, ptype) in enumerate(PARAMS):
                if name == pid:
                    _param_value(mav, name, value, ptype, i)
                    break


def write_json(n, e, alt, speed, heading, detected):
    rel_n = TARGET_N - n
    rel_e = TARGET_E - e
    target_range = math.hypot(rel_n, rel_e)
    yaw = math.radians(heading)
    t_fall = math.sqrt(2.0 * max(alt, 0.1) / G)
    reach = speed * t_fall
    impact_n = n + reach * math.cos(yaw)
    impact_e = e + reach * math.sin(yaw)
    miss = math.hypot(impact_n - TARGET_N, impact_e - TARGET_E)
    release_n = TARGET_N - reach * math.cos(yaw)
    release_e = TARGET_E - reach * math.sin(yaw)
    release_ahead = (release_n - n) * math.cos(yaw) + (release_e - e) * math.sin(yaw)
    bearing = math.degrees(math.atan2(rel_e, rel_n)) % 360.0
    payload = {
        "stamp": time.time(),
        "aircraft": {
            "north_m": n, "east_m": e, "alt_m": alt,
            "speed_mps": speed, "yaw_rad": yaw,
            "heading_deg": heading % 360.0, "airborne": alt > 3.0,
        },
        "target": {
            "detected": detected, "known_north_m": TARGET_N,
            "known_east_m": TARGET_E, "projected_north_m": TARGET_N,
            "projected_east_m": TARGET_E, "range_m": target_range,
            "bearing_deg": bearing, "pixel_u": 640.0 if detected else None,
            "pixel_v": 360.0 if detected else None,
            "pixel_size_px": 260.0 if detected else None,
        },
        "ballistic": {
            "g": G, "t_fall_s": t_fall, "reach_m": reach,
            "impact_north_m": impact_n, "impact_east_m": impact_e,
            "miss_m": miss, "release_north_m": release_n,
            "release_east_m": release_e, "release_ahead_m": release_ahead,
        },
        "video": {"qgc_port": 5602, "fps": 30.0},
    }
    os.makedirs(os.path.dirname(JSON_PATH), exist_ok=True)
    with open(JSON_PATH, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, ensure_ascii=False, indent=2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--state", choices=sorted(STATES), default="downwind")
    ap.add_argument("--duration", type=float, default=3600.0)
    ap.add_argument("--qgc", default="udpout:127.0.0.1:14550")
    ap.add_argument("--no-mavlink", action="store_true")
    args = ap.parse_args()

    st = STATES[args.state]
    n, e, alt, speed, heading = st["n"], st["e"], st["alt"], st["speed"], st["heading"]
    detected = math.hypot(TARGET_N - n, TARGET_E - e) < 12.0
    lat, lon = latlon(n, e)

    mav = None
    if not args.no_mavlink:
        mav = mavutil.mavlink_connection("udpin:0.0.0.0:14551", source_system=1, source_component=1)
        mav.destination_addr = ("127.0.0.1", 14550)
    start = time.time()
    print(f"DEMO {args.state}: {st['label']}  alt={alt:.1f}m speed={speed:.1f}m/s heading={heading:.0f}", flush=True)

    # Let QGC recognise a fixed-wing PX4 vehicle and expose a mission.
    # (AUTOPILOT_VERSION is optional; omitting it avoids pymavlink signature
    # differences between MAVLink versions.)

    last_pose = 0.0
    while time.time() - start < args.duration:
        t_ms = int((time.time() - start) * 1000)
        yaw = math.radians(heading)
        vn = speed * math.cos(yaw)
        ve = speed * math.sin(yaw)
        if mav is not None:
            handle_messages(mav)
            mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_FIXED_WING,
                mavutil.mavlink.MAV_AUTOPILOT_PX4,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                (4 << 16) | 3,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            mav.mav.global_position_int_send(
                t_ms, int(lat * 1e7), int(lon * 1e7), int((alt + 38.0) * 1000),
                int(alt * 1000), int(vn * 100), int(ve * 100), 0, int(heading * 100) % 36000,
            )
            mav.mav.attitude_send(t_ms, 0.0, 0.04, yaw, 0.0, 0.0, 0.0)
            mav.mav.vfr_hud_send(float(speed), float(speed), int(heading) % 360, 55, float(alt), 0.0)
            mav.mav.gps_raw_int_send(
                t_ms, 3, int(lat * 1e7), int(lon * 1e7), int((alt + 38.0) * 1000),
                100, 100, int(speed * 100), int(heading * 100) % 36000, 12,
            )
            mav.mav.sys_status_send(
                0, 0, 0, 0, 12000, 5000, 85, 0, 0, 0, 0, 0, 0,
            )
        write_json(n, e, alt, speed, heading, detected)
        now = time.time()
        if now - last_pose > 0.4:
            set_gz_pose(n, e, alt, heading)
            last_pose = now
        time.sleep(0.1)


if __name__ == "__main__":
    main()
