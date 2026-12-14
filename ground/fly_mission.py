#!/usr/bin/env python3
"""Upload and run a small PX4 fixed-wing demo mission.

Mission:
  1. AUTO takeoff at the current home position
  2. fly around the five-leg PARABOLA pattern
  3. release the payload (DO_GRIPPER) directly over the ArUco target
  4. continue to the downwind end, base leg, and land

The script talks to the PX4 SITL "onboard" MAVLink instance on UDP 14030
and does not interfere with QGC's normal GCS link on 14550.
"""

from __future__ import annotations

import argparse
import math
import struct
import time

from pymavlink import mavutil

PX4_MODE_AUTO_MISSION = (4 << 16) | 4
PX4_MODE_AUTO_TAKEOFF = (4 << 16) | 2
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6


def wait_ack(mav, command: int, timeout: float = 6.0) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        msg = mav.recv_match(type=["COMMAND_ACK"], blocking=True, timeout=0.5)
        if msg and msg.command == command:
            print(f"ACK command={command} result={msg.result}")
            return msg.result in (0, 4)  # ACCEPTED or IN_PROGRESS
    print(f"ACK timeout command={command}")
    return False


def connect(url: str):
    print(f"Connecting MAVLink: {url}")
    mav = mavutil.mavlink_connection(url, source_system=250)
    end = time.time() + 15
    hb = None
    while time.time() < end:
        msg = mav.recv_match(type=["HEARTBEAT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
            hb = msg
            break
    if hb is None:
        raise RuntimeError("no PX4 heartbeat (system 1/component 1)")
    mav.target_system = 1
    mav.target_component = 1
    print(
        f"heartbeat system={mav.target_system} component={mav.target_component} "
        f"mode={mav.flightmode}"
    )
    return mav


def get_home(mav):
    msg = mav.recv_match(type=["GLOBAL_POSITION_INT"], blocking=True, timeout=8)
    if msg is not None:
        return msg.lat / 1e7, msg.lon / 1e7
    print("WARN: no GLOBAL_POSITION_INT, using Baylands default home")
    return 37.4121731, -121.9988790


def offset_latlon(lat: float, lon: float, north_m: float, east_m: float):
    dlat = north_m / 111320.0
    dlon = east_m / (111320.0 * max(0.2, math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


def set_param(mav, name: str, value: float, timeout: float = 4.0) -> None:
    mav.mav.param_set_send(
        mav.target_system,
        mav.target_component,
        name.encode(),
        float(value),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )
    end = time.time() + timeout
    while time.time() < end:
        msg = mav.recv_match(type=["PARAM_VALUE"], blocking=True, timeout=0.5)
        if msg and msg.param_id.rstrip("\x00") == name:
            print(f"PARAM {name}={msg.param_value}")
            return
    print(f"PARAM {name} set (no echo)")


def set_param_int(mav, name: str, value: int, timeout: float = 4.0) -> None:
    # PX4 INT32 parameters travel as raw integer bits inside the float field.
    payload = struct.unpack("<f", struct.pack("<i", int(value)))[0]
    mav.mav.param_set_send(
        mav.target_system,
        mav.target_component,
        name.encode(),
        payload,
        mavutil.mavlink.MAV_PARAM_TYPE_INT32,
    )
    end = time.time() + timeout
    while time.time() < end:
        msg = mav.recv_match(type=["PARAM_VALUE"], blocking=True, timeout=0.5)
        if msg and msg.param_id.rstrip("\x00") == name:
            shown = struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
            print(f"PARAM {name}={shown} (int)")
            return
    print(f"PARAM {name} set (no echo)")


def upload_mission(mav, items):
    count = len(items)
    print(f"Uploading {count} mission items")
    mav.mav.mission_count_send(mav.target_system, mav.target_component, count, 0)
    sent = set()
    end = time.time() + 15
    while len(sent) < count and time.time() < end:
        msg = mav.recv_match(
            type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
            blocking=True,
            timeout=1,
        )
        if msg is None:
            continue
        if msg.get_type() == "MISSION_ACK":
            print(f"MISSION_ACK type={msg.type}")
            if msg.type != 0:
                raise RuntimeError(f"mission rejected code={msg.type}")
            break
        seq = msg.seq
        if seq in sent:
            continue
        it = items[seq]
        mav.mav.mission_item_int_send(
            mav.target_system,
            mav.target_component,
            seq,
            it["frame"],
            it["command"],
            it["current"],
            it["autocontinue"],
            it["p1"],
            it["p2"],
            it["p3"],
            it["p4"],
            int(round(it["lat"] * 1e7)),
            int(round(it["lon"] * 1e7)),
            float(it["alt"]),
            it.get("mission_type", 0),
        )
        sent.add(seq)
        print(f"  sent item {seq}: {it['command']}")
    if len(sent) < count:
        raise RuntimeError(f"mission upload incomplete: {len(sent)}/{count}")


def arm_and_start(mav, mission: bool):
    mav.mav.command_long_send(
        mav.target_system,
        mav.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    wait_ack(mav, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM)
    time.sleep(1)
    mode = PX4_MODE_AUTO_MISSION if mission else PX4_MODE_AUTO_TAKEOFF
    mav.mav.set_mode_send(
        mav.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode,
    )
    print(f"requested PX4 custom mode {mode}")


def monitor(mav, target_n, target_e, duration, release):
    print("Monitoring flight...")
    end = time.time() + duration
    released = False
    last_print = 0.0
    while time.time() < end:
        msg = mav.recv_match(
            type=["LOCAL_POSITION_NED", "VFR_HUD", "STATUSTEXT"],
            blocking=True,
            timeout=0.5,
        )
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            print("STATUSTEXT", msg.text)
            continue
        if msg.get_type() == "LOCAL_POSITION_NED":
            n, e, z = msg.x, msg.y, msg.z
            dist = math.hypot(n - target_n, e - target_e)
            if time.time() - last_print > 1.0:
                last_print = time.time()
                print(f"N={n:7.1f} E={e:7.1f} alt={-z:5.1f} target_dist={dist:6.1f}")
            if release and not released and dist < 12.0:
                print("TARGET OVERFLIGHT -> release command")
                mav.mav.command_long_send(
                    mav.target_system,
                    mav.target_component,
                    mavutil.mavlink.MAV_CMD_DO_GRIPPER,
                    0,
                    1,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
                released = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="udpin:0.0.0.0:14030")
    ap.add_argument("--target-n", type=float, required=True)
    ap.add_argument("--target-e", type=float, required=True)
    ap.add_argument("--alt", type=float, default=30.0)
    ap.add_argument("--leg-east", type=float, default=150.0)
    ap.add_argument("--leg-north", type=float, default=120.0)
    ap.add_argument("--base-north", type=float, default=300.0)
    ap.add_argument("--duration", type=float, default=240.0)
    ap.add_argument("--release", action="store_true")
    ap.add_argument("--upload-only", action="store_true")
    args = ap.parse_args()

    mav = connect(args.url)
    home_lat, home_lon = get_home(mav)
    print(f"home lat={home_lat:.7f} lon={home_lon:.7f}")

    # Classic five-leg fixed-wing pattern, laid out in local N/E metres:
    #   upwind -> crosswind -> downwind (over the target) -> base -> final/land
    # The runway is along the local east axis in the Baylands demo.
    e_leg = max(args.leg_east, args.target_n + 40.0)
    n_leg = args.target_e
    pattern = [
        (e_leg, 0.0),             # end of upwind
        (e_leg, n_leg),           # end of crosswind
        (args.target_n, n_leg),   # downwind, directly over the ArUco target
        (0.0, n_leg),             # end of downwind
        (0.0, args.base_north),   # base leg
    ]

    items = [
        dict(frame=MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command=22, current=1,
             autocontinue=1, p1=10.0, p2=0, p3=0, p4=0,
             lat=home_lat, lon=home_lon, alt=args.alt),
    ]
    for n, e in pattern:
        lat, lon = offset_latlon(home_lat, home_lon, n, e)
        items.append(
            dict(frame=MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command=16, current=0,
                 autocontinue=1, p1=0, p2=0, p3=0, p4=0,
                 lat=lat, lon=lon, alt=args.alt)
        )
        if abs(n - args.target_n) < 1e-6 and abs(e - n_leg) < 1e-6:
            # Payload release directly over the target: DO_GRIPPER, action=release.
            # Non-spatial command: use MAV_FRAME_MISSION (2), zero position.
            items.append(
                dict(frame=2, command=211, current=0,
                     autocontinue=1, p1=1.0, p2=0.0, p3=0.0, p4=0.0,
                     lat=0, lon=0, alt=0.0)
            )
    items.append(
        dict(frame=MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command=21, current=0,
             autocontinue=1, p1=0, p2=0, p3=0, p4=0,
             lat=home_lat, lon=home_lon, alt=0.0)
    )

    set_param_int(mav, "FW_USE_AIRSPD", 0)
    set_param_int(mav, "RWTO_TKOFF", 1)
    set_param(mav, "FW_LND_ANG", 20.0)
    upload_mission(mav, items)
    if args.upload_only:
        print("Mission uploaded; exiting (--upload-only).")
        return
    arm_and_start(mav, mission=True)
    monitor(mav, args.target_n, args.target_e, args.duration, args.release)


if __name__ == "__main__":
    main()
