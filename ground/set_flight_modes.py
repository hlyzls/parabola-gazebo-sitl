#!/usr/bin/env python3
"""Map a six-position RC flight-mode switch to a PARABOLA task layout.

Position 3 is AUTO.MISSION, which runs the uploaded five-leg task (including
the DO_GRIPPER release at the target).  The script writes the PX4 parameters
that the RC switch uses; QGC shows the same slots in Vehicle Setup > Flight
Modes.

Usage (SITL onboard link):
    python3 ground/set_flight_modes.py --url udpin:0.0.0.0:14030 --channel 5
"""
from __future__ import annotations

import argparse
import struct
import time

from pymavlink import mavutil

MODES = [
    # (slot, COM_FLTMODE value, name shown by QGC/PX4)
    (1, 0, "Manual"),
    (2, 2, "Position/Cruise"),
    (3, 3, "Mission  <-- PARABOLA task mode"),
    (4, 4, "Hold"),
    (5, 5, "Return"),
    (6, 11, "Land"),
]

# SITL has no RC receiver, so mark the simulated transmitter as calibrated and
# map the four sticks.  Without RC_CHAN_CNT the mode-switch channel is ignored
# by rc_update/manual_control even though RC_MAP_FLTMODE is set.
RC_SETUP = [
    ("RC_CHAN_CNT", 8),
    ("RC_MAP_ROLL", 1),
    ("RC_MAP_PITCH", 2),
    ("RC_MAP_THROTTLE", 3),
    ("RC_MAP_YAW", 4),
    ("COM_RC_IN_MODE", 2),   # RC first, MAVLink fallback
]


def connect(url: str):
    mav = mavutil.mavlink_connection(url, source_system=250)
    end = time.time() + 12
    while time.time() < end:
        hb = mav.recv_match(type=["HEARTBEAT"], blocking=True, timeout=1)
        if hb and hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
            mav.target_system = 1
            mav.target_component = 1
            return mav
    raise RuntimeError("no PX4 heartbeat")


def set_param_int(mav, name: str, value: int):
    # MAVLink PARAM_SET carries a float, but PX4's INT32 parameters are stored
    # as raw integer bits.  Pack the integer into the float payload (the same
    # encoding QGC uses for int parameters); sending 5.0 would be stored as
    # 0x40A00000 and read back by PX4 modules as 1084227584.
    payload = struct.unpack("<f", struct.pack("<i", int(value)))[0]
    mav.mav.param_set_send(
        mav.target_system, mav.target_component, name.encode(), payload,
        mavutil.mavlink.MAV_PARAM_TYPE_INT32,
    )
    end = time.time() + 3
    while time.time() < end:
        msg = mav.recv_match(type=["PARAM_VALUE"], blocking=True, timeout=0.4)
        if msg and msg.param_id.rstrip("\x00") == name:
            shown = msg.param_value
            if msg.param_type == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
                shown = struct.unpack("<i", struct.pack("<f", shown))[0]
            print(f"{name:16s} = {shown}")
            return
    print(f"{name:16s} set (no echo)")


def save_params(mav):
    mav.mav.command_long_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE, 0,
        1, 0, 0, 0, 0, 0, 0,   # param1=1: write parameters to persistent storage
    )
    end = time.time() + 4
    while time.time() < end:
        msg = mav.recv_match(type=["COMMAND_ACK"], blocking=True, timeout=0.5)
        if msg and msg.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE:
            print(f"param save: result={msg.result}")
            return
    print("param save: no ACK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="udpin:0.0.0.0:14030")
    ap.add_argument("--channel", type=int, default=5,
                    help="RC channel carrying the six-position mode switch")
    ap.add_argument("--no-save", action="store_true",
                    help="do not persist the parameters to PX4 storage")
    ap.add_argument("--no-rc-setup", action="store_true",
                    help="do not touch RC calibration (use on an already-calibrated aircraft)")
    args = ap.parse_args()

    mav = connect(args.url)
    print(f"PX4 mode={mav.flightmode}")

    # Calibrate the simulated RC link first, then map the mode switch.
    if not args.no_rc_setup:
        for name, value in RC_SETUP:
            set_param_int(mav, name, value)

    set_param_int(mav, "RC_MAP_FLTMODE", args.channel)
    for slot, value, name in MODES:
        set_param_int(mav, f"COM_FLTMODE{slot}", value)
        print(f"  slot {slot}: {name}")

    if not args.no_save:
        save_params(mav)

    print("\nDone. In QGC: Vehicle Setup -> Flight Modes should show the same")
    print("slots. Flip the transmitter switch to slot 3 to select Mission;")
    print("the uploaded PARABOLA five-leg task (with DO_GRIPPER release) runs.")


if __name__ == "__main__":
    main()
