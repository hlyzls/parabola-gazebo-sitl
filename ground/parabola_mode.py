#!/usr/bin/env python3
"""Select the PARABOLA five-leg mission mode.

The normal hardware path is the transmitter's six-position mode switch:
RC channel 5, slot 3 selects PX4 AUTO.MISSION.  This helper provides the same
selection for the SITL demo:

  switch   simulate flipping channel 5 from slot 1 (Manual) to slot 3 (Mission)
  mavlink  send MAV_CMD_DO_SET_MODE (AUTO.MISSION), like QGC's mode dropdown

Both require the five-leg mission to be loaded first:
    python3 ground/fly_mission.py --upload-only

Usage:
    python3 ground/parabola_mode.py --method switch
    python3 ground/parabola_mode.py --method mavlink
"""
from __future__ import annotations

import argparse
import time

from pymavlink import mavutil

SLOT_PWM = {
    1: 1000,
    2: 1200,
    3: 1400,
    4: 1600,
    5: 1800,
    6: 2000,
}


def connect(url: str):
    mav = mavutil.mavlink_connection(url, source_system=249)
    end = time.time() + 15
    while time.time() < end:
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb and hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
            mav.target_system = 1
            mav.target_component = 1
            print(f"PX4 mode: {mavutil.mode_string_v10(hb)}")
            return mav
    raise SystemExit(f"no PX4 heartbeat on {url}")


def send_switch(mav, pwm: int, n: int) -> None:
    # Tiny jitter keeps rc_update publishing manual_control_input.  The PWM
    # stays inside the same slot; channel 8 is unused.
    mav.mav.rc_channels_override_send(
        1, 1,
        1500, 1500, 1000, 1500,
        pwm + (n % 2), 1000, 1000, 1000 + (n % 2),
    )


def report_modes(mav, last):
    while True:
        hb = mav.recv_match(type="HEARTBEAT", blocking=False)
        if hb is None:
            return last
        if hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
            mode = mavutil.mode_string_v10(hb)
            if mode != last:
                print(f"mode -> {mode}")
                last = mode


def select_switch(mav, pre: float, hold: float) -> None:
    print(f"switch slot 1 (Manual), PWM {SLOT_PWM[1]}")
    end = time.time() + pre
    n = 0
    last = None
    while time.time() < end:
        send_switch(mav, SLOT_PWM[1], n)
        n += 1
        last = report_modes(mav, last)
        time.sleep(0.05)

    print(f"switch slot 3 (Mission / PARABOLA), PWM {SLOT_PWM[3]}")
    end = time.time() + hold if hold > 0 else None
    while end is None or time.time() < end:
        send_switch(mav, SLOT_PWM[3], n)
        n += 1
        last = report_modes(mav, last)
        time.sleep(0.05)


def select_mavlink(mav) -> None:
    mav.mav.command_long_send(
        1, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        4, 4, 0, 0, 0, 0,   # AUTO / MISSION
    )
    end = time.time() + 6
    while time.time() < end:
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
        if hb and hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
            mode = mavutil.mode_string_v10(hb)
            print(f"mode -> {mode}")
            if "MISSION" in mode.upper():
                return
    print("PX4 did not enter Mission (is the mission uploaded?)")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="udpin:0.0.0.0:14030")
    ap.add_argument("--method", choices=("switch", "mavlink"), default="switch")
    ap.add_argument("--pre", type=float, default=3.0,
                    help="seconds to hold slot 1 before flipping to slot 3")
    ap.add_argument("--hold", type=float, default=8.0,
                    help="seconds to hold slot 3; 0 holds until Ctrl+C")
    args = ap.parse_args()

    mav = connect(args.url)
    if args.method == "mavlink":
        select_mavlink(mav)
        return

    try:
        select_switch(mav, args.pre, args.hold)
    except KeyboardInterrupt:
        print("\nstopped (PX4 keeps the selected mode)")


if __name__ == "__main__":
    main()
