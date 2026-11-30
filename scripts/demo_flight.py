#!/usr/bin/env python3
"""Scripted demo flight over MAVLink: arm in GUIDED, take off, fly a square, land.

Talks to ArduPilot SITL (default tcp:127.0.0.1:5760). Needs pymavlink.
"""

import argparse
import time

from pymavlink import mavutil

POSITION_ONLY = 0b110111111000  # SET_POSITION_TARGET_LOCAL_NED: use x, y, z only
ARRIVED_M = 1.0


def wait_for(m, msg_type, predicate, timeout_s):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        msg = m.recv_match(type=msg_type, blocking=True, timeout=1)
        if msg is not None and predicate(msg):
            return msg
    raise TimeoutError(f"no {msg_type} matching condition within {timeout_s} s")


def arm_when_ready(m, timeout_s=120):
    """Retry arming until the pre-arm checks pass (EKF + GPS need some seconds after boot)."""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        m.set_mode("GUIDED")
        m.arducopter_arm()
        try:
            wait_for(m, "HEARTBEAT", lambda h: h.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED, 3)
            print("armed")
            return
        except TimeoutError:
            print("waiting for pre-arm checks ...")
    raise TimeoutError("could not arm")


def goto(m, north, east, alt):
    m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        POSITION_ONLY, north, east, -alt, 0, 0, 0, 0, 0, 0, 0, 0)
    wait_for(m, "LOCAL_POSITION_NED",
             lambda p: ((p.x - north) ** 2 + (p.y - east) ** 2 + (p.z + alt) ** 2) ** 0.5 < ARRIVED_M, 60)
    print(f"reached N {north:.0f} E {east:.0f} alt {alt:.0f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--connect", default="tcp:127.0.0.1:5760")
    ap.add_argument("--alt", type=float, default=10.0, help="flight altitude, m")
    ap.add_argument("--side", type=float, default=20.0, help="square side, m")
    args = ap.parse_args()

    m = mavutil.mavlink_connection(args.connect, source_system=255)
    m.wait_heartbeat()
    print(f"connected to system {m.target_system}")
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    arm_when_ready(m)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, args.alt)
    wait_for(m, "GLOBAL_POSITION_INT", lambda g: g.relative_alt / 1000 > 0.95 * args.alt, 60)
    print(f"took off to {args.alt:.0f} m")

    s, a = args.side, args.alt
    for north, east in [(s, 0), (s, s), (0, s), (0, 0)]:
        goto(m, north, east, a)

    m.set_mode("LAND")
    wait_for(m, "HEARTBEAT", lambda h: not h.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED, 120)
    print("landed and disarmed")


if __name__ == "__main__":
    main()
