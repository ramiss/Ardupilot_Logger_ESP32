#!/usr/bin/env python3
"""
Drive ArduPlane SITL through arm -> takeoff -> disarm cycles over its SERIAL0
(GCS) port, so the logger on SERIAL3 sees real log sessions start and stop.

    python sitl_flight.py --connect tcp:127.0.0.1:5760 --flights 2 --flight-time 60
"""
import argparse
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

PLANE_MODE_TAKEOFF = 13
PLANE_MODE_MANUAL = 0
FORCE = 21196


def log(msg):
    print("[flight %s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def pump(m, seconds):
    end = time.time() + seconds
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=0.2)
        if msg and msg.get_type() == "STATUSTEXT":
            log("FC: %s" % msg.text)


def set_mode(m, mode):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, 0, 0, 0, 0, 0)


def arm(m, on, force=False):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                            1 if on else 0, FORCE if force else 0, 0, 0, 0, 0, 0)


def wait_armed(m, want, timeout):
    end = time.time() + timeout
    while time.time() < end:
        hb = m.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
        if hb is None:
            continue
        if hb.get_type() == "STATUSTEXT":
            log("FC: %s" % hb.text)
            continue
        if hb.get_srcComponent() != 1:
            continue
        if bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) == want:
            return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--connect", default="tcp:127.0.0.1:5760")
    ap.add_argument("--flights", type=int, default=2)
    ap.add_argument("--flight-time", type=float, default=60)
    ap.add_argument("--gap", type=float, default=35,
                    help="seconds disarmed between flights: ArduPilot keeps logging 15 s after "
                         "disarm, then the logger closes the file after 10 s idle")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.connect, source_system=255, source_component=190)
    m.wait_heartbeat(timeout=60)
    log("connected to FC %d/%d" % (m.target_system, m.target_component))
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 2, 1)

    # Wait for a GPS fix so arming checks can pass.
    end = time.time() + 120
    fix = False
    while time.time() < end and not fix:
        g = m.recv_match(type="GPS_RAW_INT", blocking=True, timeout=1)
        fix = bool(g and g.fix_type >= 3)
    if not fix:
        log("no GPS fix after 120 s")
        return 1
    log("GPS fix; waiting for EKF to settle")
    pump(m, 25)

    for n in range(1, a.flights + 1):
        set_mode(m, PLANE_MODE_TAKEOFF)
        pump(m, 1)
        armed = False
        for attempt in range(15):
            arm(m, True, force=attempt >= 10)
            if wait_armed(m, True, 4):
                armed = True
                break
        if not armed:
            log("could not arm")
            return 1
        log("flight %d: armed in TAKEOFF, flying %.0f s" % (n, a.flight_time))
        pump(m, a.flight_time)
        arm(m, False, force=True)
        if not wait_armed(m, False, 10):
            log("could not disarm")
            return 1
        log("flight %d: disarmed; idle %.0f s" % (n, a.gap))
        pump(m, a.gap)
        if n < a.flights:
            # SITL restores the vehicle at home after a reset; keeps flights similar.
            set_mode(m, PLANE_MODE_MANUAL)
    log("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
