#!/usr/bin/env python3
"""Move the leader forward while alternating left and right."""

import argparse
import time
from pymavlink import mavutil

CONN = "tcp:127.0.0.1:5762"
FORWARD_INPUT = 600
LATERAL_INPUT = 400
INITIAL_WAIT = 3.0
LATERAL_TIME = 5.0
FORWARD_TIME = 3.0
FINAL_WAIT = 2.0
SEND_INTERVAL = 0.05


def send_control(m, x=0, y=0, z=500, r=0):
    m.mav.manual_control_send(m.target_system, x, y, z, r, 0)


def run_phase(m, name, duration, x=0, y=0, z=500, r=0):
    print(f"{name}: {duration:.1f} seconds")
    start = time.monotonic()
    while time.monotonic() - start < duration:
        send_control(m, x, y, z, r)
        time.sleep(SEND_INTERVAL)
    send_control(m)
    time.sleep(0.2)


def wait_for_state(m, component, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        send_control(m)
        msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.05)
        if (msg is not None and msg.get_srcSystem() == m.target_system
                and msg.get_srcComponent() == component and predicate(msg)):
            return True
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connection", default=CONN)
    args = parser.parse_args()
    m = mavutil.mavlink_connection(args.connection)
    arm_requested = False

    try:
        print("Waiting for heartbeat...")
        deadline = time.monotonic() + 15.0
        heartbeat = None
        while time.monotonic() < deadline:
            msg = m.wait_heartbeat(timeout=deadline - time.monotonic())
            if msg is None:
                break
            if m.probably_vehicle_heartbeat(msg) and msg.get_srcSystem() == m.target_system:
                heartbeat = msg
                break
        if heartbeat is None:
            raise RuntimeError("No autopilot heartbeat received")
        if heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            raise RuntimeError("Vehicle is already armed; refusing to start")

        component = heartbeat.get_srcComponent()
        modes = m.mode_mapping()
        if not modes or "MANUAL" not in modes:
            raise RuntimeError("MANUAL mode is unavailable")
        m.set_mode(modes["MANUAL"])
        if not wait_for_state(m, component, lambda msg: msg.custom_mode == modes["MANUAL"], 5.0):
            raise RuntimeError("MANUAL mode was not confirmed")

        arm_requested = True
        m.arducopter_arm()
        if not wait_for_state(
            m, component,
            lambda msg: bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED), 5.0
        ):
            raise RuntimeError("Arming was not confirmed")
        print("Armed")

        run_phase(m, "Initial neutral", INITIAL_WAIT)
        for i in range(1, 4):
            run_phase(m, f"Forward and right {i}", LATERAL_TIME, x=FORWARD_INPUT, y=LATERAL_INPUT)
            run_phase(m, "Forward only", FORWARD_TIME, x=FORWARD_INPUT)
            run_phase(m, f"Forward and left {i}", LATERAL_TIME, x=FORWARD_INPUT, y=-LATERAL_INPUT)
            run_phase(m, "Forward only", FORWARD_TIME, x=FORWARD_INPUT)
        run_phase(m, "Final neutral", FINAL_WAIT)
    finally:
        if arm_requested:
            send_control(m)
            time.sleep(0.5)
            m.arducopter_disarm()
            print("Disarm requested")
        m.close()


if __name__ == "__main__":
    main()
