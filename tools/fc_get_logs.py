#!/usr/bin/env python3
"""Copy flight-controller dataflash logs straight from the FC's serial port on the Pi, with the
MAVLink log protocol: ~56 kB/s (2026-12-09), against ~10-20 kB/s through MAVROS and ~22 kB/s with
MAVFTP (ArduPilot paces MAVFTP itself). Copies are byte-identical to MAVFTP's.

MAVROS must be stopped while this runs (only one program can own the port); the drone must be
disarmed. On the Pi (pymavlink and pyserial copied from the laptop's venv into ~/fcdl/pylib):

    docker stop dn_mavros
    docker run --rm --device /dev/ttyAMA10 -v $HOME/fcdl:/fcdl -v $HOME/Drone_Navigation/tools:/tools:ro \\
        -e PYTHONPATH=/fcdl/pylib --entrypoint python3 drone_nav:jazzy /tools/fc_get_logs.py 30 13
    docker start dn_mavros          # or run `preflight`

Without log numbers it lists the logs. Logs land in ~/fcdl/logs/log_NN.bin; copy them to the
laptop's data/real_drone/large/fc_logs/ and read them with tools/fc_log_extract.py.
"""
import os
import sys
import time

from pymavlink import mavutil

CHUNK = 90 * 2000     # bytes per LOG_REQUEST_DATA (LOG_DATA carries 90 bytes)


def main():
    m = mavutil.mavlink_connection('/dev/ttyAMA10', baud=921600, source_system=254, source_component=190)
    hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=10)
    if hb is None:
        sys.exit('no heartbeat from the flight controller on /dev/ttyAMA10 (is MAVROS stopped?)')
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit('the drone is ARMED: not copying logs')
    m.mav.request_data_stream_send(1, 1, 0, 1, 1)   # telemetry to 1 Hz; preflight sets it back

    sizes = {}
    m.mav.log_request_list_send(1, 1, 0, 0xffff)
    t0 = time.time()
    while time.time() - t0 < 5:
        e = m.recv_match(type='LOG_ENTRY', blocking=True, timeout=1)
        if e and e.num_logs:
            sizes[e.id] = e.size
    if len(sys.argv) == 1:
        for n in sorted(sizes):
            print(f'log {n}: {sizes[n] / 1e6:.2f} MB')
        return

    os.makedirs('/fcdl/logs', exist_ok=True)
    for n in [int(a) for a in sys.argv[1:]]:
        if n not in sizes:
            print(f'log {n}: not on the card', flush=True)
            continue
        size = sizes[n]
        buf = bytearray(size)
        got = set()               # offsets received (multiples of 90)
        t0 = time.time()
        nxt = 0
        while len(got) * 90 < size and time.time() - t0 < 3600:
            start = next((o for o in range(nxt, size, 90) if o not in got), None)
            if start is None:
                start = next((o for o in range(0, size, 90) if o not in got), None)
                if start is None:
                    break
            m.mav.log_request_data_send(1, 1, n, start, min(size - start, CHUNK))
            t1 = time.time()
            while time.time() - t1 < 1.0:
                d = m.recv_match(type='LOG_DATA', blocking=True, timeout=0.3)
                if d is None:
                    break
                if d.id != n or d.count == 0:
                    continue
                buf[d.ofs:d.ofs + d.count] = bytes(d.data[:d.count])
                got.add(d.ofs)
                nxt = d.ofs + 90
                t1 = time.time()
        m.mav.log_request_end_send(1, 1)
        out = f'/fcdl/logs/log_{n:02d}.bin'
        open(out, 'wb').write(buf)
        dt = time.time() - t0
        print(f'log {n}: {min(len(got) * 90, size) / 1e6:.2f} of {size / 1e6:.2f} MB in {dt:.0f} s '
              f'({size / 1e3 / max(dt, 1):.0f} kB/s) -> {out}', flush=True)


if __name__ == '__main__':
    main()
