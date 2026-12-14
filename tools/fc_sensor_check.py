#!/usr/bin/env python3
"""Which calibrations does the T27 need? Drone DISARMED, still, on a level floor; ~15 s.

    ~/venv-ardupilot/bin/python3 tools/fc_sensor_check.py            # HOST=10.42.0.1 for Wi-Fi

Reads every IMU, compass, rangefinder, flow and EKF status through the Pi and says OK / CHECK.
"""
import math
import os
import statistics as st
import sys
import time

from pymavlink import mavutil

G = 9.79       # m/s^2, South Florida
FIELD = 430    # mGauss, South Florida (WMM)


def main():
    dest = (os.environ.get('HOST', '10.43.0.42'), 14555)
    m = mavutil.mavlink_connection('udpin:0.0.0.0:14553', source_system=254, source_component=190)
    send = lambda x: m.port.sendto(x.pack(m.mav), dest)
    ids = {'SCALED_IMU2': 116, 'SCALED_IMU3': 129, 'RAW_IMU': 27, 'ATTITUDE': 30, 'DISTANCE_SENSOR': 132,
           'OPTICAL_FLOW': 100, 'EKF_STATUS_REPORT': 193, 'SYS_STATUS': 1, 'VIBRATION': 241, 'SCALED_PRESSURE': 29,
           'LOCAL_POSITION_NED': 32, 'RC_CHANNELS': 65}
    data = {k: [] for k in ids}
    send(m.mav.heartbeat_encode(6, 8, 0, 0, 0))
    for i in ids.values():
        send(m.mav.command_long_encode(1, 1, 511, 0, i, 100000, 0, 0, 0, 0, 0))   # SET_MESSAGE_INTERVAL 10 Hz
        time.sleep(0.05)
    t0 = last = time.time()
    while time.time() - t0 < 12:
        if time.time() - last > 1:
            last = time.time()
            send(m.mav.heartbeat_encode(6, 8, 0, 0, 0))
        x = m.recv_match(type=list(ids), blocking=True, timeout=0.5)
        if x and x.get_srcSystem() == 1:
            data[x.get_type()].append(x)
    for i in ids.values():
        send(m.mav.command_long_encode(1, 1, 511, 0, i, 0, 0, 0, 0, 0, 0))        # back to default rates
    bad = 0

    def line(ok, name, text):
        nonlocal bad
        bad += not ok
        print(f'{"OK   " if ok else "CHECK"} {name:16s} {text}')

    for name, label in (('RAW_IMU', 'IMU 1'), ('SCALED_IMU2', 'IMU 2')):
        d = data[name]
        if not d:
            line(False, label, 'no data'); continue
        a = [math.sqrt(x.xacc**2 + x.yacc**2 + x.zacc**2) * 9.80665e-3 for x in d]
        line(abs(st.mean(a) - G) < 0.15, label + ' accel', f'{st.mean(a):.2f} m/s^2 (want {G} +-0.15)')
        g = [math.degrees(max(abs(x.xgyro), abs(x.ygyro), abs(x.zgyro)) * 1e-3) for x in d]
        line(st.mean(g) < 0.5, label + ' gyro', f'{st.mean(g):.2f} deg/s at rest (want < 0.5)')
    att = data['ATTITUDE']
    if att:
        r, p = (math.degrees(st.mean(getattr(x, k) for x in att)) for k in ('roll', 'pitch'))
        line(abs(r) < 1.5 and abs(p) < 1.5, 'level', f'roll {r:+.1f}, pitch {p:+.1f} deg (want within 1.5 on a level floor)')
        yaw = [x.yaw for x in att]
        line(abs(math.remainder(yaw[-1] - yaw[0], 2 * math.pi)) < math.radians(1), 'heading steady',
             f'{math.degrees(yaw[-1]) % 360:.1f} deg, moved {math.degrees(math.remainder(yaw[-1] - yaw[0], 2 * math.pi)):+.2f} in 12 s')
    head = []
    for name, label in (('RAW_IMU', 'compass 1'), ('SCALED_IMU2', 'compass 2'), ('SCALED_IMU3', 'compass 3')):
        d = [x for x in data[name] if x.xmag or x.ymag or x.zmag]
        if not d or not att:
            print(f'      {label:16s} no data'); continue
        x, y, z = (st.mean(getattr(q, k) for q in d) for k in ('xmag', 'ymag', 'zmag'))
        f = math.sqrt(x * x + y * y + z * z)
        ro, pi = (st.mean(getattr(q, k) for q in att) for k in ('roll', 'pitch'))
        hx = x * math.cos(pi) + y * math.sin(ro) * math.sin(pi) + z * math.cos(ro) * math.sin(pi)
        hy = y * math.cos(ro) - z * math.sin(ro)
        h = math.degrees(math.atan2(-hy, hx)) % 360
        head.append(h)
        line(0.75 * FIELD < f < 1.25 * FIELD, label, f'field {f:.0f} mG (want {FIELD} +-25 %), heading {h:.0f} deg')
    if len(head) > 1:
        dh = max(abs(math.remainder(a - b, 360)) for a in head for b in head)
        line(dh < 15, 'compasses agree', f'{dh:.0f} deg apart (want < 15)')
    for name, label, f in (('DISTANCE_SENSOR', 'rangefinder', lambda q: f'{q.current_distance / 100:.2f} m, {len(data["DISTANCE_SENSOR"])} readings, max {q.max_distance / 100:.1f} m'),
                           ('OPTICAL_FLOW', 'optical flow', lambda q: f'quality {q.quality}, {len(data["OPTICAL_FLOW"])} readings'),
                           ('VIBRATION', 'vibration', lambda q: f'{q.vibration_x:.1f} {q.vibration_y:.1f} {q.vibration_z:.1f}, clips {q.clipping_0} {q.clipping_1}'),
                           ('LOCAL_POSITION_NED', 'EKF height', lambda q: f'{-q.z:+.2f} m, vz {-q.vz:+.2f}'),
                           ('EKF_STATUS_REPORT', 'EKF', lambda q: f'flags {q.flags}, vel {q.velocity_variance:.2f} hgt {q.pos_vert_variance:.2f} mag {q.compass_variance:.2f} (want < 0.5)'),
                           ('RC_CHANNELS', 'radio', lambda q: f'{[getattr(q, f"chan{i}_raw") for i in range(1, 9)]}')):
        d = data[name]
        line(bool(d), label, f(d[-1]) if d else 'no data')
    s = data['SYS_STATUS']
    if s:
        q = s[-1]
        miss = q.onboard_control_sensors_enabled & ~q.onboard_control_sensors_health
        names = [k[len('MAV_SYS_STATUS_'):] for k, v in vars(mavutil.mavlink).items()
                 if k.startswith('MAV_SYS_STATUS_') and isinstance(v, int) and v and v & (v - 1) == 0 and miss & v]
        line(not miss, 'system health', 'all healthy' if not miss else 'unhealthy: ' + ', '.join(names))
        print(f'      battery          {q.voltage_battery / 1000:.2f} V')
    print(f'\n{bad} to check')
    sys.exit(bool(bad))


if __name__ == '__main__':
    main()
