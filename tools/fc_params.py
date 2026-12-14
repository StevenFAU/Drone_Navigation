#!/usr/bin/env python3
"""Back up, read or set flight-controller parameters through MAVROS's ground-station port on the Pi.

    ~/venv-ardupilot/bin/python3 tools/fc_params.py backup robot/backup/t27_params_YYYY-MM-DD.parm
    ~/venv-ardupilot/bin/python3 tools/fc_params.py get RNGFND1_MAX_CM FLOW_FYSCALER
    ~/venv-ardupilot/bin/python3 tools/fc_params.py set RNGFND1_MAX_CM=600 FLOW_FYSCALER=-115
HOST=10.42.0.1 in front for the drone's Wi-Fi (default 10.43.0.42, cable). Refuses to set while armed.
"""
import os
import sys
import time

from pymavlink import mavutil


class Link:
    def __init__(self):
        self.dest = (os.environ.get('HOST', '10.43.0.42'), 14555)
        self.m = mavutil.mavlink_connection('udpin:0.0.0.0:14553', source_system=254, source_component=190)

    def send(self, msg):
        self.m.port.sendto(self.m.mav.heartbeat_encode(6, 8, 0, 0, 0).pack(self.m.mav), self.dest)
        self.m.port.sendto(msg.pack(self.m.mav), self.dest)

    def armed(self):
        t0 = time.time()
        while time.time() - t0 < 8:
            self.send(self.m.mav.heartbeat_encode(6, 8, 0, 0, 0))
            hb = self.m.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if hb and hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
                return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        sys.exit('no heartbeat from the flight controller')

    def get(self, name):
        for _ in range(5):
            self.send(self.m.mav.param_request_read_encode(1, 1, name.encode(), -1))
            t0 = time.time()
            while time.time() - t0 < 1.0:
                p = self.m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
                if p and p.param_id == name:
                    return p
        return None

    def backup(self, path):
        self.send(self.m.mav.param_request_list_encode(1, 1))
        got, total, last = {}, None, time.time()
        while time.time() - last < 4 and (total is None or len(got) < total):
            p = self.m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
            if p:
                last, total = time.time(), p.param_count
                if p.param_index < 65535:
                    got[p.param_index] = (p.param_id, p.param_value)
        for i in [i for i in range(total or 0) if i not in got]:
            for _ in range(5):
                self.send(self.m.mav.param_request_read_encode(1, 1, b'', i))
                p = self.m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
                if p and p.param_index == i:
                    got[i] = (p.param_id, p.param_value)
                    break
        with open(path, 'w') as f:
            f.writelines(f'{n},{v:g}\n' for n, v in sorted(got.values()))
        print(f'{len(got)} of {total} parameters -> {path}')


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in ('backup', 'get', 'set'):
        sys.exit(__doc__)
    link, cmd, args = Link(), sys.argv[1], sys.argv[2:]
    if cmd == 'backup':
        link.backup(args[0])
    elif cmd == 'get':
        for n in args:
            p = link.get(n)
            print(n, 'no reply' if p is None else f'{p.param_value:g}')
    else:
        if link.armed():
            sys.exit('the drone is ARMED: not changing parameters')
        bad = 0
        for a in args:
            n, v = a.split('=')
            old = link.get(n)
            if old is None:
                print(n, 'does not exist / no reply'); bad += 1; continue
            link.send(link.m.mav.param_set_encode(1, 1, n.encode(), float(v), old.param_type))
            time.sleep(0.5)
            new = link.get(n)
            ok = new is not None and abs(new.param_value - float(v)) < 1e-4 * max(1, abs(float(v)))
            bad += not ok
            print(f'{n}: {old.param_value:g} -> {new.param_value if new else float("nan"):g} {"OK" if ok else "FAILED"}')
        sys.exit(bool(bad))


if __name__ == '__main__':
    main()
