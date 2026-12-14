#!/usr/bin/env python3
"""Fly every real-drone stage and every failsafe in the sim, with the T27's settings and sensor
errors, and judge them by Gazebo's true position (not the drone's own estimate).

    python3 tools/sim_test_suite.py                  # everything, ~25 min
    python3 tools/sim_test_suite.py s2 s4 radio      # only these
    FLOW_ERR=50 python3 tools/sim_test_suite.py ...  # flow sensor 5 % high (default 20 = 2 %)
    WIND=2.5 python3 tools/sim_test_suite.py ...     # mean wind, m/s, plus gusts

Starts a fresh headless sim per group. Results: logs/suite_<time>/ and a summary table.
"""
import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_experiment import ROOT, sim_processes, start_sim, stop_sim   # noqa: E402

CFG = f'{ROOT}/ros2_ws/src/drone_mission/config/mission_indoor.yaml'
HELLO = ('hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 -p ekf_source_set:=2 '
         '-p heading_frame:=true -p check_range_height:=true')
MARKER = f'marker_approach --ros-args --params-file {CFG} -p image_topic:=/camera/image'
WP = f'waypoint_navigator --ros-args --params-file {CFG}'
FULL = f'mission --ros-args --params-file {CFG} -p image_topic:=/camera/image'
WIND = float(os.environ.get('WIND', 0))   # m/s
SQUARE = [(1.5, 0), (1.5, 1.5), (0, 1.5), (0, 0)]


def rows(path):
    return [r for r in csv.DictReader(open(path)) if r['gt_x']]


def true_frame(rs):
    """Gazebo position -> metres forward/left/up of the arming spot."""
    f = lambda r, k: float(r[k])
    a = rs[0]
    qx, qy, qz, qw = (f(a, k) for k in ('gt_qx', 'gt_qy', 'gt_qz', 'gt_qw'))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    c, s = math.cos(yaw), math.sin(yaw)

    def conv(r):
        dx, dy = f(r, 'gt_x') - f(a, 'gt_x'), f(r, 'gt_y') - f(a, 'gt_y')
        return c * dx + s * dy, -s * dx + c * dy, f(r, 'gt_z') - f(a, 'gt_z')
    return conv


class Veh:
    """Direct MAVLink to SITL for injecting faults and watching the mode."""
    def __init__(self):
        from pymavlink import mavutil
        self.m = mavutil.mavlink_connection('udpin:127.0.0.1:14550', source_system=255)   # 255 = SYSID_MYGCS: stick() needs it
        if self.m.wait_heartbeat(timeout=30) is None:
            raise RuntimeError('no SITL heartbeat on 14550')
        self.mode, self.armed, self.modes, self.texts = '', False, [], []
        self.throttle, self.t_stick = None, 0.0

    def set_origin(self):
        """What tools/preflight.sh does on the drone. Without an EKF origin ArduPilot's EKF failsafe is
        off (ekf_check() returns at once), so the sim must have one to test it."""
        for _ in range(3):
            self.m.mav.set_gps_global_origin_send(1, 263700000, -801000000, 0)
            self.poll(1)
        self.m.mav.command_long_send(1, 1, 179, 0, 1, 0, 0, 0, 0, 0, 0)   # DO_SET_HOME, current position
        self.poll(1)

    def poll(self, seconds=0.0):
        end = time.time() + seconds
        while True:
            if self.throttle and time.time() - self.t_stick > 0.2:
                self.t_stick = time.time()
                self.m.mav.rc_channels_override_send(1, 1, 65535, 65535, self.throttle, *[65535] * 5)
            x = self.m.recv_match(type=['HEARTBEAT', 'STATUSTEXT'], blocking=True, timeout=0.05)
            if x is not None and x.get_srcSystem() == 1:
                if x.get_type() == 'STATUSTEXT':
                    self.texts.append(x.text)
                elif x.get_srcComponent() == 1:
                    mode = {0: 'STABILIZE', 2: 'ALT_HOLD', 4: 'GUIDED', 5: 'LOITER', 9: 'LAND'}.get(x.custom_mode, str(x.custom_mode))
                    if mode != self.mode:
                        self.modes.append(mode)
                    self.mode, self.armed = mode, bool(x.base_mode & 128)
            if time.time() >= end and x is None:
                return

    def param(self, name, value):
        for _ in range(3):
            self.m.mav.param_set_send(1, 1, name.encode(), float(value), 9)
            r = self.m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
            if r and r.param_id == name:
                return
            time.sleep(0.2)

    def stick(self, pwm):
        """Throttle stick (SITL's own RC input is fixed at 1000): override channel 3 only, resent by poll()."""
        self.throttle = pwm

    def set_mode(self, num):
        self.m.mav.set_mode_send(1, 1, num)


def env_cmd(cmd):
    return ['bash', '-c', f'source "{ROOT}/setup/env.sh" && exec {cmd}']


def burst(p):
    """Several stop signals within a few ms: the second must not stop the LAND request (2026-12-13)."""
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGTERM, signal.SIGINT):
        os.killpg(p.pid, sig)
        time.sleep(0.002)


def true_z():
    t = subprocess.run(env_cmd('gz topic -e -n 1 -t /model/iris_fwd_cam/pose'), capture_output=True, text=True,
                       timeout=20).stdout
    return float(re.search(r'position \{[^}]*z: (\S+)', t).group(1)) - 0.195


def carry_back():
    """Put the drone back on the takeoff spot, nose as it landed, like between real flights. Otherwise
    each run starts where the last one landed and soon flies into the marker board."""
    pose = subprocess.run(env_cmd('gz topic -e -n 1 -t /model/iris_fwd_cam/pose'), capture_output=True,
                          text=True, timeout=20).stdout
    q = {k: 0.0 for k in 'xyzw'}
    q.update({k: float(v) for k, v in re.findall(r'(\w): (\S+)', pose.split('orientation')[1].split('}')[0])})
    yaw = math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']), 1 - 2 * (q['y'] ** 2 + q['z'] ** 2))
    req = (f'name: "iris_fwd_cam", position: {{x: 0, y: 0, z: 0.2}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    res = subprocess.run(env_cmd("gz service -s /world/aruco_world/set_pose --reqtype gz.msgs.Pose "
                                 f"--reptype gz.msgs.Boolean --timeout 5000 --req '{req}'"),
                         capture_output=True, text=True, timeout=20)
    if 'true' not in res.stdout:
        print('      could not move the drone back:', res.stdout, res.stderr)


def fly(out, name, node, veh, inject=None, when=None, restore=None, timeout=240, hover=0):
    """Run one node; when(veh, elapsed_airborne) -> True triggers inject once. Returns (exit, text, log rows, veh)."""
    d = f'{out}/{name}'
    os.makedirs(d, exist_ok=True)
    veh.poll(0.2)
    veh.modes, veh.texts = [veh.mode], []
    with open(f'{d}/out.txt', 'w') as f:
        p = subprocess.Popen(env_cmd(f'ros2 run drone_mission {node} -p timeout_scale:=1.0 -p log_dir:={d}'),
                             stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    t0, air, done = time.time(), None, False
    while p.poll() is None and time.time() - t0 < timeout:
        veh.poll(0.1)
        if air is None and veh.armed:
            air = time.time()
        if inject and not done and air and time.time() - air > when:
            inject(veh, p)
            done = True
            t_inj = time.time()
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGTERM)
    held = []
    if hover:                               # the pilot holds it, then lands it
        for _ in range(hover):
            veh.poll(1)
            held.append(true_z())
        veh.stick(1300)                     # stick a little down, like a pilot landing ...
        t1 = time.time()
        while true_z() > 0.05 and time.time() - t1 < 20:
            veh.poll(0.3)
        veh.stick(1000)                     # ... then fully down on the ground: ArduPilot disarms itself
    t1 = time.time()                        # let it finish landing
    while veh.armed and time.time() - t1 < 40:
        veh.poll(0.3)
    landed = not veh.armed
    if restore:
        restore(veh)
        veh.poll(3)
    csvs = [x for x in sorted(os.listdir(d)) if x.endswith('.csv')]
    rs = rows(f'{d}/{csvs[-1]}') if csvs else []
    summary = json.load(open(f'{d}/{csvs[-1][:-4]}.json')) if csvs else {}
    return {'exit': p.returncode, 'text': open(f'{d}/out.txt').read(), 'rows': rs, 'json': summary,
            'held': held, 'landed': landed, 'modes': list(veh.modes), 'fc': list(veh.texts),
            'delay': round(t1 - t_inj, 1) if done else None}


# --- judges: each returns (ok, text) ---
def min_height(r):
    """Lowest true height between takeoff and LAND (the search used to sink to the floor)."""
    c = true_frame(r['rows'])
    z = [c(x)[2] for x in r['rows'] if x['phase'] not in ('arming', 'takeoff', 'land', 'landed')]
    return (min(z), max(z)) if z else (float('nan'),) * 2


def judge_s2(r):
    c = true_frame(r['rows'])
    end = c([x for x in r['rows'] if x['phase'] == 'takeoff'][-1])
    yaw = [float(x['yaw_deg']) for x in r['rows']]
    turn = max(abs(math.remainder(y - yaw[0], 360)) for y in yaw)
    ok = r['exit'] == 0 and abs(end[0] - 1) < 0.15 and abs(end[1]) < 0.15 and turn < 5
    return ok, f'flew {end[0]:.2f} m forward (want 1.00), {end[1]:+.2f} m sideways, turned {turn:.0f} deg'


def judge_square(r):
    c = true_frame(r['rows'])
    errs = []
    for i, w in enumerate(SQUARE, 1):
        leg = [x for x in r['rows'] if x['phase'] == 'waypoints' and x['waypoint'] == str(i)]
        if leg:
            p = c(leg[-1])
            errs.append(math.hypot(p[0] - w[0], p[1] - w[1]))
    lo, hi = min_height(r)
    ok = r['exit'] == 0 and len(errs) == 4 and max(errs) < 0.3 and lo > 0.6 and hi < 1.6
    return ok, 'true corner errors ' + ' '.join(f'{e:.2f}' for e in errs) + f' m, height {lo:.2f}-{hi:.2f} m'


def judge_marker(r):
    h = r['json'].get('hold', {})
    lo, hi = min_height(r)
    m = r['json'].get('true_marker')
    last = [x for x in r['rows'] if x['phase'] == 'hold']
    dist = None
    if m and last:
        x = last[-1]
        qx, qy, qz, qw = (float(x[k]) for k in ('gt_qx', 'gt_qy', 'gt_qz', 'gt_qw'))
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        cx, cy = float(x['gt_x']) + 0.15 * math.cos(yaw), float(x['gt_y']) + 0.15 * math.sin(yaw)
        dist = math.hypot(m['x'] - cx, m['y'] - cy)
    want = h.get('target_range', 0)
    ok = r['exit'] == 0 and dist is not None and abs(dist - want) < 0.15 and lo > 0.6 and hi < 1.8
    return ok, f'held at {dist or float("nan"):.2f} m true (want {want}), height {lo:.2f}-{hi:.2f} m'


def judge_full(r):
    a, ta = judge_square({**r, 'exit': 0})
    b, tb = judge_marker(r)
    return a and b, ta + '; ' + tb


def judge_lands(expect_mode, *words):
    def j(r):
        text = r['text'] + '\n'.join(r['fc'])
        said = [w for w in words if w.lower() in text.lower()]
        ok = expect_mode in r['modes'] and r['landed'] and r['exit'] != 0 and len(said) == len(words)
        return ok, f'modes {" > ".join(r["modes"])}, ended in {r["delay"]} s, landed {r["landed"]}' + \
            ('' if len(said) == len(words) else f', MISSING text {set(words) - set(said)}')
    return j


def judge_takeover(r):
    z = r['held']
    ok = 'LOITER' in r['modes'] and r['landed'] and 'PILOT TAKEOVER' in r['text'] and min(z) > 0.7 and max(z) < 1.5
    return ok, f'modes {" > ".join(r["modes"])}, height held by the pilot {min(z):.2f}-{max(z):.2f} m, landed {r["landed"]}'


def judge_crash(r):
    said = [t for t in r['fc'] if 'Crash' in t]
    return bool(said) and r['landed'], f'landed/disarmed {r["landed"]}, flight controller said: {said or "nothing"}'


def judge_lost(r):
    """Position lost: must land, and not far from where it was."""
    c = true_frame(r['rows'])
    far = max(math.hypot(*c(x)[:2]) for x in r['rows'])
    why = [t for t in r['fc'] + r['text'].splitlines() if 'EKF Failsafe' in t or 'POSITION LOST' in t]
    return (r['landed'] and 'LAND' in r['modes'] and far < 5,
            f'modes {" > ".join(r["modes"])}, landed {r["landed"]}, furthest {far:.1f} m from takeoff; '
            f'{why[0][-90:] if why else "no reason given"}')


def hb(rate):
    return lambda v, p=None: subprocess.run(env_cmd(f'ros2 param set /mavros/sys heartbeat_rate {rate}'),
                                            capture_output=True)


def P(name, value):
    return lambda v, p=None: v.param(name, value)


TESTS = {   # name: (group, description, node, judge, fly kwargs)
    's2': ('A', 'stage 2: 1 m forward', HELLO, judge_s2, {}),
    's3a': ('A', 'stage 3: marker, hold 1.5 m', MARKER + ' -p target_range:=1.5', judge_marker, {}),
    's3b': ('A', 'stage 3: marker, hold 1.0 m', MARKER + ' -p target_range:=1.0', judge_marker, {}),
    's5': ('B', 'stage 5: full mission', FULL, judge_full, {}),
    's5_2': ('B', 'stage 5 again, same power-up', FULL, judge_full, {}),
    's4': ('B', 'stage 4: 1.5 m square', WP, judge_square, {}),   # last: it ends facing away from the marker
    # Throttle stick in the middle, as docs/flight_day.md tells the pilot: it must hold its height.
    'takeover': ('C', 'pilot takes over, stick middle', WP, judge_takeover,
                 dict(when=9, inject=lambda v, p: (v.stick(1500), v.set_mode(5)),
                      restore=lambda v: v.stick(None), hover=8)),
    # Stick left down: it comes down by itself (PILOT_SPEED_DN), and must not tip over.
    'stick_down': ('F', 'pilot takes over, stick DOWN', WP, judge_lands('LOITER', 'PILOT TAKEOVER'),
                   dict(when=9, inject=lambda v, p: v.set_mode(5), restore=lambda v: v.set_mode(9))),
    # One motor stops (a lost prop): it tips over and falls; the other motors must stop by themselves.
    'crash': ('G', 'a motor stops, tips over', WP, judge_crash,
              dict(when=9, inject=lambda v, p: (v.param('SIM_ENGINE_MUL', 0), v.param('SIM_ENGINE_FAIL', 1)),
                   restore=P('SIM_ENGINE_FAIL', 0))),
    'stop': ('C', 'fly stop mid-leg, burst of signals', WP, judge_lands('LAND', 'switching to LAND'),
             dict(when=9, inject=lambda v, p: burst(p))),
    'pi_dead': ('C', 'Pi heartbeat lost mid-flight', WP, judge_lands('LAND', 'no Pi heartbeat'),
                dict(when=9, inject=hb('0.0'), restore=hb('1.0'))),
    'radio': ('C', 'radio lost mid-flight', WP, judge_lands('LAND', 'Radio Failsafe'),
              dict(when=9, inject=P('SIM_RC_FAIL', 1), restore=P('SIM_RC_FAIL', 0))),
    'battery': ('C', 'low battery mid-flight', WP, judge_lands('LAND', 'battery'),
                dict(when=9, inject=P('SIM_BATT_VOLTAGE', 10.0), restore=P('SIM_BATT_VOLTAGE', 12.6))),
    'no_marker': ('D', 'marker never found', MARKER + ' -p marker_id:=7', judge_lands('LAND', 'marker not found'),
                  {}),
    'fence': ('D', 'sent above the 2.5 m fence', HELLO.replace('altitude:=1.0', 'altitude:=3.2'),
              judge_lands('LAND', 'fence'), {}),
    'flow_dead': ('D', 'optical flow dies mid-flight', WP, judge_lost,
                  dict(when=9, inject=P('SIM_FLOW_ENABLE', 0), restore=P('SIM_FLOW_ENABLE', 1))),
    # the same without preflight's EKF origin: ArduPilot's failsafe is off, our program must land it
    'flow_noorg': ('E', 'optical flow dies, no preflight', WP, judge_lost,
                   dict(when=9, inject=P('SIM_FLOW_ENABLE', 0), restore=P('SIM_FLOW_ENABLE', 1))),
}


def main():
    names = sys.argv[1:] or list(TESTS)
    bad = [n for n in names if n not in TESTS]
    if bad:
        sys.exit(f'unknown tests {bad}; choose from {list(TESTS)}')
    if sim_processes():
        sys.exit('A sim is already running; stop it first')
    os.environ.setdefault('FLOW_ERR', '20')
    os.environ.setdefault('MARKER', '0 3.5 -0.3')
    out = f'{ROOT}/logs/suite_{datetime.now():%Y%m%d_%H%M%S}'
    os.makedirs(out)
    results = {}
    for g in dict.fromkeys(TESTS[n][0] for n in names):
        proc = start_sim(f'{out}/sim_{g}.out', False, t27=True)
        try:
            time.sleep(30)                        # SITL warm-up
            veh = Veh()
            if WIND:                              # blowing toward the north-east, with the world's gusts
                subprocess.run(env_cmd("gz topic -t /world/aruco_world/wind -m gz.msgs.Wind -p 'linear_velocity: "
                                       f"{{x: {WIND * 0.7:.2f}, y: {WIND * 0.7:.2f}}}, enable_wind: true'"), check=True)
            if g != 'E':
                veh.set_origin()
            for i, n in enumerate([n for n in names if TESTS[n][0] == g]):
                _, desc, node, judge, kw = TESTS[n]
                if i:
                    carry_back()
                    veh.poll(5)
                r = fly(out, n, node, veh, **kw)
                try:
                    ok, text = judge(r)
                except Exception as e:            # no log rows etc.: the run never flew
                    ok, text = False, f'{type(e).__name__} {e}: ' + ' / '.join(r['text'].strip().splitlines()[-2:])[-200:]
                results[n] = ok
                print(f'{"PASS" if ok else "FAIL"}  {n:10s} {desc}: {text}', flush=True)
                if veh.armed:
                    print('      still armed after the test: restarting the sim is needed, skipping the rest of the group')
                    break
        finally:
            stop_sim(proc)
    print(f'\n{sum(results.values())} of {len(names)} passed  ({out})')
    sys.exit(0 if len(results) == len(names) and all(results.values()) else 1)


if __name__ == '__main__':
    main()
