#!/usr/bin/env python3
"""One-screen summary of run logs (CSV): how far the drone thinks it went and, in the sim, how far
it really went (Gazebo truth).      python3 tools/run_summary.py logs/hello_*.csv [...]"""
import csv
import math
import sys


def main():
    for path in sys.argv[1:]:
        rows = [r for r in csv.DictReader(open(path)) if r['x']]
        if not rows:
            print(path, 'empty')
            continue
        f = lambda r, k: float(r[k]) if r.get(k) else float('nan')
        a = rows[0]
        # true heading at the start (the estimate's heading can be off, e.g. compass declination in the sim)
        qx, qy, qz, qw = (f(a, k) for k in ('gt_qx', 'gt_qy', 'gt_qz', 'gt_qw'))
        yaw0 = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        print(f'== {path}: {f(rows[-1], "t"):.0f} s, last mode {rows[-1]["mode"]}')
        print(f'   {"phase":10s} {"t":>6s}  est fwd/left/up        true fwd/left/up       yaw change')
        ends = [(r, rows[i + 1]) for i, r in enumerate(rows[:-1])
                if rows[i + 1]['phase'] != r['phase'] or rows[i + 1]['waypoint'] != r['waypoint']]
        for r in [e[0] for e in ends] + [rows[-1]]:
            dx, dy = f(r, 'gt_x') - f(a, 'gt_x'), f(r, 'gt_y') - f(a, 'gt_y')
            c, s = math.cos(yaw0), math.sin(yaw0)
            true = (c * dx + s * dy, -s * dx + c * dy, f(r, 'gt_z') - f(a, 'gt_z'))
            dyaw = math.remainder(f(r, 'yaw_deg') - f(a, 'yaw_deg'), 360)
            name = r['phase'] + (f' {r["waypoint"]}' if r['waypoint'] != '0' else '')
            print(f'   {name:10s} {f(r, "t"):6.1f}  {f(r, "x"):+5.2f} {f(r, "y"):+5.2f} {f(r, "z"):+5.2f}      '
                  f'{true[0]:+5.2f} {true[1]:+5.2f} {true[2]:+5.2f}      {dyaw:+6.1f} deg')


if __name__ == '__main__':
    main()
