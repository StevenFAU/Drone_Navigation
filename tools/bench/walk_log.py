#!/usr/bin/env python3
"""Read-only walk test logger (runs on the Pi, mission container). Carry the drone (props off,
disarmed, EKF source set 2) at ~1 m and log what the EKF thinks: local position, rangefinder,
optical-flow quality, EKF flags, heading, at 10 Hz to /logs/walk_<time>.csv; prints a summary line every 0.5 s.
    python3 /logs/walk_log.py [seconds]
"""
import csv
import math
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import Mavlink
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Range


def payload(m):
    return b''.join(struct.pack('<Q', w) for w in m.payload64) + bytes(64)


class Walk(Node):
    def __init__(self):
        super().__init__('walk_log')
        self.pos, self.rng, self.flowq, self.flowr, self.ekf = None, float('nan'), -1, (0.0, 0.0), 0
        self.heading = float('nan')
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose, Q)
        self.create_subscription(Range, '/mavros/rangefinder_pub', lambda m: setattr(self, 'rng', m.range), Q)
        self.create_subscription(Mavlink, '/uas1/mavlink_source', self.on_mav, Q)

    def on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.pos = (p.x, p.y, p.z)
        # ENU yaw, converted to a compass-style heading (0 = North, 90 = East)
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.heading = (90.0 - yaw) % 360.0

    def on_mav(self, m):
        if m.msgid == 100:     # OPTICAL_FLOW
            p = payload(m)
            self.flowq = p[25]
            self.flowr = struct.unpack_from('<2f', p, 26)
        elif m.msgid == 193:   # EKF_STATUS_REPORT flags
            self.ekf = struct.unpack_from('<H', payload(m), 20)[0]


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 600
    rclpy.init()
    n = Walk()
    name = time.strftime('/logs/walk_%Y%m%d_%H%M%S.csv')
    f = open(name, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'x_east', 'y_north', 'z_up', 'range', 'flow_quality', 'flow_rate_x', 'flow_rate_y', 'ekf_flags', 'heading_deg'])
    print(f'logging to {name}', flush=True)
    t0, nxt_log, nxt_print, start = time.time(), 0.0, 0.0, None
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.02)
        now = time.time()
        if n.pos and now >= nxt_log:
            nxt_log = now + 0.1
            start = start or n.pos
            w.writerow([f'{now - t0:.2f}', *(f'{v:.3f}' for v in n.pos), f'{n.rng:.3f}', n.flowq,
                        f'{n.flowr[0]:.3f}', f'{n.flowr[1]:.3f}', n.ekf, f'{n.heading:.1f}'])
        if n.pos and start and now >= nxt_print:
            nxt_print = now + 0.5
            d = math.hypot(n.pos[0] - start[0], n.pos[1] - start[1])
            print(f'POS dist {d:.2f} x {n.pos[0]:.2f} y {n.pos[1]:.2f} z {n.pos[2]:.2f} '
                  f'range {n.rng:.2f} flowq {n.flowq} ekf 0x{n.ekf:04x} hdg {n.heading:.0f}', flush=True)
            f.flush()
    f.close()


if __name__ == '__main__':
    main()
