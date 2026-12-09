#!/usr/bin/env python3
"""Read-only: log every change of the switch channels (ch5 arm, ch6 EKF source, ch7 mode) in the
radio's RC_CHANNELS_OVERRIDE stream, gaps in the stream, and arming/mode changes. Used to find
what the ELRS link sends while it connects (2026-12-09: the drone armed by itself ~4.5 min after
power-up with SA in the armed position; ArduPilot arms only on a *change* of the arm switch).
Run in the mission container on the Pi:
    cd ~/Drone_Navigation/robot && docker compose run --rm mission python3 /tools/bench/rc_transitions.py 120
"""
import struct
import sys
import time

import rclpy
from mavros_msgs.msg import Mavlink, State
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Transitions(Node):
    def __init__(self):
        super().__init__('rc_transitions')
        self.t0 = time.time()
        self.last_ch = None
        self.last_rx = None
        self.count = 0
        self.state = None
        self.create_subscription(Mavlink, '/uas1/mavlink_source', self.on_msg, qos_profile_sensor_data)
        self.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data)

    def log(self, text):
        print(f'{time.time() - self.t0:7.2f} s  {text}', flush=True)

    def on_state(self, s):
        now = (s.armed, s.mode)
        if now != self.state:
            self.log(f'FC: {"ARMED" if s.armed else "disarmed"}, mode {s.mode}')
            self.state = now

    def on_msg(self, m):
        if m.msgid != 70:     # RC_CHANNELS_OVERRIDE: u16 chan1..8 first
            return
        raw = b''.join(struct.pack('<Q', w) for w in m.payload64) + bytes(64)
        ch = struct.unpack_from('<8H', raw, 0)
        now = time.time()
        if self.last_rx is not None and now - self.last_rx > 0.3:
            self.log(f'radio stream gap of {now - self.last_rx:.1f} s ended')
        self.last_rx = now
        self.count += 1
        sw = (ch[2], ch[4], ch[5], ch[6])
        if self.last_ch is None or any(abs(a - b) > 30 for a, b in zip(sw, self.last_ch)):
            first = ' (first message)' if self.last_ch is None else ''
            self.log(f'thr={ch[2]} ch5(SA)={ch[4]} ch6(SB)={ch[5]} ch7(SC)={ch[6]}{first}')
            self.last_ch = sw


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
    rclpy.init()
    n = Transitions()
    n.log(f'recording for {secs:.0f} s')
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.last_rx is not None and time.time() - n.last_rx > 1.0 and not getattr(n, '_gap_noted', False):
            n.log('radio stream stopped')
            n._gap_noted = True
        elif n.last_rx is not None and time.time() - n.last_rx <= 1.0:
            n._gap_noted = False
    n.log(f'done, {n.count} radio messages')


if __name__ == '__main__':
    main()
