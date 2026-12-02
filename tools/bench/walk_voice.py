#!/usr/bin/env python3
"""Laptop side of the walk test while still on the cable: runs walk_log.py on the Pi and says the
distance moved (from the EKF) every 3 s, plus height and flow quality.
    python3 -I tools/bench/walk_voice.py [seconds]
"""
import subprocess
import sys
import time

secs = sys.argv[1] if len(sys.argv) > 1 else '120'
cmd = ['ssh', 'group7@10.43.0.42',
       f'cd ~/Drone_Navigation/robot && docker compose run --rm mission python3 /logs/walk_log.py {secs}']
p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
nxt = 0
for line in p.stdout:
    line = line.strip()
    if 'Container' in line:
        continue
    print(time.strftime('%H:%M:%S'), line, flush=True)
    if line.startswith('POS') and time.time() >= nxt:
        f = line.split()
        nxt = time.time() + 3
        subprocess.Popen(['spd-say', '-r', '-5', f'{float(f[2]):.1f} metres. Height {float(f[10]):.1f}. Flow {f[12]}'],
                         stderr=subprocess.DEVNULL)
