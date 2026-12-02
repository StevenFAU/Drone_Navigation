#!/usr/bin/env python3
"""Voice-guided switch map (props off): asks for one physical switch position at a time on the
Radiomaster Pocket and records which RC channel moved, its value, the flight mode and armed state.
Read-only from the laptop's side (streams tools/bench/rc_stream.py on the Pi). Log: switch_check.log.
"""
import os
import subprocess
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, 'switch_check.log')
CMD = ['ssh', 'group7@10.43.0.42',
       'cd ~/Drone_Navigation/robot && docker compose run --rm mission python3 /logs/rc_stream.py']
st = {'age': 999.0, 'ch': [0] * 8, 'mode': '-', 'armed': False}
log = open(LOG, 'a')
EKF = {1: 'EKF set 1, GPS', 2: 'EKF set 2, flow', 3: 'EKF set 3, flow'}

# (switch, [positions]); SA/SD last because one of them is probably the arm switch
STEPS = [('S B', ['away from you', 'middle', 'toward you', 'middle']),
         ('S C', ['away from you', 'middle', 'toward you', 'middle']),
         ('S A', ['away from you', 'toward you']),
         ('S D', ['away from you', 'toward you'])]


def note(s):
    line = time.strftime('%H:%M:%S ') + s
    print(line, flush=True)
    log.write(line + '\n')
    log.flush()


def say(t):
    note('SAY: ' + t)
    subprocess.run(['spd-say', '-r', '-10', '-w', t], stderr=subprocess.DEVNULL)


def reader(p):
    for line in p.stdout:
        f = line.split()
        if f and f[0] == 'RC' and len(f) >= 12:
            st.update(age=float(f[1]), ch=[int(x) for x in f[2:10]], mode=f[10], armed=f[11] == '1')


def level(v):
    return 'low' if v < 1300 else ('mid' if v <= 1700 else 'high')


def main():
    p = subprocess.Popen(CMD, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    threading.Thread(target=reader, args=(p,), daemon=True).start()
    t0 = time.time()
    while st['age'] > 0.5 and time.time() - t0 < 60:
        time.sleep(0.5)
    if st['age'] > 0.5:
        say('No radio data. Turn the radio on, then start again.')
        return
    say('Switch check. Props must be off. Left stick fully down. Hold the radio normally, sticks facing you.')
    results = []
    for sw, positions in STEPS:
        for pos in positions:
            before = list(st['ch'])
            say(f'Move switch {sw} to {pos}.' if pos == 'middle' else f'Flip switch {sw} {pos}.')
            time.sleep(3.5)
            after = list(st['ch'])
            moved = [(i + 1, after[i]) for i in range(4, 8) if abs(after[i] - before[i]) > 250]
            now = [(i + 1, after[i]) for i in range(4, 8)]
            desc = ', '.join(f'ch{c}={v}' for c, v in moved) or 'no channel changed'
            extra = f'mode {st["mode"]}, armed {st["armed"]}'
            note(f'{sw} {pos}: {desc} | ch5-8 now {now} | {extra}')
            results.append((sw, pos, moved, st['mode'], st['armed']))
            spoken = []
            for c, v in moved:
                if c == 6:
                    spoken.append(EKF[1 if v < 1300 else (2 if v <= 1700 else 3)])
                elif c == 7:
                    spoken.append('mode ' + st['mode'].replace('_', ' '))
                elif c == 5:
                    spoken.append('arm switch ' + ('armed' if st['armed'] else level(v)))
                else:
                    spoken.append(f'channel {c} {level(v)}')
            say(', '.join(spoken) if spoken else 'nothing changed')
            if st['armed']:
                say('Armed. Flip it back toward you to disarm.')
                while st['armed']:
                    time.sleep(0.3)
                say('Disarmed.')
    note('SUMMARY ' + ' | '.join(f'{sw} {pos}: ' + (','.join(f'ch{c}={v}' for c, v in m) or '-') +
                                 f' {mode}{" ARMED" if armed else ""}' for sw, pos, m, mode, armed in results))
    say('Switch check finished. Put S B and S C in the middle.')
    p.terminate()


if __name__ == '__main__':
    main()
