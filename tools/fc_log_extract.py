#!/usr/bin/env python3
"""Turn an ArduPilot dataflash log (.bin, whole or a downloaded piece) into a readable CSV timeline
for reports and comparisons: 4 rows a second with height (rangefinder vs EKF), flow quality,
throttle, the RC switch channels, plus every mode change (with ArduPilot's reason), event, error
and flight-controller message.

    python3 tools/fc_log_extract.py log.bin out.csv
    python3 tools/fc_log_extract.py piece.bin out.csv --fmt-from start_of_any_log.bin

A piece downloaded from the middle of a log has no FMT (message format) records; --fmt-from
takes them from the start of another log of the same firmware (2026-12-09: log 10's first 400 kB).
The file is decoded in slices, so one unknown message type doesn't stop it.
Needs pymavlink (~/venv-ardupilot/bin/python3 on the laptop).
"""
import argparse
import csv
import os
import tempfile

from pymavlink import DFReader

MODES = {0: 'STABILIZE', 2: 'ALT_HOLD', 3: 'AUTO', 4: 'GUIDED', 5: 'LOITER', 6: 'RTL', 9: 'LAND'}
REASONS = {0: 'unknown', 1: 'RC switch (pilot)', 2: 'GCS command (Pi / QGC)', 3: 'radio failsafe',
           4: 'battery failsafe', 5: 'GCS failsafe', 6: 'EKF failsafe', 10: 'fence breach',
           18: 'scripting (Pi watchdog)'}
EVENTS = {10: 'ARMED', 11: 'DISARMED', 15: 'AUTO_ARMED', 17: 'LAND_COMPLETE_MAYBE',
          18: 'LAND_COMPLETE', 28: 'NOT_LANDED', 54: 'MOTORS_EMERGENCY_STOPPED',
          56: 'MOTORS_INTERLOCK_DISABLED', 57: 'MOTORS_INTERLOCK_ENABLED', 60: 'EKF_ALT_RESET'}


def fmt_records(path):
    """Raw FMT records (message id 128, 89 bytes) from the start of a log."""
    data = open(path, 'rb').read()
    out, i = bytearray(), 0
    while i < len(data) - 3:
        if data[i] == 0xA3 and data[i + 1] == 0x95 and data[i + 2] == 0x80:
            out += data[i:i + 89]
            i += 89
        else:
            i += 1
    return bytes(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('out_csv')
    ap.add_argument('--fmt-from', help='a log start with FMT records (for pieces)')
    a = ap.parse_args()
    data = open(a.log, 'rb').read()
    fmt = fmt_records(a.fmt_from) if a.fmt_from else b''
    rows, events = {}, {}     # events: {(time, text): text}; several can share a time stamp
    tmp = tempfile.NamedTemporaryFile(suffix='.bin', delete=False).name
    step = 120000
    for start in range(0, len(data), step):
        open(tmp, 'wb').write(fmt + data[start:start + step + 30000])
        r = DFReader.DFReader_binary(tmp, zero_time_base=False)
        last = {}
        while True:
            try:
                m = r.recv_match(type=['EV', 'MODE', 'ERR', 'MSG', 'XKF4', 'OF', 'RFND', 'CTUN', 'RCIN'])
            except Exception:
                break
            if m is None:
                break
            t = m.TimeUS / 1e6
            ty = m.get_type()
            if ty == 'MODE':
                e = (f'MODE {MODES.get(m.ModeNum, m.ModeNum)} '
                                       f'({REASONS.get(m.Rsn, m.Rsn)})')
                events[(round(t, 3), e)] = e
            elif ty == 'EV':
                e = f'EVENT {EVENTS.get(m.Id, m.Id)}'
                events[(round(t, 3), e)] = e
            elif ty == 'ERR':
                e = f'ERROR subsystem {m.Subsys} code {m.ECode}'
                events[(round(t, 3), e)] = e
            elif ty == 'MSG':
                e = f'FC: {m.Message}'
                events[(round(t, 3), e)] = e
            elif ty == 'OF':
                last['flow_qual'] = m.Qual
            elif ty == 'RFND':
                last['rangefinder_m'] = round(m.Dist, 2)
            elif ty == 'CTUN':
                last.update(ekf_alt_m=round(m.Alt, 2), target_alt_m=round(m.DAlt, 2),
                            throttle_out=round(m.ThO, 3))
            elif ty == 'RCIN':
                last.update(thr_in=m.C3, ch5=m.C5, ch6=m.C6, ch7=m.C7, ch8=m.C8)
            elif ty == 'XKF4' and getattr(m, 'C', 0) == 0:
                last.update(ekf_vel_var=round(m.SV, 2), ekf_pos_var=round(m.SP, 2),
                            ekf_hgt_var=round(m.SH, 2))
            k = round(t * 4) / 4
            if ty == 'CTUN' and k not in rows:
                rows[k] = dict(last)
    os.unlink(tmp)
    cols = ['rangefinder_m', 'ekf_alt_m', 'target_alt_m', 'throttle_out', 'flow_qual',
            'ekf_vel_var', 'ekf_pos_var', 'ekf_hgt_var', 'thr_in', 'ch5', 'ch6', 'ch7', 'ch8']
    with open(a.out_csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'event'] + cols)
        lines = [(k, '', rows[k]) for k in rows] + [(k[0], text, {}) for k, text in events.items()]
        for t, text, r in sorted(lines, key=lambda x: (x[0], x[1] == '')):
            w.writerow([f'{t:.3f}', text] + [r.get(c, '') for c in cols])
    print(f'{a.out_csv}: {len(rows)} samples, {len(events)} events')
    for (t, _), text in sorted(events.items()):
        print(f'  {t:9.2f}  {text}')


if __name__ == '__main__':
    main()
