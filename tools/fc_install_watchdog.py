#!/usr/bin/env python3
"""Install the Pi watchdog Lua script on the T27's flight controller (one time).

Plug a USB-C cable from the laptop into the flight controller (the drone battery can stay in;
props OFF), wait ~15 s (Ubuntu's ModemManager probes new serial ports first), then:

    source ~/venv-ardupilot/bin/activate
    python3 tools/fc_install_watchdog.py                  # default /dev/ttyACM0

It uploads robot/fc_scripts/pi_watchdog.lua to the SD card as APM/scripts/pi_watchdog.lua,
reads it back to check it, sets SCR_ENABLE 1 and reboots the flight controller. After the reboot,
check from the Pi that it runs (MAVROS logs the FC's messages):

    ssh group7@10.43.0.42 'docker logs --since 2m dn_mavros 2>&1 | grep PiWD'
    # -> "FCU: PiWD: running" and "FCU: PiWD: Pi heartbeat seen (sys 1 comp 191)"

Other links: --device tcp:127.0.0.1:5762 (SITL), --remote-dir scripts (SITL's folder).
"""
import argparse
import os
import sys
import tempfile
import time

from pymavlink import mavutil
from pymavlink.mavftp import MAVFTP, FtpError

HERE = os.path.dirname(os.path.abspath(__file__))
LOCAL = os.path.join(HERE, '..', 'robot', 'fc_scripts', 'pi_watchdog.lua')


def ok(ret):
    return ret.error_code == FtpError.Success


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--device', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--remote-dir', default='APM/scripts')
    ap.add_argument('--no-reboot', action='store_true')
    a = ap.parse_args()

    remote = a.remote_dir.rstrip('/') + '/pi_watchdog.lua'
    data = open(LOCAL, 'rb').read()

    print(f'connecting to {a.device} ...')
    m = mavutil.mavlink_connection(a.device, baud=a.baud, source_system=255, source_component=190)
    hb = m.wait_heartbeat(timeout=20)
    if hb is None:
        sys.exit('no heartbeat from the flight controller (cable? wait 15 s after plugging in?)')
    print(f'flight controller sys {m.target_system} comp {m.target_component}')

    ftp = MAVFTP(m, m.target_system, m.target_component)
    ret = ftp.cmd_mkdir([a.remote_dir])  # fails harmlessly if it exists
    if not ok(ret) and ret.error_code != FtpError.FileExists:
        print(f'mkdir {a.remote_dir}: {ret.error_code} (continuing; it may already exist)')

    print(f'uploading {len(data)} bytes -> {remote}')
    ftp.cmd_put([LOCAL, remote])
    ret = ftp.process_ftp_reply('CreateFile', timeout=60)
    if not ok(ret):
        ret.display_message()
        sys.exit('upload failed: is there an SD card in the flight controller?')

    with tempfile.TemporaryDirectory() as d:
        back = os.path.join(d, 'back.lua')
        ftp.cmd_get([remote, back])
        ret = ftp.process_ftp_reply('OpenFileRO', timeout=60)
        if not ok(ret) or open(back, 'rb').read() != data:
            sys.exit('read-back check FAILED: the file on the SD card differs')
    print('read-back check OK')

    m.mav.param_set_send(m.target_system, m.target_component, b'SCR_ENABLE', 1,
                         mavutil.mavlink.MAV_PARAM_TYPE_INT8)
    t0 = time.time()
    while time.time() - t0 < 5:
        p = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if p and p.param_id == 'SCR_ENABLE':
            print(f'SCR_ENABLE = {p.param_value:g}')
            break
    else:
        sys.exit('SCR_ENABLE not confirmed')

    if a.no_reboot:
        print('done (no reboot: reboot the flight controller to start the script)')
        return
    print('rebooting the flight controller ...')
    m.reboot_autopilot()
    time.sleep(1)
    print('done. Check it runs (see the top of this file): docker logs dn_mavros | grep PiWD')


if __name__ == '__main__':
    main()
