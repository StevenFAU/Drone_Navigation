#!/usr/bin/env python3
"""Read the T27's flight-critical parameters live and compare them with what the flights need
(as of 2026-12-09: outdoors, no GPS, optical flow + 2 m rangefinder, kill on SA, arm on SD).

    ~/venv-ardupilot/bin/python3 tools/fc_param_check.py [host]     # default 10.43.0.42 (cable)

Talks to MAVROS's ground-station port (UDP 14555) on the Pi. Prints OK / CHECK per parameter.
"""
import sys
import time

from pymavlink import mavutil

# name: (expected value, why)
EXPECTED = {
    # failsafes: every automatic one lands
    'FS_THR_ENABLE': (3, 'radio lost -> LAND'),
    'FS_EKF_ACTION': (1, 'EKF failsafe -> LAND (was ALT_HOLD until 12-09)'),
    'FS_CRASH_CHECK': (1, 'tipped over -> motors off (was off until 12-13)'),
    'PILOT_SPEED_DN': (50, 'stick fully down = 0.5 m/s (was up to 2.5 until 12-13)'),
    'FS_GCS_ENABLE': (5, 'GCS failsafe -> LAND'),
    'FS_GCS_TIMEOUT': (5, 'Pi watchdog timeout, s'),
    'SCR_ENABLE': (1, 'runs the Pi watchdog (pi_watchdog.lua)'),
    'BATT_FS_LOW_ACT': (1, 'low battery -> LAND'),
    'BATT_FS_CRT_ACT': (1, 'critical battery -> LAND'),
    'BATT_ARM_VOLT': (14.8, 'no arming below 14.8 V'),
    'FENCE_ENABLE': (1, 'height fence on'),
    'FENCE_TYPE': (1, 'height only'),
    'FENCE_ALT_MAX': (2.5, 'm'),
    'FENCE_ACTION': (2, 'fence -> LAND'),
    # switches
    'FLTMODE_CH': (7, 'SC = flight mode'),
    'FLTMODE1': (5, 'SC away = LOITER'),
    'FLTMODE4': (2, 'SC middle = ALT_HOLD'),
    'FLTMODE6': (0, 'SC toward = STABILIZE'),
    'RC5_OPTION': (31, 'SA = motor kill switch'),
    'RC6_OPTION': (90, 'SB = EKF source set'),
    'RC8_OPTION': (153, 'SD = arm/disarm'),
    'RC_OPTIONS': (32, 'MAVLink RC overrides not ignored'),
    'RC_OVERRIDE_TIME': (3, 's'),
    'SYSID_MYGCS': (255, 'the radio sends as system 255'),
    # height / position without GPS
    'EK3_SRC2_POSXY': (0, 'set 2: no position source'),
    'EK3_SRC2_VELXY': (5, 'set 2: optical flow velocity'),
    'EK3_SRC2_POSZ': (2, 'set 2: rangefinder height'),
    'RNGFND1_MAX_CM': (600, 'MTF-02P range; 200 caused the 12-09 EKF failsafe and a 1.0 m height clamp'),
    'EK3_RNG_M_NSE': (0.2, 'height follows the rangefinder closely'),
    'FLOW_TYPE': (5, 'MicoAir MTF-02P'),
    'FLOW_FXSCALER': (-155, 'forward scale x the walk tests\' side/forward ratio, 12-13'),
    'FLOW_FYSCALER': (-115, 'from the marker flights: camera distance vs flow, 12-13'),
    # flying
    'MOT_THST_HOVER': (0.24, 'measured hover throttle 0.23-0.25 (was 0.688, learned on props-off runs)'),
    'MOT_HOVER_LEARN': (1, 'learn in flight, do not save (bench runs cannot change it)'),
    'WPNAV_SPEED': (100, 'cm/s'),
    'WPNAV_SPEED_UP': (100, 'cm/s'),
    'WPNAV_SPEED_DN': (75, 'cm/s'),
    'LAND_SPEED': (50, 'cm/s'),
    'DISARM_DELAY': (10, 's'),
    # logging
    'LOG_BACKEND_TYPE': (1, 'logs to the SD card'),
}


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else '10.43.0.42'
    m = mavutil.mavlink_connection('udpin:0.0.0.0:14553', source_system=254, source_component=190)
    dest = (host, 14555)
    got = {}
    for name in EXPECTED:
        for _ in range(4):
            m.port.sendto(m.mav.heartbeat_encode(6, 8, 0, 0, 0).pack(m.mav), dest)
            m.port.sendto(m.mav.param_request_read_encode(1, 1, name.encode(), -1).pack(m.mav), dest)
            t0 = time.time()
            while time.time() - t0 < 0.8 and name not in got:
                msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.2)
                if msg and msg.param_id == name:
                    got[name] = msg.param_value
            if name in got:
                break
    bad = 0
    for name, (want, why) in EXPECTED.items():
        have = got.get(name)
        ok = have is not None and abs(have - want) < 1e-3 + 1e-3 * abs(want)
        bad += not ok
        shown = 'no reply' if have is None else f'{have:g}'
        print(f'{"OK   " if ok else "CHECK"} {name:16s} {shown:>8s}  (want {want:g}: {why})')
    print(f'\n{len(EXPECTED) - bad} of {len(EXPECTED)} as expected' + ('' if not bad else f', {bad} to check'))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
