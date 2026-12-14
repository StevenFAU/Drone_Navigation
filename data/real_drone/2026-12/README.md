# T27 real-drone tests, December 2026: data and findings

Data for the report and for comparing future flights. Times in file names come from the Pi's
clock, which has no battery and runs behind after each power-up, so trust the order, not the
date. Flight-controller (FC) log times are seconds since that FC power-up.

## What is here

| Folder | What |
| --- | --- |
| `run_outputs/` | full console output of every `fly` run (`bench_*`, `s2_*`, `s3_*`, `s4_*`) |
| `pi_run_logs/` | the mission programs' own logs: `marker_*.csv/json` (stage 3), `waypoints_*.csv/json` (stage 4), 10 Hz position estimate, phase, mode, marker errors; also the 12-01 hallway `walk_*.csv` (optical-flow scale) and the camera calibration (`camera_final.yaml`) |
| `fc_log_extracts/` | readable timelines from the FC's dataflash logs, made with `tools/fc_log_extract.py`: rangefinder vs EKF height, flow quality, throttle, RC switch channels, and every mode change with ArduPilot's reason, event, error and FC message |
| `../large/` (not in git) | the raw FC log pieces (`fc_log_pieces/*.bin`) and stage 0 calibration / marker photos |
| `../../../robot/backup/t27_params_2026-12-09.parm` | all 1288 FC parameters as of 2026-12-09 |

Complete FC logs 10, 13, 14, 22, 30 (and 35, 36) are in `data/real_drone/large/fc_logs/` (copied
2026-12-09 with `tools/fc_get_logs.py`, ~56 kB/s over the Pi's serial line); their full timelines
are `fc_log_extracts/full_log*.csv`. The other logs are only on the FC's SD card (`APM/LOGS`;
reading the card directly is the fast way to get them all). Which log is which: a new log starts at the first arming after each power-up; the
drone was powered off between flights.

| FC log | Flight |
| --- | --- |
| 10 | 12-09 power-up that armed by itself (SA, the arm switch at the time, read armed) |
| 13 | bench run + stage 2 (`s2_205712`) |
| 14 | stage 3, 1.5 m, run 1 (`s3_210638`) |
| 22 | stage 3, 1.5 m, run 2 (`s3_211147`) |
| 30 | stage 4 (`s4_211801`) |
| 15-21, 23-29, 31-36 | small (0.1-0.9 MB): 15 s of logging after failed arm attempts while the kill / arm switches were re-assigned |

## Tests and results

| Date | Test | Result | Evidence |
| --- | --- | --- | --- |
| 12-07 | Pi watchdog: cut the Pi's heartbeat while armed in GUIDED (props off) | **pass**: `PiWD: no Pi heartbeat in GUIDED -> LAND`, motors stopped | `fly wdtest` output (chat), `robot/fc_scripts/pi_watchdog.lua` |
| 12-07 | Takeover with the SC switch during a run (props off) | **pass**: mode LOITER, program stopped | `run_outputs/bench_194350.txt` |
| 12-07 | `fly stop` during a run (props off) | **pass**: LAND | `run_outputs/bench_194532.txt` |
| 12-07 | Pi heat with camera + marker tracker + MAVROS, 6 min | **pass**: 46-48 C, no throttling, tracker ~10 fps | `tools/bench/load_test.py` (chat output) |
| 12-07 | QGC over cable and over the drone Wi-Fi; SSH + runs over Wi-Fi | **pass** | |
| 12-0x | Stage 2: take off to 1 m, 1 m forward, land | flew and landed; the drone's estimate said it reached the 1 m point (0.16 m off), observers saw **less than 1 m**: open, needs a taped run | `run_outputs/s2_205712.txt` (stage 2 had no run log then; it has one now) |
| 12-0x | Stage 3, hold 1.5 m from the marker, twice | **pass both**: mean range 1.461 m and 1.520 m, worst 1.53 / 1.54 m, lateral worst 0.13 m, 5 s hold | `run_outputs/s3_*.txt`, `pi_run_logs/marker_*.csv/json`, `fc_log_extracts/stage3*` |
| 12-09 | Stage 2 twice (1 m forward at 1 m), after the parameter fixes | flew and landed both times; drone's estimate: 1.04 / 1.05 m forward, landed 1.14 / 1.17 m forward with 0.23 / 0.77 m sideways drift while landing; observers: landed well past the 1 m mark (measurement pending) | `run_outputs/s2_1923*.txt`, `run_outputs/s2_1926*.txt`, `pi_run_logs/hello_20261210_*.csv` |
| 12-0x | Stage 4, 1.5 m square at 1.2 m (corner 2 at 1.4 m) | **stopped on the first leg** by the FC's EKF failsafe (see below), hard landing | `run_outputs/s4_211801.txt`, `pi_run_logs/waypoints_*`, `fc_log_extracts/stage4_log30.csv` |

## Findings

**Stage 4 stopped on an EKF failsafe, not a pilot takeover.** FC log 30: the rangefinder (the
height source, max 2.0 m) read 1.66 m at the end of the takeoff and 2.01-2.31 m on the first
leg, while the EKF height said 1.2-1.6 m. At 150.99 s: `EKF variance`, `MODE ALT_HOLD (EKF
failsafe)` (`FS_EKF_ACTION` was 2 = AltHold). The program saw the mode leave GUIDED and stopped.
With the throttle stick at the bottom, ALT_HOLD descended at full rate: rangefinder 2.14 m to
0.04 m in about 1.2 s. The kill switch was flipped after touchdown (153.59 s).
**Why the EKF height ran 0.4 m low (found 2026-12-13):** it armed while the estimate was still settling,
reading 0.72 m with the drone on the floor. The error stayed for the whole flight, so the drone flew at
1.7-2.2 m believing 1.2-1.6 m, past the 2 m rangefinder limit. The programs now refuse to arm until the
estimate stands still and agrees with the rangefinder.

**Why stage 2 flew short (12-09, FC log 37, analysed 2026-12-13).** The drone believed 1.04 / 1.05 m;
integrating its accelerometers gives 0.83-1.06 m, mostly near 0.9 m. No tape measurement was recorded.
1. The optical flow sensor reads about 9-15 % too far (flow x rangefinder against the camera's marker range,
   FC logs 14 and 22).
2. The nose turned 18-23 deg during each flight: the program kept sending back the measured heading as the
   target, so nothing held it.
The 0.23 / 0.77 m "sideways drift while landing" was the estimate wandering on the ground.

**The Pi saw the drone's position only ~3 times a second** in stages 3 and 4. QGroundControl,
connected over the cable and the Wi-Fi at once, kept re-sending its default telemetry rates
(position 3 Hz), and ArduPilot saved them (`SR2_*`).

**The drone armed by itself once (12-09, FC log 10)**: armed 267 s after power-up with the arm
switch (then SA, ch 5) reading armed. ArduPilot arms on a *change* of the arm switch, not its
position at the first radio read, so the trigger was most likely the radio link (re)starting.
Not fully explained; `tools/bench/rc_transitions.py` records switch changes for the next check.

**`MOT_THST_HOVER` (the saved hover-throttle estimate) is 0.688**, but the drone hovers at
0.23-0.25 throttle (median throttle output above 0.5 m: log 13 0.235, 14 0.245, 22 0.246, 30
0.230; the T27 team's value was 0.245). It was already 0.688 in every flight log, with
`MOT_HOVER_LEARN 2` (learn and save). Most likely learned during the props-off bench runs: the
program commanded takeoff, the motors ran at climb throttle without rising ("Potential Thrust
Loss"), and the FC took that as its hover throttle. The altitude controller starts from this
estimate at takeoff and on mode changes, so a 0.69 start can push the drone up; a possible
contributor to the stage 4 climb past 2 m.

## Changes made because of these tests

| Change | Why |
| --- | --- |
| `FS_EKF_ACTION` 2 -> **1 (Land)** | an EKF failsafe lands instead of switching to ALT_HOLD; every automatic failsafe now lands |
| Programs report **PILOT TAKEOVER** (LOITER/ALT_HOLD/STABILIZE) vs **FAILSAFE** (LAND), quote the FC's messages, save `stopped_by` in the run JSON | stage 4's "pilot has control" was really the failsafe |
| Indoor mission heights 1.2/1.4 m -> 1.0 m | stay under the 2 m rangefinder |
| Pilot puts the **throttle stick in the middle** once the drone is airborne (docs/flight_day.md) | a mode change with the stick down descends at full rate |
| Telemetry rates requested per stream (position 20 Hz) by the programs and `preflight`; QGC's "Request start of MAVLink telemetry streams" off | position at ~3 Hz |
| `fly` runs log to `~/Drone_Navigation/logs`; stage 2 records a run log | stage 3/4 logs were left inside their containers |
| `RC5_OPTION` 154 -> 31 (kill switch on SA), `RC8_OPTION` 0 -> 153 (arm on SD) | the team's switch choice, 12-09 |
| `MOT_THST_HOVER` 0.688 -> **0.24**, `MOT_HOVER_LEARN` 2 -> **1** (learn, don't save) | the saved hover throttle was ~3x the measured one; props-off bench runs can no longer change it |
| 2026-12-13: `RNGFND1_MAX_CM` 600, `FLOW_FXSCALER` -155, `FLOW_FYSCALER` -115, `EK3_RNG_M_NSE` 0.2 | stage 2 short, stage 4 past the 2 m limit (see `docs/real_drone.md`); backups `robot/backup/t27_params_2026-12-13_*.parm` |
| 2026-12-13: programs hold the commanded heading; marker search holds position and height; stage 2 measures from the takeoff spot; no arming until the estimate has settled | same flights |
| 2026-12-13: programs LAND if the position estimate stops for 1.5 s | sim: with the flow sensor dead and no EKF origin the drone slid 120 m in 25 s and nothing landed it |
| 2026-12-13: two stop signals in quick succession (Ctrl-C twice) no longer cancel the LAND | sim: the drone kept hovering in GUIDED with no program |
| `tools/fc_param_check.py`: 37 flight-critical parameters, all as expected on 12-09 | one command to confirm the settings before a flight day |

## Ground tests and sim campaign, 2026-12-13

No flights. On the drone (disarmed): 38 of 38 parameters as expected over the cable and over Wi-Fi alone; QGC
over Wi-Fi with position at 20 Hz; sensors at rest all fine except compass 2 (546 mG, 22 deg from compass 1);
Pi 72-85 C and throttling (fan).

**Unplanned arming.** `DRY=1 fly wdtest`, meant only to print the command, really ran: the drone armed, spun
its motors at takeoff throttle for ~8 s and the watchdog landed and disarmed it. It did not leave the ground
(rangefinder 0.04 m). As a side result the watchdog test passed. `DRY=1` now blocks every command. The run
also left `MOT_THST_HOVER` at 0.59 until it was set back to 0.24; `preflight` now does that every time.

`tools/sim_test_suite.py` flies every stage and failsafe with the drone's settings and sensor errors, judged
by the simulator's true position. Earlier GPS-denied sim runs did not test the estimator: ArduPilot was using
the simulator's own truth (`AHRS_EKF_TYPE 10`). Results on the final settings
(2 % flow error, no wind; a second full pass used 2.5 m/s wind and 6 % flow error):

| Test | No wind | 2.5 m/s wind |
| --- | --- | --- |
| Stage 2, 1 m forward | 1.04 m | 0.96 m |
| Stage 3, hold 1.5 m / 1.0 m | 1.46 / 0.98 m | 1.44 / 1.04 m |
| Stage 4, worst corner error | 0.08 m | 0.25 m |
| Stage 5, worst corner / hold 1.0 m | 0.08 m / 0.97 m | 0.10 m / 0.99 m |
| Stage 5 again on the same power-up | 0.09 m / 0.98 m | 0.24 m / 0.94 m |
| Pilot takeover, stop, Pi dead, radio lost, low battery, marker not found, fence, flow sensor dead | all land | all land |

Pilot takeover with the throttle stick **down**: the drone drops at ~1.1 m/s and tipped over in one run
(`PILOT_SPEED_DN 0`); with the stick in the **middle** it holds height within 0.03 m. `PILOT_SPEED_DN 50`
halves the drop to 0.5 m/s. Set on the drone 2026-12-13, with `FS_CRASH_CHECK 1`: in the sim, with one motor
stopped, the motors were off 2.6 s after it tipped over (with 0: still spinning 40 s later).
