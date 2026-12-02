# Stage 0 progress, 2026-11-16 (bench, props off)

Session at the lab following `docs/lab_handoff.md`. Continue tomorrow from **"Still to do"**.

## Connection (this laptop)

- Ethernet cable to the Pi, then `nmcli con up drone-link` (profile created today on the USB
  adapter `enx9c69d34078eb`, shares the laptop's internet). Pi = **10.43.0.42**.
- The profile does not reconnect by itself: if the cable is unplugged, run `nmcli con up drone-link` again.
- Key login from this laptop is set up: `ssh group7@10.43.0.42` (no password).
- This folder came from `Drone_Navigation_repo.zip` (commit `afae116`); on 2026-11-20 it was turned
  into a git checkout of `github.com/StevenFAU/Drone_Navigation` and this work committed on branch `stage0-bench`.

## Done

| Step | Result |
| --- | --- |
| Code sync to Pi | `afae116` synced with `scripts/drone_sync.sh`; `Dictionary_get` check = 1, `/tools` mounted |
| Containers | `dn_mavros` + `dn_camera` up, MAVROS `connected: true` (only pre-arm: "RC not found", radio off) |
| Temperature | 36.7 °C at boot, 42.2 °C after ~1.7 h, 39.5 °C later; `get_throttled` = `0x0` throughout |
| Fan | Black blower fan at the back, wired to drone power (not the Pi's 4-pin FAN socket, so the Pi doesn't detect it). Keeps the Pi ~40 °C. |
| Camera calibration | **rational_polynomial, RMS 0.180 px, 56 photos** (3 sets). fx 824.4, fy 818.7, cx 646.0, cy 374.6. Horizontal FOV ~76° (camera_ros uses the IMX708's cropped 1536x864 mode, so not the lens's full 102°). |
| Calibration installed | Pi: `~/Drone_Navigation/robot/config/camera.yaml` (old placeholder kept as `camera.yaml.placeholder`), camera restarted, `/camera/camera_info` shows it. Laptop: copied to `robot/config/camera.yaml` here. |
| camera_offset (2026-11-20) | **[0.14, 0.0, 0.0]** in `mission_indoor.yaml`, read from tape photos: forward 13.4 cm FC centre -> camera board + ~5 mm to the lens; left ~0.3 cm (0); up estimated 0 +-1.5 cm (lens and FC both ~2 cm above the bottom plate). Not yet synced to the Pi. |
| Marker range (200 mm print) | tape 1.00 m -> **1.012 m**, 2.00 m -> **2.004 m**, 3.00 m -> **2.998 m** (forward distance). **Pass.** Print size is correct; `marker_size: 0.20` stays. |

Calibration notes: the photos only covered the centre and right of the image (nothing in the
top band, the left third or the far corners). Cross-check: fitted without the right-edge photos,
the rational model predicted them to 0.23 px (fisheye model: 0.51 px), so the rational model was
kept. Photos on the Pi: `~/Drone_Navigation/logs/calib`, `calib2`, `calib3`, merged in
`calib_all`; 2 blurred ones in `calib_rejected`. Early 1 m marker shots read 1.24 / 0.93 / 0.96 m
because the distance wasn't measured consistently; with the tape laid on the floor from the
drone, all three distances passed.

## Still to do

1. **Props off.** In today's photos all four props were still on. Remove them before the radio check
   (channel 5 is the arm switch).
2. ~~Radio pairing~~ **done 2026-11-20**: receiver re-paired to our Radiomaster Pocket, set to
   MAVLink 460800 (was AirPort 9600), `SERIAL1_OPTIONS` 8 -> 0. Details in `docs/real_drone.md`, "Radio link".
3. ~~Radio switches~~ **done 2026-11-20**: ch 6 low/mid/high = EKF set 1 GPS / 2 / 3; ch 7 low/mid/high =
   LOITER / ALT_HOLD / STABILIZE. Arm switch (ch 5) not touched.
   Arm switch (ch 5) works: the drone armed twice during the check (props off), 18:13-18:15.
   **Sticks OK** (18:17, `tools/bench/stick_check_voice.py`): right stick forward -> ch2 1998,
   right -> ch1 2005, left up -> ch3 2004, left right -> ch4 2012 (all as expected with `RC2_REVERSED 1`).
   **Radio loss: PASS** (18:21, props off, `tools/bench/failsafe_check_voice.py`): armed with the switch
   in ALT_HOLD, radio off -> receiver data stopped, FC **disarmed about 2 s after the last radio data** (the log's "0.8 s" counts from when the script noticed the loss) (landed failsafe action;
   in flight `FS_THR_ENABLE 3` = LAND). The FC sent no status text for it, so watch the disarm, not messages.
4. Optional: refine camera_offset `up` by measuring lens-centre and FC-board heights above the table.
5. **Floor.** Textured mat / tape over ~2.5 x 2.5 m plus the path to the marker.
6. ~~Commit~~ done 2026-11-20: this folder is now a git checkout (branch `stage0-bench`).

## Helper scripts (tools/bench/, made today)

- `cued_capture.py [/logs/calibN]`: calibration photos with spoken MOVE / HOLD STILL cues (laptop `spd-say`).
- `marker_shot.sh 1m|2m|3m`: spoken countdown, one marker photo, range test, reads the result aloud.
- `rc_watch.py` (runs on the Pi in the `mission` container, read-only) + `rc_watch_voice.py`
  (laptop): announces every switch change, EKF set, flight mode and arming; logs to `tools/bench/rc_check.log`.

## 2026-12-01: switch map confirmed

SA = arm (away = armed), SB = EKF source (away = set 1 GPS, middle = 2, toward = 3), SC = mode
(away = LOITER, middle = ALT_HOLD, toward = STABILIZE), SD = ch 8 (unused). Table in
`docs/real_drone.md`, "Radio link". Stage 0 bench work is complete apart from the Pi cooling.

## 2026-12-01: hand-carried walk test (bottom flow sensor)

Props off, disarmed, EKF set 2, carried at ~1.3 m down a 21.1 m (830 in) hallway and back, logged on
the Pi with `tools/bench/walk_log.py` (CSVs in `logs/walk/` on the laptop). Two walks: out/back read
19.6/18.1 m and 18.8/18.6 m, ending 2.2 m and 1.2 m from the start; heading followed the path within
~5 deg; flow quality 73-124; no dropouts. The drone read ~11% short, on the flow Y axis (forward), so
**`FLOW_FYSCALER` -109 -> 0**. Confirmed by a third walk (nose forward, 1.37 m): out 20.3 m, back
21.2 m for 21.1 m (-4% / +0.5%), ending 1.5 m from the start. Still to do: a sideways walk for
`FLOW_FXSCALER` (-150). The attempted sideways walk (log `walk_20261202_002813.csv`, t 120-178) was
unusable: nose pointed along the hallway, flow quality fell to 30-60 (hallway walks: ~100), the EKF
position froze for ~30 s (flags 0x14b, vertical estimate invalid) and then jumped ~6 m, range
briefly 2.2 m. Cause: the drone was carried tipped on its side (instructions were unclear), so
the flow sensor and rangefinder looked at the wall; EKF3 stops fusing flow when tilted
(`tiltOK` in `SelectFlowFusion`), hence the frozen position. Not a flight problem.
Sideways walk redone flat (log `walk_20261202_003429.csv`): nose at the wall, motion on the flow X axis,
18.7 m out / 18.6 m back for 21.1 m (11% short), ended 1.4 m from the start -> **`FLOW_FXSCALER`
-150 -> -41**. Optional: one more sideways walk to confirm ~21 m.
**Height estimate:** after the tipped walk the EKF height read ~3.3 m too high (3.3 m on the table,
4.7 m carried at 1.4 m) for the rest of that power-up. Restart the drone before flying and check
`/mavros/local_position/pose` z is near 0 on the ground.

Also on 2026-12-01: MAVROS came up receiving scrambled data (wiring was fine);
`docker restart dn_mavros` fixed it. **The Pi ran at 83-86 C and throttled (0xe0006) even idle**:
fix the cooling before any flight.
