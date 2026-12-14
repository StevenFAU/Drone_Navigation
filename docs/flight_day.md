# T27 flight day: stages 1-5 in one session

Written 2026-12-04. The plan for flying the whole test ladder (`docs/real_drone.md`, "Test stages")
in one lab session: manual hover, first GUIDED flight, marker only, waypoints, full mission. Each
stage must pass before the next. If something happens that we can't explain, stop and read the
logs before flying again.

Who does what: **the pilot** flies and holds the radio the whole time; **you** do the physical
steps and watch the drone; **Claude** (laptop, over the Ethernet cable) runs the software,
starts the loggers and checks the results between flights.

## Read first: state on 2026-12-13

Everything that can be tested without flying was tested again on 2026-12-13 (details:
`data/real_drone/2026-12/README.md`). **Left to do by hand, in this order:**

1. **Fan.** The Pi was at 72-85 C and throttling while almost idle (46-48 C under full load on 12-07).
   Look at the blower: it must spin with the battery in. Do not fly stages 3-5 until it stays under 60 C.
2. **Compass calibration**, outdoors, 5+ m from cars, fences and rebar, props off (QGroundControl > Vehicle
   Setup > Sensors > Compass). Then `tools/fc_sensor_check.py`: the two compasses should agree within
   15 deg (12-13: 22 deg apart, compass 2 reads 546 mG instead of ~430).
3. **Props-off checks of the changed code**: `fly bench` and flip SC away (LOITER), `fly bench` then `fly stop`,
   `fly wdtest`. Then **battery out** (step 4 says why), props on, directions checked.
4. **Battery out and `preflight` after every props-off test.** Spinning without props teaches the flight
   controller a hover throttle of ~0.59 instead of 0.24 until it is unplugged. `preflight` resets it.
5. **Marker check**: marker at a tape-measured 1.0 m and 1.5 m in front of the camera.
6. **Stage 2 with a tape measure, twice, before anything else.** The flow scale was changed (below) and only a
   taped flight can confirm it. Want 0.9-1.1 m forward. If it is off, tell Claude both tape numbers.

**Between runs, carry the drone back to the takeoff spot, nose to the marker.** After a marker run it
stands 1 m from the marker; starting the next run there flies it straight into the board.

## Readiness (2026-12-04)

| Item | Status |
| --- | --- |
| Stage 0 bench (camera, marker range, radio, switches, sticks, radio-loss failsafe, flow scalers) | done |
| Mission code, indoor config | passes in the GPS-denied sim (incl. 2026-12-04 with the watchdog loaded) |
| **Pi-failure failsafe** (was the blocker for stages 2-5) | **fixed in software 2026-12-04**: `robot/fc_scripts/pi_watchdog.lua` switches GUIDED to LAND if the Pi's heartbeat stops for 5 s. Tested in the sim. **Install it at the lab (setup step 7, ~5 min), then bench-test it on the drone (step 10)** |
| Flight-controller params | saved copy (2026-12-01) is correct; re-read live at the lab (step 8) |
| **Pi cooling** | 83-86 C and throttling on 12-01; on 11-16 the blower fan kept it at ~40 C, so **check the fan spins first** (step 5). Stages 2-5 need the Pi running properly |
| Props | off since the bench work: refit and check direction (step 11) |
| Textured floor | to lay at the lab |

## What to bring

| Item | Notes |
| --- | --- |
| **Pilot** | required for every flight, plus you as spotter |
| Drone | battery strap |
| **4S 3300 mAh LiPos, fully charged: as many as you have (3+)** | about 10 flights in the day. Full = 16.8 V; won't arm under **14.8 V**; lands itself at 13.97 V |
| **LiPo charger** + LiPo-safe bag + voltage checker | recharge during the day |
| **Radiomaster Pocket, charged** (+ its USB cable) | |
| Spare props (both directions) + prop wrench / hex key | |
| **Textured floor**: mats / rugs / crossing tape, about **4 m x 3 m** | covers the takeoff spot, the 1.5 m square to the left, and the path to the marker |
| **ArUco marker** (200 mm print, ID 0) on something flat and rigid | `robot/print/aruco_4x4_id0_200mm_letter.pdf` at 100 %; the black square must measure 200 mm |
| **Marker stand**: box / tripod / chair + tape | marker **centre 1.2 m high**, vertical, facing the takeoff spot |
| Tape measure, floor tape | takeoff spot, waypoint corners, marker distance |
| Laptop (charger!), USB Ethernet adapter + **Ethernet cable** | cable comes out before props spin |
| **USB-C cable for the flight controller** | one-time watchdog install (step 7) |
| Small screwdriver / zip ties | for the Pi's fan if it has come loose |
| Safety glasses | for everyone in the room |
| This plan (printed or on a phone) | |

The room: clear floor ~4 m x 3 m plus ~2 m around it, ceiling over 2.5 m, nobody walking through.

## Layout

The drone's frame is set when it arms: x = forward along its nose, y = to its left.

```
                 marker, centre 1.2 m high, facing the drone      (3.5 m ahead)

   (1.5 left, 1.5 fwd) ---- (0, 1.5 fwd)
           |                      |
   (1.5 left, 0)       ----   TAKEOFF (0, 0)        nose points up the page
```

Tape the takeoff spot and the three other corners of the 1.5 m square (on the drone's LEFT).
Put the marker 3.5 m straight ahead of the takeoff spot (stage 3 uses 3 m: move it, or start
the drone 0.5 m further forward).

## A. Setup (props OFF)

1. Lay the floor texture over the whole area. Tape the takeoff spot, square corners, marker spot.
2. Radio ON first, then the drone battery. (Off: battery out first, radio off last.)
3. Ethernet cable in; Claude connects (`nmcli con up drone-link`, `ssh group7@10.43.0.42`).
4. Claude: containers up, MAVROS healthy (`docker restart dn_mavros` if it only logs noise).
5. **Fan**: look at the blower fan at the back. It must spin. Claude reads the Pi
   temperature: it should settle under ~60 C, `get_throttled` = `0x0`. If the fan is dead, fix
   its plug / wiring before going on.
6. Claude syncs the current code and config to the Pi (`scripts/drone_sync.sh`).
7. **Watchdog install (one time)**: USB-C cable from the laptop to the flight controller, wait
   15 s, Claude runs `tools/fc_install_watchdog.py` (uploads the script, sets `SCR_ENABLE 1`,
   reboots the FC). Unplug the USB-C cable. Claude checks the Pi's MAVROS log shows
   `PiWD: running` and `PiWD: Pi heartbeat seen`.
8. **Live params**, read by Claude: `FS_THR_ENABLE 3`, `FENCE_ENABLE 1`, `FENCE_ALT_MAX 2.5`,
   `FLOW_FXSCALER -155`, `FLOW_FYSCALER -115`, `RNGFND1_MAX_CM 600`, `EK3_RNG_M_NSE 0.2`, `FLTMODE_CH 7`, `WPNAV_SPEED 100`, `SCR_ENABLE 1`,
   `RC_OPTIONS 32` (its "ignore MAVLink overrides" option, value 2, must be off or the radio is
   ignored), `RC_OVERRIDE_TIME 3`.
9. Switches: **SB middle** (flow, set 2; never away/GPS indoors), **SC away** (LOITER), **SA toward
   you** (disarmed). Drone flat on the takeoff spot: Claude checks height z near **0**, flow quality
   ~70+, steady heading.
10. **Watchdog bench test** (props off, pilot's hand on SA): Claude starts the 1 m GUIDED test;
    the drone arms and the motors spin up (no props, it stays put). Claude switches off the Pi's
    heartbeat. Within ~5 s: `PiWD: no Pi heartbeat in GUIDED -> LAND`, then the motors stop.
    Claude turns the heartbeat back on (`docker restart dn_mavros`). Pass = it went to LAND by
    itself.
11. **Motor direction** (props still off): pilot arms with SA away (LOITER), look at each motor's
    spin direction, SA toward you. Note which motors spin CW / CCW.
12. Battery out. **Fit the props**, each matching its motor's direction (a swapped prop flips the
    drone at takeoff). Tighten.

## B. Every flight

- Battery in, drone on the takeoff spot, nose pointing forward (toward the marker). Keep it still ~30 s.
- **Settings check (laptop, once per flight day or after any parameter change):**
  `~/venv-ardupilot/bin/python3 tools/fc_param_check.py` must end "40 of 40 as expected"
  (failsafes all LAND, kill on SA, arm on SD, hover throttle 0.24, ...).
- **On the Pi: `~/Drone_Navigation/tools/preflight.sh`** (every flight, disarmed). Sets home so the 2.5 m
  height fence uses the rangefinder, not the drifting barometer; wants fence and EKF height ~0, battery
  over 15.5 V, no pre-arm complaints. If it says `dn_mavros` is not running (it didn't come back after a
  reset on 2026-12-04): `cd ~/Drone_Navigation/robot && docker compose up -d mavros`.
- QGroundControl, two ways (see "Ground station links" below): through the Pi (UDP `10.43.0.42:14555`
  cable / `10.42.0.1:14555` drone Wi-Fi), or through the radio's Wi-Fi backpack (works even if the Pi dies).
- Claude starts the logger on the Pi (it keeps recording without the cable). **Cable out.**
- Everyone behind the pilot, glasses on. SB middle, SC away (LOITER).
- After landing: SA toward you, battery out, cable in; Claude checks the log; note the battery voltage.
- Land and swap the battery at the first low-battery warning.

**Throttle stick at the MIDDLE once it is in the air (stages 2-5).** The program arms and takes off
with the throttle stick down, but as soon as the drone is up the pilot moves the stick to the
middle and keeps it there. In GUIDED the stick does nothing; the moment the mode changes (a
takeover, or the EKF failsafe, which switches to ALT_HOLD on this drone) the stick sets the climb
rate again, and **stick down = descend at full speed** (0.5 m/s since 2026-12-13, `PILOT_SPEED_DN 50`;
up to 2.5 m/s before). On 2026-12-09 stage 4 the EKF failsafe hit
at ~2.2 m with the stick down and the drone dropped to the floor in about a second.

**Taking over (stages 2-5):** before starting an autonomous run, put **SC in the MIDDLE**. The
program switches to GUIDED itself. To take over, flip **SC away = LOITER**. ArduPilot only changes
mode when the switch *moves*: if SC were already away, flipping it "away" would do nothing. On
this drone moving the sticks does **not** take control from the mission; only the switch does.
The mission sees the mode change and stops.

Start every autonomous run **detached** (`fly ...` does), so a dropped SSH / Wi-Fi link can't kill
the program mid-flight. Ctrl-C in `fly` only stops watching.

**Stopping a run from the Pi:** `fly stop` (or `docker stop <name>`) switches the drone to **LAND**;
the motors stop once it has touched down. They do not cut out in the air. Before 2026-12-04 a
stopped run left the drone hovering in GUIDED (ROS shut down before the LAND request went out);
fixed in `flight_base.run_node` and sim-tested (Ctrl-C twice, SIGTERM, and a mode switch to LOITER
mid-flight: LAND within ~1 s / pilot keeps LOITER). Motors off at once is only **SA toward you**.

| What you see | Do |
| --- | --- |
| Drifts, slides, or circles in growing loops | **SC middle = ALT_HOLD**, steer with the right stick, land |
| Height jumps or it climbs by itself | ALT_HOLD, or SC toward = STABILIZE, land |
| Heading for a person / crashed with props spinning | **SA toward you = motors off at once** (drops from the air; emergency only) |
| Radio link lost | lands by itself (`FS_THR_ENABLE 3`) |
| Pi dies during a mission | lands by itself after 5 s (the watchdog), or take over with SC |

## Before the flight day (done / left), 2026-12-07

Done on the real drone: watchdog bench test (`fly wdtest` PASS), Pi heat under the full stage 3/5
load (`tools/bench/load_test.py`: camera + marker tracker + MAVROS, flat at 46-48 C, no
throttling, tracker ~10 fps), FC safety and logging params read live (FC logs every armed run to
its SD card), QGC over the cable. Done in the sim: full indoor mission, stages 2 and 3, stopping a
run mid-flight (LAND), takeover by mode switch, Pi heartbeat loss (12-04), marker never found
(one full turn, LAND), marker lost mid-approach (LAND after 8 s).

Left, on the bench (props off, `preflight` first):
1. **Takeover with the real switch**: `fly bench`, after "armed" flip SC away. Want "pilot has
   control" and mode LOITER. Then SA toward you.
2. **fly stop**: `fly bench`, then in a second SSH `fly stop`. Want "stopped (SIGINT/SIGTERM)",
   "switching to LAND".
3. **Over Wi-Fi only** (cable out, laptop on the `raspberrypi` hotspot): SSH `group7@10.42.0.1`,
   QGC link `drone wifi`, `fly bench`, then switch the laptop's Wi-Fi off mid-run; back on,
   `fly logs` shows the run finished normally.
4. **Marker through the real tracker**: `docker compose run --rm mission python3
   /tools/bench/load_test.py 120` with the marker held 1.5 m and 1.0 m in front of the camera
   (tape-measured): the printed range should match within ~5 cm.
5. Motor directions, then props on (setup steps 11-12). Charge every battery.

## Ground station links

| Link | How | Note |
| --- | --- | --- |
| QGC through the Pi, cable | UDP comm link, server `10.43.0.42:14555` | verified 2026-12-04 |
| QGC through the Pi, drone Wi-Fi | laptop on the `raspberrypi` hotspot, server `10.42.0.1:14555` | same MAVROS port; dies if the Pi dies |
| QGC through the radio (ELRS backpack Wi-Fi) | Radio: ExpressLRS Lua > **Backpack** > **Telemetry = WiFi** (not "WiFi Connectivity > Enable Backpack WiFi": that is firmware-update mode). Laptop joins `ExpressLRS TX Backpack ...` (password `expresslrs`), QGC autoconnects on UDP 14550 | independent of the Pi. Needs ELRS 3.5+ / backpack 1.5+. Slow (radio link telemetry) |
| Radio USB-C to laptop | **not possible**: ELRS MAVLink over USB doesn't work with an internal module like the Pocket's | use the backpack Wi-Fi |

Lessons from 2026-12-07: connect **one** QGC link at a time (MAVROS answers whoever spoke last).
While the laptop is on the drone hotspot it has no internet (Claude goes offline). The hotspot takes
~20 s to give the laptop an address: "Network is unreachable" right after joining is normal. If the laptop's
Wi-Fi drops back to another network, QGC keeps the vehicle on the dead link ("Comms Lost") even
after a cable link is added: restart QGC. The laptop's QGC has `drone wifi` (port 14551) and
`drone cable` (port 14552, connects on start). After one power-up the flight controller sent
nothing on the Pi's serial line (0 bytes; MAVROS stuck at "VER: request timeout") and a MAVROS
restart didn't help: unplug the drone's power for 5 s and plug it back in.

QGC's own heartbeat (type GCS) does not satisfy the Pi watchdog, which only counts MAVROS's
onboard-controller heartbeat. Don't enable a joystick in QGC.

## Quick start (on the Pi)

`preflight` once after every power-up (starts MAVROS if needed, sets home, prints the checks), then
`fly bench` (props off), `fly 2`, `fly 3` / `fly 3 1.0`, `fly 4`, `fly 5`. Also `fly logs`, `fly list`,
`fly stop` (LAND + end the run), `fly land`, `fly clean`, `fly wdtest` (watchdog test, props off), `fly hb-off` / `fly hb-on`. Runs start detached with their own
names. Source: `tools/preflight.sh`, `tools/fly.sh` (linked into `~/.local/bin` on the Pi).

## C. The stages

Commands run on the Pi from `~/Drone_Navigation/robot`; `...` = `docker compose run --rm mission ros2 run drone_mission`. Claude starts them.

| # | What | How | Pass when |
| --- | --- | --- | --- |
| 1 | **Manual hover** | Pilot: SC away (LOITER), arm, climb to ~1 m, hover **60 s** hands off the right stick, land. **Stay under 1.8 m** (it brakes at 2.0 m; the fence lands it at 2.5 m) | drift under ~0.5 m, no EKF warnings, Pi not throttling. If it drifts, fix that before stage 2 |
| 2a | **First GUIDED** | `... hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 -p ekf_source_set:=2 -p heading_frame:=true` | takes off to 1 m, moves 1 m forward, lands |
| 2b | **Takeover test** | same command (SC middle); while it moves, pilot flips **SC away (LOITER)**, holds the hover, lands by hand | it stops and holds when the switch flips; the node logs "mode changed to LOITER by the pilot" |
| 3a | **Marker, 1.5 m** | marker 3 m ahead at 1.2 m. `... marker_approach --ros-args --params-file /ws/src/drone_mission/config/mission_indoor.yaml -p target_range:=1.5` | finds the marker, holds 1.5 m for 5 s, lands |
| 3b | **Marker, 1.0 m** | same with `target_range:=1.0` | holds 1.0 m for 5 s, lands |
| 4 | **Waypoints** (1.0 m high since 12-09) | `... waypoint_navigator --ros-args --params-file /ws/src/drone_mission/config/mission_indoor.yaml` | each corner within ~0.3 m of its tape mark, back to takeoff, lands |
| 5 | **Full mission** | marker back at 3.5 m. `docker compose run --rm mission` | square, then marker hold 1 m for 5 s, lands. Then repeat for the experiment runs as batteries allow |

Rough timing: setup ~1 h; each stage ~15-30 min including battery swaps and log checks; ~4-6 h in all.

## After the day

Claude copies the logs from the Pi (`~/Drone_Navigation/logs/`), checks them, and writes up the results.

## Note: `COM_RC_OVERRIDE`

`COM_RC_OVERRIDE` is a **PX4** parameter; this drone runs **ArduPilot** (ArduCopter 4.6.3), which
has no such parameter, so it can't be set. In PX4 it lets the pilot take control back just by
moving the sticks during autonomous flight (1 = Auto modes, 2 = Offboard, **3 = both**). On
ArduPilot the pilot takes over with the **mode switch (SC away = LOITER)**, as above. The
ArduPilot settings that keep the radio able to do that are checked in setup step 8.

The arm switch is `RC5_OPTION 154`, "arm/disarm **with AirMode**" (the T27 team's setting): full
stabilisation even at zero throttle, which matters mostly in STABILIZE.
