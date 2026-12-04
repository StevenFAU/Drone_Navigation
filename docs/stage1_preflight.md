# Stage 1 preflight checklist: manual LOITER hover (T27)

Written 2026-12-04. Stage 1 = the **pilot flies by hand** in LOITER on optical flow (EKF source
set 2) and hovers ~60 s at ~1 m. No autonomous commands are sent. Pass: drift under ~0.5 m, no EKF
warnings. Background: `docs/real_drone.md`, `docs/stage0_progress_2026-11-16.md`.

## Is it ready?

- **Stage 1 (pilot flying): yes, if the "Must do" items below are done.** Stage 0 bench checks all
  passed (radio, switches, sticks, radio-loss failsafe, flow scalers, camera).
- **Autonomous flight (stage 2+): not yet.** The Pi-failure (GCS) failsafe is masked by the radio's
  MAVLink overrides; fix it before any GUIDED flight.
- Flight-controller params checked from the saved copy (`robot/backup/t27_params_after.parm`,
  2026-12-01), not live: re-read them at the lab (step 6).

Must do before the first hover:

1. **Props back on**, each on the right motor (they were off for the bench).
2. **Textured floor**: mat / rug / crossing tape over ~2.5 x 2.5 m. The lab's smooth concrete
   gives the flow sensor nothing to track.
3. **Fresh power-up** of the drone (the EKF height was 3.3 m off after the tipped walk on 12-01).
4. **Pi temperature**: it ran 83-86 C and throttled on 12-01. For a hand-flown hover the Pi only
   logs, so it is not a safety blocker today, but log its temperature to see if flight airflow cools it.

## What to bring

| Item | Notes |
| --- | --- |
| **Pilot** | required; plus you at the laptop as spotter |
| Drone | props on, battery strap |
| **4S 3300 mAh LiPos, fully charged** (2-3) | full = 16.8 V. Won't arm under **14.8 V**; lands itself at 13.97 V |
| LiPo voltage checker, LiPo-safe bag | charge and store in the bag |
| Charger | for more than 2-3 flights |
| **Radiomaster Pocket, charged** | |
| Spare props (CW and CCW) + prop wrench / hex key | a hard landing breaks props |
| Textured floor mat / rug / tape | ~2.5 x 2.5 m |
| Tape measure + floor tape | mark the takeoff spot and a 0.5 m drift circle |
| Laptop (charged) + USB Ethernet adapter + Ethernet cable | cable comes **off** before the props spin |
| Safety glasses | for everyone in the room |
| This checklist (printed or on a phone) | |

## At the lab: setup (props OFF)

1. Lay the mat in a clear area: nothing within ~2 m of it, ceiling over ~2.5 m, nobody walks through.
2. Mark the takeoff spot in the middle of the mat; nose points along the long side, away from people.
3. Radio ON first, then plug in the drone battery. (Off order: battery out first, radio off last.)
4. Ethernet cable in, `nmcli con up drone-link`, `ssh group7@10.43.0.42`.
5. Health: `vcgencmd measure_temp; vcgencmd get_throttled`; `docker ps` shows `dn_mavros` and
   `dn_camera` up. If MAVROS logs only "detected remote address" noise: `docker restart dn_mavros`.
6. **Live params** (ask Claude to read them): `FS_THR_ENABLE 3`, `FENCE_ENABLE 1`,
   `FENCE_ALT_MAX 2.5`, `FLOW_FXSCALER -41`, `FLOW_FYSCALER 0`, `FLTMODE_CH 7`, `RC_OPTIONS 32`
   (its "ignore MAVLink overrides" option, value 2, must be **off**, or the radio is ignored), `RC_OVERRIDE_TIME 3`.
7. Switches: **SB middle** (flow, set 2; never away/GPS indoors), **SC away** (LOITER),
   **SA toward you** (disarmed).
8. Drone flat on the mat: local position z near **0** (not metres off), heading steady, flow
   quality ~70+, rangefinder reads a few cm.
9. **Motor direction check, props still off**: SA away (arm), look at each motor's spin direction,
   SA toward (disarm). Note which motors spin CW and CCW.

## Props on

10. Battery out. Fit the props: each prop's direction must match its motor (step 9). A swapped
    prop flips the drone at takeoff. Tighten them.
11. Start the hover logger on the Pi (Claude can do this; the walk logger records pose, height,
    flow quality and EKF flags on the Pi, so the cable can come out). Log Pi temperature too.
12. **Unplug the Ethernet cable.** Battery in. Wait for the drone to finish starting (~30 s), keep it still.
13. Everyone behind the pilot, safety glasses on.

## Flight

14. Pilot: SC away (LOITER), throttle low, **SA away to arm**.
15. Throttle above mid to climb to **~1 m**, then centre it to hold. **Stay under 1.8 m**: the
    rangefinder reads to 2 m, and the fence lands the drone at 2.5 m.
16. Hover **60 s**, hands off the right stick as much as possible. Watch the drift against the 0.5 m circle.
17. Land: throttle down slowly, hold it low after touchdown, then **SA toward you** (disarm). It
    also disarms itself 10 s after landing.

**If something goes wrong:**

| What you see | Do |
| --- | --- |
| Drifts away, slides, or circles in growing loops (compass) | **SC middle = ALT_HOLD**: holds height only, pilot steers with the right stick, then lands |
| Height jumps or it climbs by itself | ALT_HOLD, or **SC toward = STABILIZE** (pilot controls throttle too), land |
| Heading at a person or crashed with props spinning | **SA toward you = motors off at once** (it drops from the air, so only in an emergency) |
| Radio link lost | it lands by itself (`FS_THR_ENABLE 3`) |
| Low battery warning | land now |

## After the flight

18. Disarmed, battery out, then radio off.
19. Cable back in; Claude copies the hover log and checks drift, EKF flags and Pi temperature.
20. Battery voltage noted; let the motors and battery cool before the next flight.

## Note: `COM_RC_OVERRIDE`

`COM_RC_OVERRIDE` is a **PX4** parameter. This drone runs **ArduPilot** (ArduCopter 4.6.3), which
has no such parameter (none of the drone's 1274 params, nor ArduPilot's source, has it), so it
can't be set to 3.

In PX4 it is a bitmask that lets the pilot take control back just by moving the sticks during
autonomous flight: 1 = in Auto modes (mission, return, land), 2 = in Offboard mode (a companion
computer flying the drone), **3 = both**. Moving a stick past `COM_RC_STICK_OV` switches the drone
to Position mode. It is good advice for a PX4 drone.

On ArduPilot, **moving the sticks does not take control** in GUIDED (ArduPilot's version of
Offboard): roll, pitch and throttle sticks are ignored; only the yaw stick turns the nose. To take
over, the pilot **flips a switch**: **SC away = LOITER** (or middle = ALT_HOLD). The mission nodes
see the mode change and stop sending commands. This matters from stage 2 on; in stage 1 the pilot
is flying the whole time anyway. The ArduPilot settings that keep the radio able to override are
`RC_OPTIONS` without "ignore MAVLink overrides" and `RC_OVERRIDE_TIME 3` (step 6).

Also for the pilot: the arm switch is set up as `RC5_OPTION 154`, "arm/disarm **with AirMode**"
(the T27 team's setting). AirMode keeps full stabilisation even at zero throttle, which matters
mostly in STABILIZE/ACRO.
