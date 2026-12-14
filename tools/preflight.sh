#!/bin/bash
# Run on the Pi before EVERY flight (drone DISARMED, on the takeoff spot):
#     ~/Drone_Navigation/tools/preflight.sh
#
# 1. Sets the EKF origin and home if this power-up has none. Indoors there's no GPS, so ArduPilot
#    never sets home by itself, and the altitude fence (FENCE_ALT_MAX 2.5 m) then uses the
#    barometer, which drifts as the drone warms up (2026-12-04: 3.75 m on the floor, and 0.4 m per
#    minute). That blocked arming ("Vehicle breaching Max Alt fence") and could trigger a fence LAND
#    in flight. With home set, the fence uses the EKF height (rangefinder in source set 2).
#    The origin is a dummy location; nothing uses latitude/longitude indoors. Arming re-sets home
#    to the takeoff spot.
# 2. Prints what to check: fence height ~0, EKF height ~0, battery, mode, Pi temperature, and the
#    flight controller's latest pre-arm complaint.
# Run once after every power-up (and again before each flight if you like); then `fly ...`.
# It also (re)starts MAVROS once per power-up with a fresh container, so its log is in order:
# the Pi has no clock battery, its clock starts behind the old log's time stamps after a power-up,
# and Docker's log reader then silently drops the newest lines (2026-12-07: `docker logs` missed
# the watchdog's LAND line; it also froze `docker logs -f` on 12-04). A fresh MAVROS also fixes the
# "only logs noise after power-up" case. /dev/shm is emptied at every boot.
set -e
FRESH=/dev/shm/dn_mavros_fresh
if [ ! -e $FRESH ] || [ "$(docker inspect -f '{{.State.Running}}' dn_mavros 2>/dev/null)" != true ]; then
  echo "starting MAVROS fresh for this power-up ..."
  (cd "$HOME/Drone_Navigation/robot" && docker compose up -d --force-recreate mavros >/dev/null 2>&1)
  touch $FRESH
fi
for i in $(seq 1 30); do
  timeout 5 docker logs dn_mavros 2>&1 | grep -q "Got HEARTBEAT, connected" && break; sleep 2
done
if ! timeout 5 docker logs dn_mavros 2>&1 | grep -q "Got HEARTBEAT, connected"; then
  echo "!! MAVROS hears nothing from the flight controller. Unplug the drone's power for 5 s, plug it"
  echo "   back in, wait 1 min, run preflight again (2026-12-07: the FC sent 0 bytes after one power-up)."
  rm -f $FRESH; exit 1
fi
sleep 2
docker exec dn_mavros bash -c '
source /opt/ros/jazzy/setup.bash
if ! timeout 8 ros2 topic echo --once /mavros/global_position/global 2>/dev/null | grep -q "latitude: 26"; then
  ros2 topic pub --once -w 1 /mavros/global_position/set_gp_origin geographic_msgs/msg/GeoPointStamped \
    "{position: {latitude: 26.37, longitude: -80.10, altitude: 0.0}}" >/dev/null 2>&1
  echo "EKF origin set"
  sleep 3
fi
ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong "{command: 179, param1: 1.0}" 2>/dev/null \
  | grep -q "success=True" && echo "home set" || echo "!! home NOT set: wait 10 s and run again"
# Props-off runs (fly bench, fly wdtest) teach the flight controller a far too high hover throttle
# (0.24 -> 0.59 on 2026-12-13); it keeps it until the battery is unplugged. Put the flight value back.
ros2 service call /mavros/param/set mavros_msgs/srv/ParamSetV2 \
  "{force_set: true, param_id: MOT_THST_HOVER, value: {type: 3, double_value: 0.24}}" 2>/dev/null \
  | grep -q "success=True" && echo "hover throttle 0.24" || echo "!! hover throttle NOT reset: unplug the battery for 5 s if props-off tests were run"
# Telemetry rates on the Pi link (QGroundControl defaults had replaced them on 12-09: position
# at 3 Hz). Same rates as FlightNode.STREAM_RATES. Then count position messages for ~4 s.
for sr in 6:20 10:20 1:10 11:10 12:5 3:5 2:2; do
  ros2 service call /mavros/set_stream_rate mavros_msgs/srv/StreamRate \
    "{stream_id: ${sr%%:*}, message_rate: ${sr##*:}, on_off: true}" >/dev/null 2>&1
done
sleep 2
n=$(timeout 6 ros2 topic echo --qos-reliability best_effort /mavros/global_position/global --field header.stamp.sec 2>/dev/null | grep -c "^[0-9]")
echo "position messages in ~4 s (want 60+; under 30 = rates too low, see flight_day.md): $n"
printf "fence height (want ~0):  "; timeout 6 ros2 topic echo --once /mavros/global_position/rel_alt | grep -o "data: .*" | cut -c7-12
printf "EKF height   (want ~0):  "; timeout 6 ros2 topic echo --once /mavros/local_position/pose | grep -A3 "position:" | grep -o "z: .*" | cut -c4-9
printf "battery (want >15.5 V):  "; timeout 8 ros2 topic echo --once /mavros/battery | grep -o "^voltage: .*" | cut -c10-14
timeout 6 ros2 topic echo --once /mavros/state | grep -E "^(armed|mode):" | tr "\n" " "; echo
'
echo "Pi: $(vcgencmd measure_temp) $(vcgencmd get_throttled)"
# Small --tail with a timeout: `docker logs --since` hung on the Pi (2026-12-07) and the whole log is
# unreliable after a power-up (see above). Pre-arm complaints repeat every ~30 s.
# Only lines whose ROS time stamp is from the last 40 s (the tail can hold old ones: on 12-07 it
# showed a radio failsafe that had cleared 7 minutes earlier).
NOW=$(date +%s)
echo "pre-arm complaints, last 40 s (want none): $(timeout 5 docker logs --tail 200 dn_mavros 2>&1 | grep "PreArm: " \
  | awk -v now="$NOW" 'match($0, /\[[0-9]+\.[0-9]+\]/) { t = substr($0, RSTART + 1, RLENGTH - 2) + 0; if (now - t < 40) print }' \
  | grep -o "PreArm: .*" | sort -u | tr "\n" " ")"
