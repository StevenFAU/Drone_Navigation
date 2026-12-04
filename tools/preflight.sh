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
# It also starts MAVROS if it didn't come back after a reset (seen 2026-12-04).
set -e
if [ "$(docker inspect -f '{{.State.Running}}' dn_mavros 2>/dev/null)" != true ]; then
  echo "MAVROS not running: starting it ..."
  (cd "$HOME/Drone_Navigation/robot" && docker compose up -d mavros >/dev/null 2>&1)
fi
for i in $(seq 1 30); do
  docker logs --tail 400 dn_mavros 2>&1 | grep -q "Got HEARTBEAT, connected" && break; sleep 2
done
sleep 2
docker exec dn_mavros bash -c '
source /opt/ros/jazzy/setup.bash
if ! timeout 4 ros2 topic echo --once /mavros/global_position/global 2>/dev/null | grep -q "latitude: 26"; then
  ros2 topic pub --once -w 1 /mavros/global_position/set_gp_origin geographic_msgs/msg/GeoPointStamped \
    "{position: {latitude: 26.37, longitude: -80.10, altitude: 0.0}}" >/dev/null 2>&1
  echo "EKF origin set"
  sleep 3
fi
ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong "{command: 179, param1: 1.0}" 2>/dev/null \
  | grep -q "success=True" && echo "home set" || echo "!! home NOT set: wait 10 s and run again"
sleep 2
printf "fence height (want ~0):  "; timeout 6 ros2 topic echo --once /mavros/global_position/rel_alt | grep -o "data: .*" | cut -c7-12
printf "EKF height   (want ~0):  "; timeout 6 ros2 topic echo --once /mavros/local_position/pose | grep -A3 "position:" | grep -o "z: .*" | cut -c4-9
printf "battery (want >15.5 V):  "; timeout 8 ros2 topic echo --once /mavros/battery | grep -o "^voltage: .*" | cut -c10-14
timeout 6 ros2 topic echo --once /mavros/state | grep -E "^(armed|mode):" | tr "\n" " "; echo
'
echo "Pi: $(vcgencmd measure_temp) $(vcgencmd get_throttled)"
echo "pre-arm complaints, last 35 s (want none): $(docker logs --since 35s dn_mavros 2>&1 | grep -o "PreArm: .*" | sort -u | tr "\n" " ")"
