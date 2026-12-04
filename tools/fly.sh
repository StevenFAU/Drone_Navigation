#!/bin/bash
# Quick start for T27 test runs, on the Pi. Run `preflight` once after every power-up, then:
#
#   fly bench        stage 2 on the bench, PROPS OFF: arms, spins, gives up after ~15 s, lands
#   fly 2            stage 2: take off to 1 m, fly 1 m forward, land
#   fly 3 [range]    stage 3: find the marker, hold at range (default 1.5, then `fly 3 1.0`), land
#   fly 4            stage 4: the 1.5 m waypoint square
#   fly 5            stage 5: full mission (square, then marker hold 1 m for 5 s)
#
#   fly logs         follow the latest run again       fly list    all runs
#   fly land         switch the drone to LAND now      fly clean   delete finished runs
#   fly hb-off       stop the Pi's heartbeat (watchdog test: expect LAND within 5 s)
#   fly hb-on        heartbeat back on
#
# Each run starts detached (a dropped SSH / Wi-Fi link can't kill it) with its own name
# (s2_HHMMSS ...). Ctrl-C while watching only stops watching, never the flight.
# Before a flight: SB middle, SC MIDDLE, SA toward you, throttle down. Takeover = SC away (LOITER).
# DRY=1 fly 5   prints the command without running it.
set -e
ROBOT="$HOME/Drone_Navigation/robot"
CFG=/ws/src/drone_mission/config/mission_indoor.yaml
RUN="docker compose run -d"

ros() { docker exec dn_mavros bash -c "source /opt/ros/jazzy/setup.bash; $1"; }

need_ready() {
  if [ "$(docker inspect -f '{{.State.Running}}' dn_mavros 2>/dev/null)" != true ]; then
    echo "MAVROS (dn_mavros) is not running: run  preflight  first"; exit 1
  fi
  if ! ros "timeout 4 ros2 topic echo --once /mavros/global_position/global" 2>/dev/null | grep -q "latitude: 26"; then
    echo "No home point since the last power-up: run  preflight  first"; exit 1
  fi
}

need_camera() {
  if [ "$(docker inspect -f '{{.State.Running}}' dn_camera 2>/dev/null)" != true ]; then
    echo "starting the camera ..."; docker start dn_camera >/dev/null; sleep 6
  fi
}

start() {  # start <name-prefix> <command...>
  local name="$1_$(date +%H%M%S)"; shift
  if [ -n "$DRY" ]; then echo "would run: $RUN --name $name mission $*"; exit 0; fi
  cd "$ROBOT"
  $RUN --name "$name" mission "$@" >/dev/null 2>&1
  echo "started $name   (Ctrl-C stops watching only; takeover = SC away)"
  docker logs -f "$name"
}

latest() { docker ps -a --filter ancestor=drone_nav:jazzy --format '{{.Names}}' | grep -E '^(s[2-5]|bench)_' | head -1; }

case "$1" in
  bench) need_ready
         start bench ros2 run drone_mission hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 \
           -p ekf_source_set:=2 -p heading_frame:=true -p timeout_scale:=0.5 ;;
  2)     need_ready
         start s2 ros2 run drone_mission hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 \
           -p ekf_source_set:=2 -p heading_frame:=true ;;
  3)     need_ready; need_camera
         start s3 ros2 run drone_mission marker_approach --ros-args --params-file $CFG -p target_range:=${2:-1.5} ;;
  4)     need_ready
         start s4 ros2 run drone_mission waypoint_navigator --ros-args --params-file $CFG ;;
  5)     need_ready; need_camera
         start s5 ;;  # the mission container's default command: the full indoor mission
  logs)  n=$(latest); [ -n "$n" ] || { echo "no runs yet"; exit 1; }; echo "== $n"; docker logs -f "$n" ;;
  list)  docker ps -a --filter ancestor=drone_nav:jazzy --format '{{.Names}}\t{{.Status}}' | grep -E '^(s[2-5]|bench)_' || echo "no runs" ;;
  clean) for n in $(docker ps -a --filter status=exited --format '{{.Names}}' | grep -E '^(s[2-5]|bench)_'); do docker rm "$n" >/dev/null; echo "removed $n"; done ;;
  land)  ros "ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \"{custom_mode: LAND}\"" | grep -o "mode_sent=[A-Za-z]*" ;;
  hb-off) ros "ros2 param set /mavros/sys heartbeat_rate 0.0"; echo "Pi heartbeat OFF: armed in GUIDED, the watchdog should LAND within 5 s. Then: fly hb-on" ;;
  hb-on)  ros "ros2 param set /mavros/sys heartbeat_rate 1.0"; echo "Pi heartbeat back on" ;;
  *)     sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
