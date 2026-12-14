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
#   fly stop         LAND now and end the running run (the motors stop once it has landed)
#   fly land         switch the drone to LAND now      fly clean   delete finished runs
#   fly wdtest       watchdog test, PROPS OFF: arms, cuts the Pi heartbeat, expects LAND, reports PASS/FAIL
#   fly hb-off / hb-on   cut / restore the Pi's heartbeat by hand
#
# Each run starts detached (a dropped SSH / Wi-Fi link can't kill it) with its own name
# (s2_HHMMSS ...) and is shown until it ends. Ctrl-C only stops watching, never the flight.
# Stopping a run (fly stop, docker stop) mid-flight makes it LAND (sim-tested 2026-12-04).
# Before a flight: SB middle, SC MIDDLE, SA toward you, throttle down. Takeover = SC away (LOITER).
# DRY=1 fly 5   prints the command without running it. Works for every command: nothing is armed,
#               started or changed (until 2026-12-13 `DRY=1 fly wdtest` really armed the drone).
set -e
ROBOT="$HOME/Drone_Navigation/robot"
CFG=/ws/src/drone_mission/config/mission_indoor.yaml
RUN="docker compose run -d"

ros() { docker exec dn_mavros bash -c "source /opt/ros/jazzy/setup.bash; $1"; }

need_ready() {
  if [ "$(docker inspect -f '{{.State.Running}}' dn_mavros 2>/dev/null)" != true ]; then
    echo "MAVROS (dn_mavros) is not running: run  preflight  first"; exit 1
  fi
  # one message within 8 s, tried twice: a 4 s single try gave a false "no home" on a busy Pi (12-07)
  if ! ros "timeout 8 ros2 topic echo --once /mavros/global_position/global" 2>/dev/null | grep -q "latitude: 26" && \
     ! ros "timeout 8 ros2 topic echo --once /mavros/global_position/global" 2>/dev/null | grep -q "latitude: 26"; then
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
  follow "$name"
}

# Print a run's output as it comes and return when it ends. (docker logs -f froze on the Pi on
# 2026-12-04, probably because the Pi's clock jumps after boot.)
follow() {
  local name="$1" shown=0 total
  trap 'echo; echo "stopped watching; the run continues. Watch again: fly logs"; exit 0' INT
  while :; do
    total=$(timeout 5 docker logs "$name" 2>&1 | wc -l)
    if [ "$total" -gt "$shown" ]; then timeout 5 docker logs "$name" 2>&1 | tail -n +"$((shown + 1))" | head -n "$((total - shown))"; shown=$total; fi
    [ "$(docker inspect -f '{{.State.Running}}' "$name" 2>/dev/null)" = true ] || break
    sleep 1
  done
  timeout 5 docker logs "$name" 2>&1 | tail -n +"$((shown + 1))"
  echo "== $name finished ($(docker inspect -f '{{.State.Status}} exit {{.State.ExitCode}}' "$name"))"
}

# Watchdog test, PROPS OFF: start the bench run, cut the Pi's heartbeat once armed, expect LAND.
wdtest() {
  local name="wd_$(date +%H%M%S)" before i
  cd "$ROBOT"
  before=$(timeout 5 docker logs dn_mavros 2>&1 | grep -c "no Pi heartbeat in GUIDED" || true)
  $RUN --name "$name" mission ros2 run drone_mission hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 \
    -p ekf_source_set:=2 -p heading_frame:=true -p check_range_height:=true -p timeout_scale:=1.0 -p log_dir:=/logs >/dev/null 2>&1
  echo "started $name, waiting for it to arm (props OFF, hand on SA) ..."
  for i in $(seq 1 40); do docker logs "$name" 2>&1 | grep -q "]: armed" && break; sleep 1; done
  docker logs "$name" 2>&1 | grep -q "]: armed" || { echo "it never armed:"; docker logs "$name" 2>&1 | tail -5; exit 1; }
  echo "armed. Cutting the Pi heartbeat now; the motors should stop within ~5 s ..."
  ros "ros2 param set /mavros/sys heartbeat_rate 0.0" >/dev/null
  for i in $(seq 1 12); do
    [ "$(timeout 5 docker logs dn_mavros 2>&1 | grep -c 'no Pi heartbeat in GUIDED')" -gt "$before" ] && break; sleep 1
  done
  sleep 3
  ros "ros2 param set /mavros/sys heartbeat_rate 1.0" >/dev/null; echo "Pi heartbeat back on"
  timeout 5 docker logs --tail 60 dn_mavros 2>&1 | grep -oE "PiWD: .*" | tail -3
  # preflight gives MAVROS a fresh log each power-up (full `docker logs` is reliable then); the
  # mission's own log is a second witness: it saw the mode leave GUIDED for LAND.
  if [ "$(timeout 5 docker logs dn_mavros 2>&1 | grep -c 'no Pi heartbeat in GUIDED')" -gt "$before" ] || \
     { timeout 5 docker logs --tail 60 dn_mavros 2>&1 | grep -q 'no Pi heartbeat in GUIDED' && \
       docker logs "$name" 2>&1 | grep -q 'mode changed to LAND'; }; then
    echo "PASS: the watchdog switched GUIDED -> LAND"
  else
    echo "FAIL: no watchdog LAND seen. Disarm with SA toward you, then: fly land"
  fi
  ros "timeout 6 ros2 topic echo --once /mavros/state" | grep -E "^(armed|mode):" | tr "\n" " "; echo
}

# DRY with anything except the runs that go through start() (which prints its own command) stops here,
# before any command that arms, changes mode or touches a container.
if [ -n "$DRY" ]; then
  need_camera() { :; }
  case "$1" in
    bench|2|3|4|5) ;;
    *) echo "would run: fly $*  (DRY=1: nothing done)"; exit 0 ;;
  esac
fi

latest() { docker ps -a --filter ancestor=drone_nav:jazzy --format '{{.Names}}' | grep -E '^(s[2-5]|bench|wd)_' | head -1; }

case "$1" in
  bench) need_ready
         start bench ros2 run drone_mission hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 \
           -p ekf_source_set:=2 -p heading_frame:=true -p check_range_height:=true -p timeout_scale:=0.5 -p log_dir:=/logs ;;
  2)     need_ready
         start s2 ros2 run drone_mission hello_flight --ros-args -p altitude:=1.0 -p target_x:=1.0 \
           -p ekf_source_set:=2 -p heading_frame:=true -p check_range_height:=true -p log_dir:=/logs ;;
  3)     need_ready; need_camera
         start s3 ros2 run drone_mission marker_approach --ros-args --params-file $CFG -p target_range:=${2:-1.5} -p log_dir:=/logs ;;
  4)     need_ready
         start s4 ros2 run drone_mission waypoint_navigator --ros-args --params-file $CFG -p log_dir:=/logs ;;
  5)     need_ready; need_camera
         start s5 ;;  # the mission container's default command: the full indoor mission
  logs)  n=$(latest); [ -n "$n" ] || { echo "no runs yet"; exit 1; }; echo "== $n"; follow "$n" ;;
  wdtest) need_ready; wdtest ;;
  list)  docker ps -a --filter ancestor=drone_nav:jazzy --format '{{.Names}}\t{{.Status}}' | grep -E '^(s[2-5]|bench|wd)_' || echo "no runs" ;;
  clean) for n in $(docker ps -a --filter status=exited --format '{{.Names}}' | grep -E '^(s[2-5]|bench|wd)_'); do docker rm "$n" >/dev/null; echo "removed $n"; done ;;
  stop)  ros "ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \"{custom_mode: LAND}\"" | grep -o "mode_sent=[A-Za-z]*"
         for n in $(docker ps --format '{{.Names}}' | grep -E '^(s[2-5]|bench|wd)_'); do docker stop -t 15 "$n" >/dev/null; echo "stopped $n"; done
         echo "LAND sent: it comes down and the motors stop when it touches down. Disarm now: SA toward you" ;;
  land)  ros "ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \"{custom_mode: LAND}\"" | grep -o "mode_sent=[A-Za-z]*" ;;
  hb-off) ros "ros2 param set /mavros/sys heartbeat_rate 0.0"; echo "Pi heartbeat OFF: armed in GUIDED, the watchdog should LAND within 5 s. Then: fly hb-on" ;;
  hb-on)  ros "ros2 param set /mavros/sys heartbeat_rate 1.0"; echo "Pi heartbeat back on" ;;
  *)     sed -n '2,21p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
