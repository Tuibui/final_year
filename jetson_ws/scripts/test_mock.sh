#!/usr/bin/env bash
# Run the whole chain without hardware and compare the logged decisions.
set -mo pipefail   # -m: each launch gets its own process group, so all of it can be stopped
root=$(dirname "$(dirname "$(readlink -f "$0")")")
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash" || exit 1
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1   # apart from a running system
logs=$(mktemp -d); failed=0; job=
trap '[ -n "$job" ] && kill -INT -- "-$job" 2> /dev/null; rm -rf "$logs"' EXIT
send() { timeout 20 ros2 topic pub --once -w "$1" "$2" std_msgs/msg/String "{data: $3}" > /dev/null; }

run() {  # scenario, label, expected curtain_only/and_rule/and_position
  mkdir "$logs/$1"
  ros2 launch pick_bringup mock.launch.xml scenario:="$1" log_dir:="$logs/$1" > "$logs/$1.txt" 2>&1 &
  job=$!
  sleep 5
  send 2 /fusion/request R2C3
  sleep 4
  send 1 /trial/label "$2"
  sleep 1
  kill -INT -- "-$job"; wait "$job" 2> /dev/null; job=
  local got
  got=$(tail -n +2 "$logs/$1"/trials_*.csv | cut -d, -f7,10,13)
  if [ "$got" = "$3" ]; then echo "OK    $1"; else
    echo "FAIL  $1: expected $3, got '$got'"; tail -20 "$logs/$1.txt"; failed=1
  fi
}
pick_list() {  # a whole pick list: extra, unseen, accepted, and wrong reaches
  mkdir "$logs/picks"
  ros2 launch pick_bringup mock.launch.xml log_dir:="$logs/picks" > "$logs/picks.txt" 2>&1 &
  job=$!
  sleep 5
  send 1 /shelf/pick_list "'R2C3:2/1, R1C1'"
  timeout -s INT 40 ros2 topic echo --csv /fusion/pick_timing pick_fusion/msg/PickTiming > "$logs/timing.csv" 2> /dev/null &
  local reach
  for reach in R2C3 "R2C3 object" ACCEPT R4C4 R1C1; do
    if [ "$reach" = ACCEPT ]; then send 1 /shelf/pick_list ACCEPT; else send 1 /mock/reach "$reach"; sleep 3; fi
  done
  sleep 1
  kill -INT -- "-$job"; wait "$job" 2> /dev/null; job=
  local got want="R2C3,OK,CONFIRMED R2C3,VERIFY,WITHHELD R2C3,OK,MANUAL R4C4,ERROR,CONFIRMED R1C1,OK,CONFIRMED SET,OK,"
  got=$(tail -n +2 "$logs"/picks/picks_*.csv | cut -d, -f4-6 | paste -sd' ')
  if [ "$got" = "$want" ]; then echo "OK    pick list"; else
    echo "FAIL  pick list: expected $want, got '$got'"; tail -20 "$logs/picks.txt"; failed=1
  fi
}
timing() {  # hand seen, curtain and confirmed, in order, for each pick the camera confirmed
  local got
  got=$(awk -F, '{s=$6+$7/1e9; b=$8+$9/1e9; c=$10+$11/1e9
    print $5, (s-b < 0.2 && b-s < 0.2 && c-s > 0.4 && c-s < 1.5 ? "ok" : $0)}' "$logs/timing.csv" | paste -sd' ')
  if [ "$got" = "R2C3 ok R1C1 ok" ]; then echo "OK    timing"; else echo "FAIL  timing: got '$got'"; failed=1; fi
}
pick_list
timing
run correct    "hand R2C3" CONFIRMED,CONFIRMED,CONFIRMED
run wrong_cell "hand R2C4" WITHHELD,WITHHELD,WITHHELD
run object     "object"    CONFIRMED,WITHHELD,WITHHELD
run flash      "object"    CONFIRMED,CONFIRMED,WITHHELD
run hover      "object"    CONFIRMED,CONFIRMED,WITHHELD
run elsewhere  "object"    CONFIRMED,CONFIRMED,WITHHELD
exit $failed
