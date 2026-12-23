#!/usr/bin/env bash
# Start the real system with its camera window, then ask for all 20 cells on the
# Jetson's screen. Press q in the "Pick trial" window to stop everything.
set -mo pipefail
root=$(dirname "$(dirname "$(readlink -f "$0")")")
export DISPLAY=${DISPLAY:-:1} XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}
export ROS_LOCALHOST_ONLY=1
if pgrep -f "ros2 launch pick_bringup" > /dev/null; then echo "The system is already running."; exit 1; fi
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash" || exit 1
mkdir -p "$root/data/trials"
"$root/scripts/run.sh" display:=true "$@" > "$root/data/run.txt" 2>&1 &
system=$!
trap 'kill -INT -- "-$system" 2> /dev/null; wait "$system" 2> /dev/null' EXIT
python3 "$root/tools/trial_runner.py" "$root/data/trials" 2> "$root/data/runner.txt" |
  tee "$root/data/progress.txt" | python3 "$root/tools/trial_window.py"
