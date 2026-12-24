#!/usr/bin/env bash
# Pick from a list with the real curtains and camera, using the monitor on the
# Jetson's screen. Closing the monitor stops everything.
#   pick.sh [launch arguments]    display:=true also opens the camera window
#   pick.sh mock                  the same without hardware
set -mo pipefail
root=$(dirname "$(dirname "$(readlink -f "$0")")")
app=$root/gui/app/LightCurtainMonitor
export DISPLAY=${DISPLAY:-:1} XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}
export ROS_LOCALHOST_ONLY=1
[ -x "$app" ] || { echo "Missing $app (see gui/README.md)"; exit 1; }
if pgrep -f "ros2 launch pick_bringup" > /dev/null; then echo "The system is already running."; exit 1; fi
if ss -ltn | grep -q ":9090 "; then echo "Port 9090 is in use. Close the other ROSbridge first."; exit 1; fi
mkdir -p "$root/data/trials"
if [ "${1:-}" = mock ]; then shift; set -- mock rosbridge:=true "$@"; else set -- rosbridge:=true "$@"; fi
"$root/scripts/run.sh" "$@" > "$root/data/run.txt" 2>&1 &
system=$!
trap 'kill -INT -- "-$system" 2> /dev/null; wait "$system" 2> /dev/null' EXIT
"$app" --endpoint ws://localhost:9090 --log-dir "$root/data/trials"
