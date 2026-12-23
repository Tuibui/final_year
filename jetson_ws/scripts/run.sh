#!/usr/bin/env bash
# run.sh [launch arguments]        the real system, for example: run.sh display:=true
# run.sh mock [launch arguments]   without hardware, for example: run.sh mock scenario:=object
set -eo pipefail
root=$(dirname "$(dirname "$(readlink -f "$0")")")
[ -f "$root/install/setup.bash" ] || { echo "Run scripts/build.sh first."; exit 1; }
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
if [ "${1:-}" = mock ]; then
  shift
  exec ros2 launch pick_bringup mock.launch.xml log_dir:="$root/data/trials" "$@"
fi
camera_config=$root/models/camera.local.yaml
infer_config=${INFER_CONFIG:-$HOME/kosen/runtime/hand_detect/config/infer.local.txt}
if [[ " $* " != *" camera:=false "* ]]; then
  for file in "$camera_config" "$infer_config"; do
    [ -f "$file" ] || { echo "Missing $file (see README.md), or use camera:=false"; exit 1; }
  done
fi
exec ros2 launch pick_bringup system.launch.xml log_dir:="$root/data/trials" \
  camera_config:="$camera_config" infer_config:="$infer_config" "$@"
