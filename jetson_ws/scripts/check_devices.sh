#!/usr/bin/env bash
# Check that the real devices and files are reachable. Reads only.
root=$(dirname "$(dirname "$(readlink -f "$0")")")
site=$root/src/pick_bringup/config/jetson.yaml
camera=$root/models/camera.local.yaml
infer=${INFER_CONFIG:-$HOME/kosen/runtime/hand_detect/config/infer.local.txt}
failed=0
check() {  # name, command...
  local name=$1; shift
  if "$@" > /dev/null 2>&1; then echo "OK    $name"; else echo "FAIL  $name"; failed=1; fi
}
value() { sed -n "s/^ *$1: *\"\([^\"]*\)\".*/\1/p" "$site"; }
port_open() { timeout 2 bash -c 'exec 3<>"/dev/tcp/$0/$1"' "$1" "$2"; }

gc=$(value ip_address); serial=$(value serial_port)
check "GL-R controller $gc:502" port_open "$gc" 502
check "GL-V serial port exists" test -e "$serial"
check "GL-V serial port is readable and writable (dialout group)" test -r "$serial" -a -w "$serial"
check "Camera 192.168.1.64:554" port_open "${CAMERA_IP:-192.168.1.64}" 554
check "DeepStream" test -d /opt/nvidia/deepstream/deepstream/lib
check "Private camera settings" test -f "$camera"
check "Camera settings are for deepstream_node" grep -qE '^(deepstream_node|/\*\*):' "$camera"
check "Model settings" test -f "$infer"
model=$(sed -n 's/^onnx-file=//p' "$infer" 2> /dev/null)
check "Model file" test -f "$model"
exit $failed
