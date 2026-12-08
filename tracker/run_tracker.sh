#!/usr/bin/env bash
# Solve and print VIVE poses with libsurvive only. No OSC, ROS or robot control.
set -euo pipefail
if [ "$#" -ne 1 ]; then
    echo "用法: $0 已标定的JSON" >&2
    exit 2
fi
root="${MANUS_ROOT:-$HOME/manus}"
prefix="${LIBSURVIVE_PREFIX:-$root/vive_ws/build/libsurvive_ros2/libsurvive-install}"
source_config="$(realpath -e -- "$1")"
test -s "$source_config"
session="$(mktemp -d)"
trap 'rm -f -- "$session/config.json"; rmdir -- "$session" 2>/dev/null || true' EXIT
cp -- "$source_config" "$session/config.json"
cd "$session"
LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    "$prefix/bin/survive-cli" -c "$session/config.json" \
    --lighthouse-gen 2 --poser MPFIT --force-calibrate 0 --disable-calibrate 1
