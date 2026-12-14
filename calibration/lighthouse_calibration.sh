#!/usr/bin/env bash
# Calibrate Base Station 2.0 in a fresh directory, preserving the active config.
set -euo pipefail
root="${MANUS_ROOT:-$HOME/manus}"
prefix="${LIBSURVIVE_PREFIX:-$root/vive_ws/build/libsurvive_ros2/libsurvive-install}"
prefix="$(realpath -e -- "$prefix")"
cli="$prefix/bin/survive-cli"
[[ -x "$cli" ]] || { echo "未找到可执行文件 $cli" >&2; exit 1; }
field="$root/vive_ws/config/field"
mkdir -p -- "$field"
cd -- "$field"
session="$(mktemp -d "$PWD/recal-XXXXXXXX")"
cd -- "$session"
printf '本次基站配置 %s/config.json\n' "$session"
export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$cli" -c "$session/config.json" --lighthouse-gen 2 --poser MPFIT \
    --force-calibrate 1 --disable-calibrate 0
