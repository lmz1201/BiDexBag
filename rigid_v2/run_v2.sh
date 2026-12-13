#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
py="${SIM_PYTHON:-$HOME/manus/.venv_sim/bin/python}"
if [[ "${1:-}" == "--check-only" ]]; then
    exec "$py" -B rigid_kalman_limit_driver.py "$@"
fi
if [[ -z "${DISPLAY:-}" ]]; then
    echo "检查可在 SSH 执行；开窗口请用 图形桌面的终端。" >&2
    exit 1
fi
"$py" -B rigid_kalman_limit_driver.py --check-only "$@"
source /opt/ros/humble/setup.bash
source "$HOME/manus/manus_ros_ws/install/setup.bash"
/usr/bin/python3 -B "../ros2/receive_gloves.py" &
reader=$!
trap 'kill "$reader" 2>/dev/null || true' EXIT
"$py" -B rigid_kalman_limit_driver.py "$@"
