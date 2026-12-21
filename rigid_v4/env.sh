base="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_HOME="$base/runtime/ros" ROS_LOG_DIR="$base/runtime/log" PYTHONDONTWRITEBYTECODE=1
export XDG_CACHE_HOME="$base/runtime/cache" TMPDIR="$base/runtime/tmp" MPLCONFIGDIR="$base/runtime/mpl"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$XDG_CACHE_HOME" "$TMPDIR" "$MPLCONFIGDIR"

