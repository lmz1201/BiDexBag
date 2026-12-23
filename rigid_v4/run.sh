#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source ./env.sh
export WS=/home/mingrui/mingrui/research/project_any_scale_grasp/ws_ros2
v="$HOME/manus/bag_teleop/rigid_v311"
py="$HOME/manus/.venv_sim/bin/python"
lab="$WS/src/grasp_real/src"
here="$PWD"
ros(){
    source /opt/ros/humble/setup.bash
    source "$WS/install/setup.bash"
    export PYTHONPATH="$lab:${PYTHONPATH:-}"
    export PATH="/home/mingrui/miniconda3/envs/grasp_real/bin:$PATH"
    cd "$here"
}
case "${1:-check}" in
touch-worker)
    source /opt/ros/humble/setup.bash
    source "$WS/install/setup.bash"
    source "$HOME/manus/manus_ros_ws/install/setup.bash"
    exec /usr/bin/python3 -B touch.py "$2" ;;
drivers)
    ros
    exec ros2 launch grasp_real dual_arm_hand.launch.py ;;
ros)
    shift
    ros
    for p in /home/mingrui/miniconda3/envs/grasp_real/bin/python /usr/bin/python3; do
        if "$p" -B -c 'from grasp_real_core.robot.robot_real import RobotReal; from leap_hand.srv import LeapPosition'; then
            exec "$p" -B driver.py "$@"
        fi
    done
    exit 1 ;;
reader)
    source /opt/ros/humble/setup.bash
    source "$HOME/manus/manus_ros_ws/install/setup.bash"
    exec /usr/bin/python3 -B "$HOME/manus/manus_calibrated_sim/receive_gloves.py" ;;
check)
    PYTHONPATH="$lab:$HOME/manus:$v" "$py" -B native.py --check
    exec bash "$here/run.sh" ros --check ;;
preview|execute)
    bash "$here/run.sh" reader &
    reader=$!
    trap 'kill "$reader" 2>/dev/null || true' EXIT
    PYTHONPATH="$lab:$HOME/manus:$v" "$py" -B native.py "--$1" ;;
*) echo "check | drivers | preview | execute"; exit 2 ;;
esac
