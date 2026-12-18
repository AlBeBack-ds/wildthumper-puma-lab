#!/usr/bin/env bash
set -eo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ ! -r "$repo/install/setup.bash" ]]; then
    echo "Сначала выполните colcon build в $repo" >&2
    exit 1
fi

export ARDUPILOT_GAZEBO_PLUGIN_PATH="${ARDUPILOT_GAZEBO_PLUGIN_PATH:-$repo/3rdparty/ardupilot_gazebo/build}"
if [[ ! -f "$ARDUPILOT_GAZEBO_PLUGIN_PATH/libArduPilotPlugin.so" ]]; then
    echo "Соберите ArduPilotPlugin или задайте ARDUPILOT_GAZEBO_PLUGIN_PATH." >&2
    exit 1
fi

source "$repo/install/setup.bash"
sitl_args=("sitl_script:=$repo/sitl-start.sh")
if [[ "${1:-}" == '--manual-sitl' ]]; then
    sitl_args=()
    shift
fi
exec ros2 launch basic_robot mobile_manipulator.launch.py "${sitl_args[@]}" "$@"
