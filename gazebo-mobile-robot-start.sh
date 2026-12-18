#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$root"
[[ -r install/setup.bash ]] || { echo 'Run colcon build first' >&2; exit 1; }
source install/setup.bash
plugin="${ARDUPILOT_GAZEBO_DIR:-$root/3rdparty/ardupilot_gazebo}/build"
if [[ ! -r "$plugin/libArduPilotPlugin.so" && -z "${GZ_SIM_SYSTEM_PLUGIN_PATH:-}" ]]; then
    echo 'Build ArduPilotPlugin with ./tools/build-sitl.sh or set GZ_SIM_SYSTEM_PLUGIN_PATH.' >&2
    exit 1
fi
exec ros2 launch basic_robot wild_puma.launch.py plugin_dir:="$plugin" "$@"
