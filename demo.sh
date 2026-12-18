#!/usr/bin/env bash
# Keep MAVProxy in the foreground so the RC console owns stdin.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source install/setup.bash
command -v gz >/dev/null
command -v ros2 >/dev/null
export GZ_PARTITION="${GZ_PARTITION:-wild_puma_${USER:-lab}_$$}"
export ROS_LOCALHOST_ONLY=1
setsid env --default-signal=INT,QUIT,TERM ./gazebo-mobile-robot-start.sh "$@" </dev/null &
pid=$!
cleanup() {
    if kill -0 "$pid" 2>/dev/null; then
        kill -INT "$pid" 2>/dev/null || true
        for i in {1..32}; do kill -0 "$pid" 2>/dev/null || break; sleep .25; done
        kill -TERM -- "-$pid" 2>/dev/null || true
    fi
    wait "$pid" 2>/dev/null || true
}
trap cleanup EXIT
for attempt in {1..45}; do
    kill -0 "$pid" 2>/dev/null || { echo 'Simulation failed to start' >&2; exit 1; }
    if gz topic -l 2>/dev/null | grep -Fx '/joint_states' >/dev/null; then
        echo 'Gazebo is ready. Starting the interactive MAVProxy console.'
        ./sitl-start.sh
        exit $?
    fi
    sleep 1
done
echo 'No joint states topic. Check the Gazebo log.' >&2
exit 1
