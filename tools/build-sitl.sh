#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
ap="${ARDUPILOT_DIR:-$root/3rdparty/ardupilot}"
gzplugin="${ARDUPILOT_GAZEBO_DIR:-$root/3rdparty/ardupilot_gazebo}"
if [[ ! -f "$ap/waf" || ! -f "$gzplugin/CMakeLists.txt" ]]; then
    if git rev-parse --is-inside-work-tree >/dev/null 2>&1 && git ls-files --stage 3rdparty/ardupilot | grep -q '^160000'; then
        git submodule update --init 3rdparty/ardupilot 3rdparty/ardupilot_gazebo
    else
        fetch() {
            local dir="$1" repo="$2" commit="$3"
            [[ -f "$dir/.git/HEAD" || -f "$dir/.git" ]] && return
            mkdir -p "$dir"
            git -C "$dir" init -q
            git -C "$dir" fetch --depth 1 "$repo" "$commit"
            git -C "$dir" checkout --detach FETCH_HEAD
        }
        fetch "$ap" https://github.com/ArduPilot/ardupilot.git 1ebd4d996e8b6bbeb1462a9655c00aa861d5beef
        fetch "$gzplugin" https://github.com/ArduPilot/ardupilot_gazebo.git f116b03552d05c8d0b0bed5ed67033a1183121d1
    fi
fi
if [[ "${1:-}" == --fetch-only ]]; then exit 0; fi
jobs="${JOBS:-4}"
export GZ_VERSION=harmonic
cmake -S "$gzplugin" -B "$gzplugin/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$gzplugin/build" --target ArduPilotPlugin --parallel "$jobs"
(
    cd "$ap"
    git submodule update --init --recursive --jobs "$jobs"
    ./waf configure --board sitl
    ./waf rover -j "$jobs"
)
