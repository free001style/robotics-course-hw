#!/usr/bin/env bash
# Optional end-to-end laboratory run. Uses an isolated X display and localhost SITL.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source install/setup.bash
[[ -x "${ARDUROVER_BIN:-}" ]] || { echo 'Set ARDUROVER_BIN to a local ArduRover SITL binary.' >&2; exit 1; }
for program in Xvfb xauth xwd vpxenc gz ros2 openssl convert g++; do command -v "$program" >/dev/null; done
export GZ_PARTITION="lab_check_${USER:-sim}_$$"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}" ROS_LOCALHOST_ONLY=1 GZ_IP=127.0.0.1
export RCUTILS_COLORIZED_OUTPUT=0 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
umask 077
mkdir -p log
out="$(mktemp -d "$PWD/log/record-XXXXXXXX")"
echo "$out"
export XDG_RUNTIME_DIR="$out/runtime"
mkdir -p "$XDG_RUNTIME_DIR"
export DISPLAY="${LAB_DISPLAY:-:188}"
export XAUTHORITY="$out/authority"
touch "$XAUTHORITY"
xauth -f "$XAUTHORITY" add "$DISPLAY" . "$(openssl rand -hex 16)"
runpid=; xpid=; drive=; arm=; verify=; tele=; panel=; video=
stop_all(){
    for pid in "$arm" "$verify" "$tele" "$panel" "$drive" "$runpid"; do
        if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi
    done
    if [[ -n "$runpid" ]]; then
        for i in {1..40}; do kill -0 "$runpid" 2>/dev/null || break; sleep .25; done
        kill -TERM -- "-$runpid" 2>/dev/null || :
    fi
    for pid in "$panel" "$tele" "$xpid" "$drive" "$video"; do
        if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
    done
}
trap stop_all EXIT
g++ -std=c++17 -O3 tools/record/screen.cc -l:libX11.so.6 -o "$out/screen"
Xvfb "$DISPLAY" -auth "$XAUTHORITY" -nolisten tcp -screen 0 1600x760x24 +extension GLX >"$out/x.log" 2>&1 &
xpid=$!
sleep 1
kill -0 "$xpid"
setsid env --default-signal=INT,QUIT,TERM ./gazebo-mobile-robot-start.sh headless:=true rviz:=true >"$out/launch.log" 2>&1 &
runpid=$!
for i in {1..40}; do
    kill -0 "$runpid" || { tail -22 "$out/launch.log"; exit 1; }
    if gz topic -l | grep -Fx /joint_states >/dev/null; then break; fi
    sleep .5
done
gz topic -l | grep -Fx /joint_states
if grep -qE 'Failed to load system plugin|process has died|Caught exception' "$out/launch.log"; then
    tail -30 "$out/launch.log"
    exit 1
fi
env -u PYTHONPATH -u LD_LIBRARY_PATH "${LAB_AUX_PYTHON:-python3}" tools/record/drive.py "$out" >"$out/control.log" 2>&1 &
drive=$!
python3 tools/record/telemetry.py "$out/telemetry.csv" >"$out/telemetry.log" 2>&1 & tele=$!
env -u PYTHONPATH -u LD_LIBRARY_PATH "${LAB_AUX_PYTHON:-python3}" tools/record/panel.py "$out" >"$out/panel.log" 2>&1 & panel=$!
for i in {1..150}; do
    if [[ -e "$out/armed-$$" ]]; then break; fi
    if ! kill -0 "$drive" 2>/dev/null; then tail -20 "$out/control.log"; tail -16 "$out/console.log"; exit 1; fi
    sleep .5
done
test -e "$out/armed-$$"
kill -0 "$panel" "$tele"
"$out/screen" 17 | vpxenc --codec=vp8 --i420 --width=1600 --height=760 --fps=15/1 --threads=4 --rt --cpu-used=4 --target-bitrate=2400 --webm -o "$out/demo.webm" - 2>"$out/encode.log" &
video=$!
ros2 run basic_robot verify_demo >"$out/verify.log" 2>&1 & verify=$!
ros2 run basic_robot arm_demo >"$out/arm.log" 2>&1 & arm=$!
sleep 3.8
xwd -root -silent | convert xwd:- "$out/rviz.png"
sleep 3.1
xwd -root -silent | convert xwd:- "$out/turn.png"
wait "$drive"
wait "$video"
wait "$arm"
wait "$verify"
cat "$out/verify.log"
grep -q 'PASS:' "$out/verify.log"
echo "Video and logs saved in $out"
