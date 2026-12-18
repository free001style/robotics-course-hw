#!/usr/bin/env bash
# Start only simulated Rover. The default path follows the course repository.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ap="${ARDUPILOT_DIR:-$root/3rdparty/ardupilot}"
sim="$ap/Tools/autotest/sim_vehicle.py"
command -v mavproxy.py >/dev/null || { echo 'Activate the MAVProxy environment.' >&2; exit 1; }
mkdir -p "$root/sitl"
cd "$root/sitl"
if [[ -n "${ARDUROVER_BIN:-}" ]]; then
    [[ -x "$ARDUROVER_BIN" ]] || { echo 'Invalid ARDUROVER_BIN' >&2; exit 1; }
    # Prebuilt SITL on a headless host. No external autopilot or broadcast.
    "$ARDUROVER_BIN" --model JSON --defaults "$root/wildthumper.parm" \
        --home=-35.363262,149.165237,584,90 --sim-address=127.0.0.1 \
        --serial0=udpclient:127.0.0.1:14564 --serial1=none --serial2=none \
        >ardurover.log 2>&1 &
    pid=$!
    cleanup() { kill -TERM "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; }
    trap cleanup EXIT
    sleep 1
    kill -0 "$pid" 2>/dev/null || { tail -30 ardurover.log; exit 1; }
    mavproxy.py --master=udpin:127.0.0.1:14564 --aircraft=wildthumper "$@"
    exit $?
fi
[[ -x "$sim" && -x "$ap/build/sitl/bin/ardurover" ]] || {
    echo 'Run ./tools/build-sitl.sh first or set ARDUPILOT_DIR.' >&2; exit 1; }
exec "$sim" -N -v Rover --model JSON --aircraft wildthumper \
    --add-param-file="$root/wildthumper.parm" \
    --out 127.0.0.1:14550 --out 127.0.0.1:14551 "$@"
