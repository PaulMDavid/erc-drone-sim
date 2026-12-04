#!/usr/bin/env bash
# Demo: dronesim (with 3D view) + ArduCopter SITL + scripted square flight.
#
#   ARDUPILOT_DIR  ArduPilot checkout with `./waf copter` built   (required)
#   PYTHON         python with pymavlink                          (default: python3)
#   VEHICLE        vehicle TOML  (default: the TEST FIXTURE quad, not the MAVEX)
#   SCENARIO       scenario TOML (default: config/scenarios/breezy.toml)
#   HOME_LOCATION  lat,lon,alt_m,heading_deg (default: TU Berlin main campus)
#   AP_PARAMS      extra ArduPilot param file (default: config/ardupilot/demo_5inch.parm)
#   CAD_MESHES     STL directory to draw on the drone (default: ../cad/out/meshes if present)
#   CAD_PROP_PLANE_MM  prop-plane height in the CAD frame (default: 9.2, from the prop meshes)
#
# Needs `rerun` 0.43.2 on PATH for the 3D view.
set -euo pipefail
cd "$(dirname "$0")/.."

: "${ARDUPILOT_DIR:?set ARDUPILOT_DIR to your ArduPilot checkout}"
PYTHON=${PYTHON:-python3}
VEHICLE=${VEHICLE:-crates/physics/tests/fixtures/test_quad.toml}
SCENARIO=${SCENARIO:-config/scenarios/breezy.toml}
HOME_LOC=${HOME_LOCATION:-52.5125,13.3269,34,0}
AP_PARAMS=${AP_PARAMS:-config/ardupilot/demo_5inch.parm}
CAD_MESHES=${CAD_MESHES:-../cad/out/meshes}
CAD_PROP_PLANE_MM=${CAD_PROP_PLANE_MM:-9.2}
AP_PARAMS=$(realpath "$AP_PARAMS")
if pgrep -x arducopter >/dev/null || pgrep -x dronesim >/dev/null; then
    echo "another arducopter/dronesim is running; stop it first (pkill -x arducopter; pkill -x dronesim)" >&2
    exit 1
fi
WORK=$(mktemp -d)

cargo build --release --features viewer
DRONESIM=$(cargo metadata --format-version 1 --no-deps | "$PYTHON" -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')/release/dronesim

cleanup() { kill "${PIDS[@]}" 2>/dev/null || true; }
trap cleanup EXIT
PIDS=()

VIEW=(--viewer)
[[ -d $CAD_MESHES ]] && VIEW+=(--cad-meshes "$CAD_MESHES" --cad-prop-plane-mm "$CAD_PROP_PLANE_MM")
"$DRONESIM" sitl --vehicle "$VEHICLE" --scenario "$SCENARIO" "${VIEW[@]}" &
PIDS+=($!)

AP=$ARDUPILOT_DIR
(cd "$WORK" && "$AP/build/sitl/bin/arducopter" --model JSON:127.0.0.1 --speedup 1 -I0 \
    --home "$HOME_LOC" \
    --defaults "$AP/Tools/autotest/default_params/copter.parm,$AP/Tools/autotest/default_params/copter-X.parm,$AP_PARAMS" \
    > "$WORK/arducopter.log" 2>&1) &
PIDS+=($!)
echo "ArduCopter SITL log: $WORK/arducopter.log"

"$PYTHON" -u scripts/demo_flight.py
echo "demo done; close the viewer whenever you like"
