#!/usr/bin/env bash
# Start the lift-sim physics bridge, then ArduPlane SITL using the JSON backend.
#
#   scripts/run_sitl.sh aircraft/v1-tandem.yaml [extra sim_vehicle.py args...]
#
# Environment:
#   ARDUPILOT_HOME  ArduPilot checkout (default: ../ardupilot next to this repo)
#   PYTHON          python with lift-sim installed (default: python3)
#   KEEP_EEPROM=1   keep SITL's saved parameters instead of wiping them (-w). Wiping is the
#                   default so the generated params from the yaml always apply.
#   SIM_CSV         also log the physics state to this CSV file
#   SIM_VIZ=1       open the Meshcat 3D view
#   SIM_CONSOLE=0   start without MAVProxy's --console and --map windows
set -euo pipefail

if [[ $# -lt 1 ]]; then
    echo "usage: $0 <aircraft.yaml> [extra sim_vehicle.py args...]" >&2
    exit 2
fi
AIRCRAFT="$(realpath "$1")"
shift
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDUPILOT_HOME="${ARDUPILOT_HOME:-$(realpath -m "$REPO/../ardupilot")}"
PYTHON="${PYTHON:-python3}"
NAME="$(basename "$AIRCRAFT" .yaml)"
SIM_VEHICLE="$ARDUPILOT_HOME/Tools/autotest/sim_vehicle.py"

if [[ ! -f "$SIM_VEHICLE" ]]; then
    echo "sim_vehicle.py not found at $SIM_VEHICLE; set ARDUPILOT_HOME" >&2
    exit 1
fi

cd "$REPO"
# 1. Validate the aircraft and generate its ArduPilot actuator mapping.
"$PYTHON" -m lift_config "$AIRCRAFT" --params "build/$NAME.parm"

PARAM_ARGS=(--add-param-file "$REPO/params/sitl-common.parm"
            --add-param-file "$REPO/build/$NAME.parm")
if [[ -f "$REPO/params/$NAME-tuning.parm" ]]; then
    PARAM_ARGS+=(--add-param-file "$REPO/params/$NAME-tuning.parm")
fi
WIPE=(-w)
if [[ "${KEEP_EEPROM:-0}" == "1" ]]; then
    WIPE=()
fi
UI=(--console --map)
if [[ "${SIM_CONSOLE:-1}" == "0" ]]; then
    UI=()
fi

# 2. Start the physics bridge in the background; stop it when this script exits.
BRIDGE_ARGS=("$AIRCRAFT")
if [[ -n "${SIM_CSV:-}" ]]; then BRIDGE_ARGS+=(--csv "$SIM_CSV"); fi
if [[ "${SIM_VIZ:-0}" == "1" ]]; then BRIDGE_ARGS+=(--viz); fi
"$PYTHON" "$REPO/sitl_bridge.py" "${BRIDGE_ARGS[@]}" &
BRIDGE_PID=$!
trap 'kill "$BRIDGE_PID" 2>/dev/null || true' EXIT INT TERM
sleep 2
if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo "physics bridge failed to start" >&2
    exit 1
fi

# 3. Start SITL with the JSON backend (it connects to the bridge on 127.0.0.1:9002).
"$SIM_VEHICLE" -v ArduPlane -f JSON "${UI[@]}" "${WIPE[@]}" "${PARAM_ARGS[@]}" "$@"
