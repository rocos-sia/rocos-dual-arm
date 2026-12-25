#!/usr/bin/env bash
# Run after building the SDKs, private simulator and local device executables.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 1 || -e "$1" ]]; then
    echo "usage: bash tests/device_matrix.sh NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
out=$1
app=${DUALARM_ROOT:-../rocos-app}
prefix=${DUALARM_PREFIX:-$app/build/sync-dual/prefix}
v4=${V4_ROOT:-../rocos-app-v4}
sim=${SIM_PREFIX:-$v4/build/v4-sim}
replay=${REPLAY:-$v4/build/sync-v4/prefix/bin/streaming_replay}
export LD_LIBRARY_PATH="$sim/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
mkdir -p "$out"
for model in legacy shoulder; do
    opts=()
    if [[ $model == shoulder ]]; then opts+=(--shoulder); fi
    for scenario in split-rate position-only paired independent expire-arm; do
        args=()
        if [[ $scenario != paired ]]; then args+=("--$scenario"); fi
        duration=61
        if [[ $scenario == expire-arm ]]; then duration=10; fi
        run=$out/$model-$scenario
        python3 tests/device_simulation.py --dualarm "$app" --app-prefix "$prefix" \
            --sim "$sim/bin/rocos_mujoco_sim" --output "$run" --seconds "$duration" \
            "${opts[@]}" "${args[@]}"
        python3 tests/device_metrics.py "$run"
        python3 "$app/scripts/verify_streaming_traces.py" --binary "$replay" "$run"
    done
done
