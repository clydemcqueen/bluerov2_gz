#!/usr/bin/env bash
set -euo pipefail

SIM_WORLD="${SIM_WORLD:-bluerov2_ping.world}"
SIM_HEADLESS="${SIM_HEADLESS:-0}"
SIM_RUN_ARDUSUB="${SIM_RUN_ARDUSUB:-1}"
SIM_WIPE="${SIM_WIPE:-1}"
SIM_HOME="${SIM_HOME:-33.810313,-118.393867,-0.1,0}"
SIM_MAV_OUT="${SIM_MAV_OUT:-127.0.0.1:14550}"
SIM_SPEEDUP="${SIM_SPEEDUP:-1}"
SIM_GZ_VERBOSITY="${SIM_GZ_VERBOSITY:-3}"

GZ_PID=""
ARDUSUB_PID=""
CLEANED_UP=0

cleanup() {
    if [ "$CLEANED_UP" -eq 1 ]; then
        return
    fi
    CLEANED_UP=1
    trap - INT TERM EXIT
    set +e

    if [ -n "$ARDUSUB_PID" ] && kill -0 "$ARDUSUB_PID" 2>/dev/null; then
        kill -TERM "$ARDUSUB_PID" 2>/dev/null
        for _ in $(seq 1 25); do
            kill -0 "$ARDUSUB_PID" 2>/dev/null || break
            sleep 0.2
        done
        if kill -0 "$ARDUSUB_PID" 2>/dev/null; then
            kill -KILL "$ARDUSUB_PID" 2>/dev/null
        fi
        wait "$ARDUSUB_PID" 2>/dev/null
    fi

    if [ -n "$GZ_PID" ] && kill -0 "$GZ_PID" 2>/dev/null; then
        kill -TERM "$GZ_PID" 2>/dev/null
        for _ in $(seq 1 25); do
            kill -0 "$GZ_PID" 2>/dev/null || break
            sleep 0.2
        done
        if kill -0 "$GZ_PID" 2>/dev/null; then
            kill -KILL "$GZ_PID" 2>/dev/null
        fi
        wait "$GZ_PID" 2>/dev/null
    fi
}

on_signal() {
    cleanup
    exit 0
}

trap on_signal INT TERM
trap cleanup EXIT

cd /workspace/run

GZ_ARGS=(sim -r -v "$SIM_GZ_VERBOSITY")
if [ "$SIM_HEADLESS" = "1" ]; then
    GZ_ARGS=(sim -s -r --headless-rendering --render-engine-server ogre2 -v "$SIM_GZ_VERBOSITY")
fi
GZ_ARGS+=("$SIM_WORLD")

echo "Starting Gazebo: gz ${GZ_ARGS[*]}"
gz "${GZ_ARGS[@]}" &
GZ_PID=$!

PIDS=("$GZ_PID")

if [ "$SIM_RUN_ARDUSUB" = "1" ]; then
    sleep 1
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Error: Gazebo exited before ArduSub could start." >&2
        wait "$GZ_PID"
        exit 1
    fi

    ARDUSUB_ARGS=(
        -M JSON
        -I0
        --home "$SIM_HOME"
        --defaults /workspace/run/defaults.parm
        --serial0 tcp:0
        --serial1 "udpclient:${SIM_MAV_OUT}"
        --speedup "$SIM_SPEEDUP"
    )
    if [ "$SIM_WIPE" = "1" ]; then
        ARDUSUB_ARGS+=(--wipe)
    fi

    echo "Starting ArduSub: /workspace/bin/ardusub ${ARDUSUB_ARGS[*]}"
    /workspace/bin/ardusub "${ARDUSUB_ARGS[@]}" > >(tee /workspace/run/ardusub.log) 2>&1 &
    ARDUSUB_PID=$!
    PIDS+=("$ARDUSUB_PID")
fi

# Exit as soon as either Gazebo or ArduSub exits, then clean up the other
wait -n "${PIDS[@]}"
STATUS=$?
cleanup
exit "$STATUS"
