#!/usr/bin/env bash
set -euo pipefail

# sim.sh - Launch Gazebo Harmonic + ArduSub SITL in Docker for manual testing

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
REPO_DIR="$(realpath "$DIR/..")"
source "$DIR/common.sh"

WORLD="bluerov2_ping.world"
FRAME="vectored"
AP_HOME="$(find_ardupilot_home "$REPO_DIR" || true)"
ARDUSUB_BIN="${AP_HOME:+${AP_HOME}/build/sitl/bin/ardusub}"
PARAM_FILES=()
LUA_FILES=()
NO_DEFAULT_PARAMS=0
HOME_LOC="33.810313,-118.393867,-0.1,0"
MAV_OUT="127.0.0.1:14550"
GRAPHICS="auto"
HEADLESS=0
WIPE=1
RUN_DIR=""
SPEEDUP="1"
RUN_ARDUSUB=1
GZ_VERBOSITY="3"

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]

Launch Gazebo Harmonic + ArduSub SITL in Docker (--net=host) for manual testing

Options:
  --world <name|path>     World file or name in worlds/ (default: $WORLD)
  --frame <vectored|vectored_6dof>
                          Select default ArduSub frame params (default: $FRAME)
  --ardusub <path>        Path to host ArduSub SITL binary
                          (default: \$ARDUPILOT_HOME/build/sitl/bin/ardusub)
  --params <file>         Parameter file to append (repeatable)
  --no-default-params     Do not prepend ArduSub sub.parm / sub-6dof.parm
  --lua <file>            Lua script to stage in <run-dir>/scripts/ (repeatable)
  --home <lat,lon,alt,yaw>
                          SITL start location (default: $HOME_LOC)
  --out <host:port>       MAVLink UDP target (default: $MAV_OUT)
  --graphics <auto|nvidia|intel|cpu>
                          Graphics backend (default: $GRAPHICS)
  --headless              Run gz sim headless (-s) without X11 GUI
  --no-wipe               Omit --wipe to preserve eeprom.bin in --run-dir
  --run-dir <dir>         Working directory for logs/eeprom/scripts
                          (default: $REPO_DIR/runs/<timestamp>)
  --speedup <N>           SITL speedup factor (default: $SPEEDUP)
  --gz-verbosity <0-4>    Gazebo verbosity level (default: $GZ_VERBOSITY)
  --no-ardusub            Launch Gazebo only (do not start ArduSub)
  -h, --help              Show this help message

Example:
  $(basename "$0") \\
    --world bluerov2_ping.world \\
    --ardusub /path/to/ardupilot/build/sitl/bin/ardusub \\
    --params /path/to/params/test.params \\
    --lua /path/to/scripts/test.lua
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --world)
            WORLD="${2:?Missing argument for --world}"
            shift 2
            ;;
        --frame)
            FRAME="${2:?Missing argument for --frame}"
            shift 2
            ;;
        --ardusub)
            ARDUSUB_BIN="${2:?Missing argument for --ardusub}"
            shift 2
            ;;
        --params)
            PARAM_FILES+=("${2:?Missing argument for --params}")
            shift 2
            ;;
        --no-default-params)
            NO_DEFAULT_PARAMS=1
            shift
            ;;
        --lua)
            LUA_FILES+=("${2:?Missing argument for --lua}")
            shift 2
            ;;
        --home)
            HOME_LOC="${2:?Missing argument for --home}"
            shift 2
            ;;
        --out)
            MAV_OUT="${2:?Missing argument for --out}"
            shift 2
            ;;
        --graphics)
            GRAPHICS="${2:?Missing argument for --graphics}"
            shift 2
            ;;
        --headless)
            HEADLESS=1
            shift
            ;;
        --no-wipe)
            WIPE=0
            shift
            ;;
        --run-dir)
            RUN_DIR="${2:?Missing argument for --run-dir}"
            shift 2
            ;;
        --speedup)
            SPEEDUP="${2:?Missing argument for --speedup}"
            shift 2
            ;;
        --gz-verbosity)
            GZ_VERBOSITY="${2:?Missing argument for --gz-verbosity}"
            shift 2
            ;;
        --no-ardusub)
            RUN_ARDUSUB=0
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Error: Unknown option '$1'" >&2
            echo "Run '$(basename "$0") --help' for usage." >&2
            exit 1
            ;;
    esac
done

case "$FRAME" in
    vectored|vectored_6dof)
        ;;
    *)
        echo "Error: Unsupported --frame '$FRAME' (expected 'vectored' or 'vectored_6dof')." >&2
        exit 1
        ;;
esac

if [ "$RUN_ARDUSUB" -eq 1 ]; then
    if [ -z "$ARDUSUB_BIN" ] || [ ! -x "$ARDUSUB_BIN" ]; then
        CHECKED_PATH="${ARDUSUB_BIN:-$REPO_DIR/../ardupilot/build/sitl/bin/ardusub}"
        cat >&2 <<EOF
Error: ArduSub SITL binary not found or not executable at:
  $CHECKED_PATH

Build ArduSub SITL on the host first, for example:
  cd /path/to/ardupilot
  ./waf configure --board sitl
  ./waf sub

Or pass an explicit binary path with --ardusub <path>, or use --no-ardusub.
EOF
        exit 1
    fi
    ARDUSUB_BIN="$(realpath "$ARDUSUB_BIN")"
fi

if [ "${#PARAM_FILES[@]}" -gt 0 ]; then
    for f in "${PARAM_FILES[@]}"; do
        if [ ! -f "$f" ]; then
            echo "Error: Parameter file not found: $f" >&2
            exit 1
        fi
    done
fi

if [ "${#LUA_FILES[@]}" -gt 0 ]; then
    for f in "${LUA_FILES[@]}"; do
        if [ ! -f "$f" ]; then
            echo "Error: Lua script not found: $f" >&2
            exit 1
        fi
    done
fi

if [ -z "$RUN_DIR" ]; then
    RUN_DIR="$REPO_DIR/runs/$(date +%Y%m%d_%H%M%S)"
fi
mkdir -p "$RUN_DIR/scripts"
RUN_DIR="$(realpath "$RUN_DIR")"

# Resolve world path: if it is an existing host file outside $REPO_DIR/worlds, stage it into $RUN_DIR
SIM_WORLD="$WORLD"
if [ -f "$WORLD" ]; then
    WORLD_ABS="$(realpath "$WORLD")"
    if [[ "$WORLD_ABS" == "$REPO_DIR/worlds/"* ]]; then
        SIM_WORLD="/workspace/bluerov2_gz/worlds/${WORLD_ABS#"$REPO_DIR/worlds/"}"
    else
        WORLD_BASE="$(basename "$WORLD_ABS")"
        cp "$WORLD_ABS" "$RUN_DIR/$WORLD_BASE"
        SIM_WORLD="/workspace/run/$WORLD_BASE"
    fi
fi

# Stage Lua scripts
if [ "${#LUA_FILES[@]}" -gt 0 ]; then
    for f in "${LUA_FILES[@]}"; do
        cp "$(realpath "$f")" "$RUN_DIR/scripts/"
    done
fi

# Compose defaults.parm
DEFAULTS_PARM="$RUN_DIR/defaults.parm"
: > "$DEFAULTS_PARM"

if [ "$NO_DEFAULT_PARAMS" -eq 0 ] && [ "$RUN_ARDUSUB" -eq 1 ]; then
    DEFAULT_PARAM_NAME="sub.parm"
    if [ "$FRAME" = "vectored_6dof" ]; then
        DEFAULT_PARAM_NAME="sub-6dof.parm"
    fi

    BASE_PARM=""
    CANDIDATES=()
    if [ -n "${ARDUPILOT_HOME:-}" ]; then
        CANDIDATES+=("${ARDUPILOT_HOME}/Tools/autotest/default_params/${DEFAULT_PARAM_NAME}")
    fi
    CANDIDATES+=(
        "$(dirname "$ARDUSUB_BIN")/../../../Tools/autotest/default_params/${DEFAULT_PARAM_NAME}"
        "$REPO_DIR/../ardupilot/Tools/autotest/default_params/${DEFAULT_PARAM_NAME}"
    )
    for cand in "${CANDIDATES[@]}"; do
        if [ -f "$cand" ]; then
            BASE_PARM="$(realpath "$cand")"
            break
        fi
    done

    if [ -n "$BASE_PARM" ]; then
        {
            echo "# === $BASE_PARM ==="
            cat "$BASE_PARM"
            echo ""
        } >> "$DEFAULTS_PARM"
    else
        echo "Warning: Could not find default '$DEFAULT_PARAM_NAME'; proceeding without base ArduSub defaults." >&2
    fi
fi

if [ "${#PARAM_FILES[@]}" -gt 0 ]; then
    for f in "${PARAM_FILES[@]}"; do
        f_abs="$(realpath "$f")"
        {
            echo "# === $f_abs ==="
            cat "$f_abs"
            echo ""
        } >> "$DEFAULTS_PARM"
    done
fi

ensure_image "$IMAGE_TAG" "$DIR"
GRAPHICS=$(detect_graphics "$GRAPHICS")

echo "Run directory : $RUN_DIR"
echo "World         : $SIM_WORLD"
echo "Graphics mode : $GRAPHICS (headless=$HEADLESS)"
if [ "$RUN_ARDUSUB" -eq 1 ]; then
    echo "ArduSub       : $ARDUSUB_BIN (frame=$FRAME, wipe=$WIPE, speedup=$SPEEDUP)"
    echo "MAVLink out   : udpclient:$MAV_OUT (GCS: udpin:0.0.0.0:${MAV_OUT##*:})"
fi

CONTAINER_NAME="bluerov2_sim_$$"

DOCKER_ARGS=(
    --rm
    --init
    --name "$CONTAINER_NAME"
    --net=host
    -v /etc/localtime:/etc/localtime:ro
    -v "$REPO_DIR:/workspace/bluerov2_gz"
    -v "$RUN_DIR:/workspace/run"
    -e "SIM_WORLD=$SIM_WORLD"
    -e "SIM_HEADLESS=$HEADLESS"
    -e "SIM_RUN_ARDUSUB=$RUN_ARDUSUB"
    -e "SIM_WIPE=$WIPE"
    -e "SIM_HOME=$HOME_LOC"
    -e "SIM_MAV_OUT=$MAV_OUT"
    -e "SIM_SPEEDUP=$SPEEDUP"
    -e "SIM_GZ_VERBOSITY=$GZ_VERBOSITY"
)

if [ "$RUN_ARDUSUB" -eq 1 ]; then
    DOCKER_ARGS+=(-v "$ARDUSUB_BIN:/workspace/bin/ardusub:ro")
fi

GRAPHICS_STR="$(get_graphics_flags "$GRAPHICS")"
if [ -n "$GRAPHICS_STR" ]; then
    read -r -a GRAPHICS_FLAGS <<< "$GRAPHICS_STR"
    DOCKER_ARGS+=("${GRAPHICS_FLAGS[@]}")
fi

if [ "$GRAPHICS" = "intel" ] || [ "$GRAPHICS" = "nvidia" ]; then
    DRI_STR="$(get_dri_group_flags)"
    if [ -n "$DRI_STR" ]; then
        read -r -a DRI_FLAGS <<< "$DRI_STR"
        DOCKER_ARGS+=("${DRI_FLAGS[@]}")
    fi
fi

if [ "$HEADLESS" -eq 0 ]; then
    X11_STR="$(get_x11_flags)"
    if [ -n "$X11_STR" ]; then
        read -r -a X11_FLAGS <<< "$X11_STR"
        DOCKER_ARGS+=("${X11_FLAGS[@]}")
    fi
fi

STOP_REQUESTED=0
stop_container() {
    if [ "$STOP_REQUESTED" -eq 0 ]; then
        STOP_REQUESTED=1
        echo ""
        echo "Stopping container $CONTAINER_NAME..."
        docker stop -t 5 "$CONTAINER_NAME" >/dev/null 2>&1 || true
    fi
}
trap stop_container INT TERM

set +e
docker run "${DOCKER_ARGS[@]}" "$IMAGE_TAG" /workspace/bluerov2_gz/docker/sim_entrypoint.sh </dev/null &
DOCKER_PID=$!
wait "$DOCKER_PID"
EXIT_CODE=$?
# If wait returned early due to a trapped signal, wait for docker run to finish stopping
if [ "$STOP_REQUESTED" -eq 1 ]; then
    wait "$DOCKER_PID" 2>/dev/null || true
    EXIT_CODE=0
fi
trap - INT TERM
set -e

echo ""
echo "Session finished (exit code: $EXIT_CODE)."
echo "Run artifacts : $RUN_DIR"
if [ -d "$RUN_DIR/logs" ]; then
    BIN_LOGS=$(find "$RUN_DIR/logs" -maxdepth 1 -name '*.BIN' 2>/dev/null | sort || true)
    if [ -n "$BIN_LOGS" ]; then
        echo "Dataflash logs:"
        echo "$BIN_LOGS" | sed 's/^/  /'
    fi
fi

exit "$EXIT_CODE"
