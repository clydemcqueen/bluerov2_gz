#!/usr/bin/env bash
set -euo pipefail

# test.sh - Run headless automated Gazebo + ArduSub pytest suites inside Docker
#           Uses isolated container networking (no --net=host) so tests never
#           interfere with live manual sim.sh or Cockpit sessions.

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
REPO_DIR="$(realpath "$DIR/..")"
source "$DIR/common.sh"

AP_HOME="$(find_ardupilot_home "$REPO_DIR" || true)"
ARDUSUB_BIN="${AP_HOME:+${AP_HOME}/build/sitl/bin/ardusub}"
PROJECT_DIR=""
SPEEDUP="2"
GRAPHICS="auto"
ARTIFACTS_DIR=""
CMD_ARGS=()

usage() {
    cat <<EOF
Usage: $(basename "$0") [options] [-- <command...>]

Run headless automated Gazebo + ArduSub tests inside Docker using isolated
networking (safe to run alongside manual sim.sh / Host Cockpit).

Options:
  --ardusub <path>        Path to host ArduSub SITL binary
                          (default: \$ARDUPILOT_HOME/build/sitl/bin/ardusub)
  --project <dir>         External project dir to mount at /workspace/project
                          (default: run inside /workspace/bluerov2_gz)
  --speedup <N>           ArduSub SITL speedup factor (default: $SPEEDUP)
  --graphics <auto|nvidia|intel|cpu>
                          Graphics backend (default: $GRAPHICS)
  --artifacts-dir <dir>   Output directory for logs and ground_truth.csv
                          (default: <project_or_repo>/test_artifacts/<timestamp>)
  -h, --help              Show this help message

Examples:
  $(basename "$0")
  $(basename "$0") --speedup 5 -- pytest tests/ -v -s
  $(basename "$0") --project ~/host_ws/surftrak2 -- pytest tests_gz/ -v
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --ardusub)
            ARDUSUB_BIN="${2:?Missing argument for --ardusub}"
            shift 2
            ;;
        --project)
            PROJECT_DIR="${2:?Missing argument for --project}"
            shift 2
            ;;
        --speedup)
            SPEEDUP="${2:?Missing argument for --speedup}"
            shift 2
            ;;
        --graphics)
            GRAPHICS="${2:?Missing argument for --graphics}"
            shift 2
            ;;
        --artifacts-dir)
            ARTIFACTS_DIR="${2:?Missing argument for --artifacts-dir}"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        --)
            shift
            CMD_ARGS=("$@")
            break
            ;;
        *)
            echo "Error: Unknown option '$1'" >&2
            echo "Run '$(basename "$0") --help' for usage." >&2
            exit 1
            ;;
    esac
done

if [ "${#CMD_ARGS[@]}" -eq 0 ]; then
    CMD_ARGS=(pytest tests/ -v)
fi

if [ -z "$ARDUSUB_BIN" ] || [ ! -x "$ARDUSUB_BIN" ]; then
    CHECKED_PATH="${ARDUSUB_BIN:-$REPO_DIR/../ardupilot/build/sitl/bin/ardusub}"
    cat >&2 <<EOF
Error: ArduSub SITL binary not found or not executable at:
  $CHECKED_PATH

Build ArduSub SITL on the host first, for example:
  cd /home/clyde/host_ws/ardupilot
  ./waf configure --board sitl
  ./waf sub

Or pass an explicit binary path with --ardusub <path>.
EOF
    exit 1
fi
ARDUSUB_BIN="$(realpath "$ARDUSUB_BIN")"

if [ -n "$PROJECT_DIR" ]; then
    if [ ! -d "$PROJECT_DIR" ]; then
        echo "Error: Project directory not found: $PROJECT_DIR" >&2
        exit 1
    fi
    PROJECT_DIR="$(realpath "$PROJECT_DIR")"
fi

BASE_OUT_DIR="${PROJECT_DIR:-$REPO_DIR}"
if [ -z "$ARTIFACTS_DIR" ]; then
    ARTIFACTS_DIR="$BASE_OUT_DIR/test_artifacts/$(date +%Y%m%d_%H%M%S)"
fi
mkdir -p "$ARTIFACTS_DIR"
ARTIFACTS_DIR="$(realpath "$ARTIFACTS_DIR")"

# Locate ArduSub default_params directory (for sub.parm / sub-6dof.parm)
DEFAULT_PARAMS_DIR=""
CANDIDATES=()
if [ -n "${ARDUPILOT_HOME:-}" ]; then
    CANDIDATES+=("${ARDUPILOT_HOME}/Tools/autotest/default_params")
fi
CANDIDATES+=(
    "$(dirname "$ARDUSUB_BIN")/../../../Tools/autotest/default_params"
    "$REPO_DIR/../ardupilot/Tools/autotest/default_params"
)
for cand in "${CANDIDATES[@]}"; do
    if [ -d "$cand" ]; then
        DEFAULT_PARAMS_DIR="$(realpath "$cand")"
        break
    fi
done

ensure_image "$IMAGE_TAG" "$DIR"
GRAPHICS=$(detect_graphics "$GRAPHICS")

echo "Graphics mode : $GRAPHICS (headless)"
echo "ArduSub       : $ARDUSUB_BIN (speedup=$SPEEDUP)"
echo "Artifacts dir : $ARTIFACTS_DIR"
if [ -n "$PROJECT_DIR" ]; then
    echo "Project dir   : $PROJECT_DIR"
fi
echo "Command       : ${CMD_ARGS[*]}"

CONTAINER_NAME="bluerov2_test_$$"
WORKDIR_IN_CONTAINER="/workspace/bluerov2_gz"

DOCKER_ARGS=(
    --rm
    --init
    --name "$CONTAINER_NAME"
    -v /etc/localtime:/etc/localtime:ro
    -v "$REPO_DIR:/workspace/bluerov2_gz"
    -v "$ARDUSUB_BIN:/workspace/bin/ardusub:ro"
    -v "$ARTIFACTS_DIR:/workspace/artifacts"
    -e "PYTHONPATH=/workspace/bluerov2_gz"
    -e "BLUEROV2_REPO_DIR=/workspace/bluerov2_gz"
    -e "BLUEROV2_ARDUSUB_BIN=/workspace/bin/ardusub"
    -e "BLUEROV2_ARTIFACTS_DIR=/workspace/artifacts"
    -e "BLUEROV2_TEST_SPEEDUP=$SPEEDUP"
)

if [ -n "$DEFAULT_PARAMS_DIR" ]; then
    DOCKER_ARGS+=(
        -v "$DEFAULT_PARAMS_DIR:/workspace/default_params:ro"
        -e "BLUEROV2_DEFAULT_PARAMS_DIR=/workspace/default_params"
    )
fi

if [ -n "$PROJECT_DIR" ]; then
    DOCKER_ARGS+=(-v "$PROJECT_DIR:/workspace/project")
    WORKDIR_IN_CONTAINER="/workspace/project"
fi

DOCKER_ARGS+=(-w "$WORKDIR_IN_CONTAINER")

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

STOP_REQUESTED=0
stop_container() {
    if [ "$STOP_REQUESTED" -eq 0 ]; then
        STOP_REQUESTED=1
        echo ""
        echo "Stopping test container $CONTAINER_NAME..."
        docker stop -t 5 "$CONTAINER_NAME" >/dev/null 2>&1 || true
    fi
}
trap stop_container INT TERM

set +e
docker run "${DOCKER_ARGS[@]}" "$IMAGE_TAG" "${CMD_ARGS[@]}" </dev/null &
DOCKER_PID=$!
wait "$DOCKER_PID"
EXIT_CODE=$?
if [ "$STOP_REQUESTED" -eq 1 ]; then
    wait "$DOCKER_PID" 2>/dev/null || true
    EXIT_CODE=130
fi
trap - INT TERM
set -e

echo ""
echo "Test run finished (exit code: $EXIT_CODE)."
echo "Artifacts: $ARTIFACTS_DIR"
exit "$EXIT_CODE"
