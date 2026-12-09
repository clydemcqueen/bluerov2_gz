#!/usr/bin/env bash
set -euo pipefail

# run.sh - Run bluerov2_gz Docker container for interactive shells or ad-hoc commands
#
# Usage:
#   ./run.sh [graphics: auto|nvidia|intel|cpu] [command...]
#
# Examples:
#   ./run.sh
#   ./run.sh cpu bash -c 'gz sim --version'
#   ./run.sh auto gz sim -v 3 -r bluerov2_ping.world

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
REPO_DIR="$(realpath "$DIR/..")"
source "$DIR/common.sh"

case "${1:-}" in
    auto|nvidia|intel|cpu)
        GRAPHICS="$1"
        shift
        ;;
    *)
        GRAPHICS="auto"
        ;;
esac

ensure_image "$IMAGE_TAG" "$DIR"

GRAPHICS=$(detect_graphics "$GRAPHICS")
echo "Using graphics mode: $GRAPHICS" >&2

DOCKER_ARGS=(
    --rm
    --net=host
    -v /etc/localtime:/etc/localtime:ro
    -v "$REPO_DIR:/workspace/bluerov2_gz"
)

# Graphics and DRI groups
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

# X11 forwarding when DISPLAY is available
X11_STR="$(get_x11_flags)"
if [ -n "$X11_STR" ]; then
    read -r -a X11_FLAGS <<< "$X11_STR"
    DOCKER_ARGS+=("${X11_FLAGS[@]}")
fi

# Mount ArduPilot checkout read-only if present
AP_HOME="$(find_ardupilot_home "$REPO_DIR" || true)"
if [ -n "$AP_HOME" ]; then
    DOCKER_ARGS+=(
        -v "$AP_HOME:/workspace/ardupilot:ro"
        -e "PATH=/workspace/ardupilot/build/sitl/bin:/home/bluerov2/venv/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
    )
fi

if [ $# -eq 0 ] || [ -t 0 ]; then
    if [ -t 0 ] && [ -t 1 ]; then
        DOCKER_ARGS+=(-it)
    elif [ -t 0 ]; then
        DOCKER_ARGS+=(-i)
    fi
fi

if [ $# -gt 0 ]; then
    exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_TAG" "$@"
else
    exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_TAG"
fi
