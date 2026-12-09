#!/usr/bin/env bash
set -euo pipefail

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
source "$DIR/common.sh"

USER_UID=$(id -u)
USER_GID=$(id -g)
RENDER_GID=$(getent group render 2>/dev/null | cut -d: -f3 || true)
RENDER_GID="${RENDER_GID:-992}"

docker build \
    --build-arg USER_UID="$USER_UID" \
    --build-arg USER_GID="$USER_GID" \
    --build-arg RENDER_GID="$RENDER_GID" \
    -f "$DIR/Dockerfile" \
    -t "$IMAGE_TAG" \
    "$@" \
    "$DIR/.."
