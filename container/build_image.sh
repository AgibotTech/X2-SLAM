#!/usr/bin/env bash
# Build the SLAM dependency image. Run as agi on the robot, from any directory.
set -euo pipefail

WS_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
IMAGE=${IMAGE:-agi/aimdk-slam:v1}

test "$(id -un)" = agi || { echo "Run as agi" >&2; exit 1; }

cd "$WS_ROOT"
build_args=()
if [[ -n ${OPENCV_CONTRIB_URL:-} ]]; then
    build_args+=(--build-arg "OPENCV_CONTRIB_URL=$OPENCV_CONTRIB_URL")
fi
podman build --pull=never -t "$IMAGE" "${build_args[@]}" \
    -f tools/podman_container/Dockerfile.slim deploy_deps
