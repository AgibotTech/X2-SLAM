#!/usr/bin/env bash
# Build SDK messages and the SLAM workspace. Run inside the container.
set -euo pipefail

WS_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$WS_ROOT"

if ! command -v colcon >/dev/null 2>&1; then
    echo "Run this inside the container:" >&2
    echo "  bash container/run.sh && podman exec -it aimdk-slam bash" >&2
    exit 1
fi

# Optional: route GitHub clones through a mirror, for example
#   SLAM_GIT_MIRROR=https://ghfast.top/https://github.com/ bash container/build.sh
# The mirror only affects downloads; tools/build_slam.sh still validates the
# pinned GitHub URLs and tags.
if [ -n "${SLAM_GIT_MIRROR:-}" ]; then
    export GIT_CONFIG_COUNT=1
    export GIT_CONFIG_KEY_0="url.${SLAM_GIT_MIRROR}.insteadOf"
    export GIT_CONFIG_VALUE_0="https://github.com/"
fi

JOBS="${JOBS:-2}"
export JOBS
export MAKEFLAGS="-j${JOBS}"
export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS}"

bash "$WS_ROOT/tools/build_slam.sh"

echo "Done."
