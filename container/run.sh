#!/usr/bin/env bash
# Start the SLAM container. Thin wrapper around tools/podman_container/run_slam.sh.
set -euo pipefail

WS_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
exec bash "$WS_ROOT/tools/podman_container/run_slam.sh" "$@"
