#!/usr/bin/env bash
# Build an isolated replacement tag from a verified local ARM64 image ID.
set -euo pipefail
if [ "$#" -ne 2 ]; then
  echo "Usage: $0 <base-image-id> <new-image-tag>" >&2
  exit 2
fi
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(cd -- "$script_dir/../.." && pwd)"
context="$(mktemp -d -t aimdk-minizip-build.XXXXXXXX)"
trap 'rm -rf -- "$context"' EXIT
(
  cd "$repo_dir/deploy_deps/minizip/artifacts"
  sha256sum -c packages.SHA256SUMS
)
cp "$repo_dir"/deploy_deps/minizip/artifacts/* "$context/"
cp "$repo_dir/deploy_deps/minizip/sources.SHA256SUMS" "$context/"
mkdir -p "$context/deploy_deps"
cp "$repo_dir/deploy_deps/LICENSES.md" "$context/deploy_deps/"
cp -a "$repo_dir/deploy_deps/licenses" "$context/deploy_deps/"
podman build --pull=never --network=none \
  --build-arg "BASE_IMAGE=$1" -t "$2" \
  -f "$script_dir/Dockerfile.minizip-fixed" "$context"
