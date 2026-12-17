#!/usr/bin/env bash
# Build aimdk_msgs with the install layout the target tree already uses, then run the check.
# Run inside the configured container; read-only apart from ~/aimdk/{build,install}.
set -euo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
AIMDK_DIR="${AIMDK_DIR:-${HOME:-/home/agi}/aimdk}"
INSTALL_DIR="${AIMDK_INSTALL_DIR:-$AIMDK_DIR/install}"
LAYOUT_MARKER="$INSTALL_DIR/.colcon_install_layout"

[ -d "$AIMDK_DIR" ] || { echo "ERROR: missing SDK directory $AIMDK_DIR" >&2; exit 1; }
[ -d "$AIMDK_DIR/src/aimdk_msgs" ] || {
  echo "ERROR: $AIMDK_DIR/src/aimdk_msgs not found; point AIMDK_DIR at the SDK root" >&2
  exit 1; }

# colcon records the layout once and refuses to build with a different one afterwards,
# so the flag has to match what is already on disk.
LAYOUT=""
if [ -f "$LAYOUT_MARKER" ]; then
  LAYOUT="$(tr -d '[:space:]' < "$LAYOUT_MARKER")"
fi

BUILD_ARGS=(--install-base "$INSTALL_DIR")
case "$LAYOUT" in
  merged)
    BUILD_ARGS+=(--merge-install)
    echo "[build] $INSTALL_DIR uses the merged layout" ;;
  isolated)
    echo "[build] $INSTALL_DIR uses the isolated layout" ;;
  "")
    echo "[build] no install layout recorded; colcon default (isolated) applies" ;;
  *)
    echo "ERROR: unrecognised install layout '$LAYOUT' in $LAYOUT_MARKER" >&2
    echo "Remove $INSTALL_DIR and $AIMDK_DIR/build, then rerun this script." >&2
    exit 1 ;;
esac

cd "$AIMDK_DIR"
colcon build --packages-select aimdk_msgs "${BUILD_ARGS[@]}"

# The generated setup.bash puts the package prefix where this layout expects it:
# install/ for merged, install/aimdk_msgs for isolated. It reads unset variables,
# so nounset is suspended for the source and restored afterwards.
_src_nounset=0
case $- in *u*) _src_nounset=1; set +u ;; esac
# shellcheck disable=SC1091
. "$INSTALL_DIR/setup.bash"
[ "$_src_nounset" = 1 ] && set -u
unset _src_nounset

case "$LAYOUT" in
  merged) EXPECT_PREFIX="$INSTALL_DIR" ;;
  *) EXPECT_PREFIX="$INSTALL_DIR/aimdk_msgs" ;;
esac
EXPECT_DIR="$INSTALL_DIR" AIMDK_MSGS_PREFIX="$EXPECT_PREFIX" \
  DIST_DIR="${DIST_DIR:-$AIMDK_DIR/src/aimdk_msgs/interface}" \
  exec bash "$HERE/check_aimdk_msgs.sh"
