#!/usr/bin/env bash
# Run as agi on the robot. Reuse the container unless recreation is explicit.
set -euo pipefail
shopt -s nullglob

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
IMAGE="${IMAGE:-agi/aimdk-slam:v1}"
NAME="${NAME:-aimdk-slam}"
MEMORY_LIMIT="${MEMORY_LIMIT:-12g}"
BASHRC="${BASHRC:-$SCRIPT_DIR/container_bashrc}"
CFG_FILE="${XDG_STATE_HOME:-$HOME/.local/state}/aimdk-slam/container_cfg.$NAME.txt"

if ! podman image exists "$IMAGE"; then
  echo "ERROR: missing image $IMAGE. Load the tested image or build it:" >&2
  echo "  cd \"$WS_ROOT\" && podman build --pull=never -t $IMAGE -f tools/podman_container/Dockerfile.slim deploy_deps" >&2
  exit 1
fi
IMAGE_ID="$(podman image inspect --format '{{.Id}}' "$IMAGE")"
[ -n "$IMAGE_ID" ] || { echo "ERROR: empty image ID" >&2; exit 1; }
for dir in "$WS_ROOT" /home/agi/aimdk; do
  [ -d "$dir" ] || { echo "ERROR: missing $dir" >&2; exit 1; }
done
for file in "$BASHRC" "$WS_ROOT/tools/env/slam_env.sh" /opt/ros/humble/setup.bash; do
  [ -r "$file" ] || { echo "ERROR: cannot read $file" >&2; exit 1; }
done

MOUNTS=()
m() {
  if [ -e "$1" ]; then
    MOUNTS+=(-v "$1:$2:${3:-ro}")
  else
    echo "Optional mount missing: $1" >&2
  fi
}

# Translate device-owning host groups, including mappings that span a range.
GID_MAP="$(podman info --format '{{json .Host.IDMappings.GIDMap}}')"
CONTAINER_GIDS="$(python3 - "$GID_MAP" <<'PY'
import json
import sys

mapping = json.loads(sys.argv[1])
for gid in (20, 29, 44, 106, 109, 995, 1000):
    for entry in mapping:
        if entry['host_id'] <= gid < entry['host_id'] + entry['size']:
            print(entry['container_id'] + gid - entry['host_id'])
            break
    else:
        print(f'WARNING: host GID {gid} is not mapped in /etc/subgid', file=sys.stderr)
PY
)"
GROUP_ADDS=()
while read -r gid; do
  [ -z "$gid" ] || GROUP_ADDS+=(--group-add "$gid")
done <<< "$CONTAINER_GIDS"

# Vendor GPU integration; do not replace the container's whole system library tree.
for f in /usr/lib/aarch64-linux-gnu/libcudnn*.so* \
         /usr/lib/aarch64-linux-gnu/libnvinfer*.so* \
         /usr/lib/aarch64-linux-gnu/libnvonnxparser*.so* \
         /usr/lib/aarch64-linux-gnu/libnvparsers*.so* \
         /usr/lib/aarch64-linux-gnu/libnvcaffe_parser*.so* \
         /usr/lib/aarch64-linux-gnu/libcublas*.so* \
         /usr/lib/aarch64-linux-gnu/libcufft*.so* \
         /usr/lib/aarch64-linux-gnu/libcurand*.so* \
         /usr/lib/aarch64-linux-gnu/libcusolver*.so* \
         /usr/lib/aarch64-linux-gnu/libcusparse*.so* \
         /usr/lib/aarch64-linux-gnu/libcupti*.so* \
         /usr/lib/aarch64-linux-gnu/libnpp*.so* \
         /usr/lib/aarch64-linux-gnu/libnvjpeg*.so* \
         /usr/lib/aarch64-linux-gnu/libnvToolsExt*.so* \
         /usr/lib/aarch64-linux-gnu/libnvrtc*.so*; do
  m "$f" "$f"
done
CUDA_REAL="$(readlink -f /usr/local/cuda || true)"
if [ -n "$CUDA_REAL" ] && [ -d "$CUDA_REAL" ]; then
  m "$CUDA_REAL" "$CUDA_REAL"
  if [ "$CUDA_REAL" != /usr/local/cuda ]; then
    m "$CUDA_REAL" /usr/local/cuda
  fi
fi

# These absolute paths are referenced by the mounted system ROS/SDK configuration.
for f in /usr/include/curses.h /usr/include/ncurses*.h /usr/include/term.h \
         /usr/include/termcap.h /usr/include/unctrl.h /usr/include/eti.h \
         /usr/lib/aarch64-linux-gnu/libncurses*.so* /usr/lib/aarch64-linux-gnu/libtinfo*.so* \
         /usr/lib/aarch64-linux-gnu/pkgconfig/ncurses*.pc /usr/lib/aarch64-linux-gnu/pkgconfig/tinfo*.pc; do
  m "$f" "$f"
done
while read -r d; do
  m "$d" "$d"
done < <(grep -rhoE '/[A-Za-z0-9_./+-]*(dist|site)-packages/[A-Za-z0-9_./+-]*include' \
          --include='*.cmake' /opt/ros/humble/share 2>/dev/null | sort -u)
# image_geometry's exported paths are symlink targets under this root.
m /mnt/user_rootfs/opt/ros/humble /mnt/user_rootfs/opt/ros/humble

ENV_FILE="$(mktemp /tmp/aimdk-env.XXXXXX)"
trap 'rm -f "$ENV_FILE"' EXIT
if [ -r /home/agi/.aima/env/bashrc ]; then
  sed -nE "s/^export (AGIBOT_[A-Z_]+)='(.*)'\$/\1=\2/p" /home/agi/.aima/env/bashrc > "$ENV_FILE"
fi
DDS_PROFILE=""
for file in /home/agi/.aima/env/super_client.xml /home/agi/.aima/env/ros_dds_configuration.xml; do
  if [ -r "$file" ]; then
    DDS_PROFILE="$file"
    m "$file" /etc/ros_dds_configuration.xml
    break
  fi
done

# Every non-hidden directory under /home/agi is mounted at the same path, so a
# workspace added or renamed by the user needs no edit here.
for d in /home/agi/*/; do
  m "${d%/}" "${d%/}" rw
done
# Workspaces outside the visible /home/agi directories still need a bind mount.
case "$WS_ROOT" in
  /home/agi/.*|/home/agi) m "$WS_ROOT" "$WS_ROOT" rw ;;
  /home/agi/*) ;;
  *) m "$WS_ROOT" "$WS_ROOT" rw ;;
esac
m /home/agi/.ros /home/agi/.ros rw
m "$BASHRC" /home/agi/.bashrc
m /tmp /tmp rw
m /agibot/log /agibot/log rw
m /var/log /host-var-log

RUN_OPTS=(--ipc=host --network=host --pid=host --device nvidia.com/gpu=all
          --memory="$MEMORY_LIMIT" --memory-swap="$MEMORY_LIMIT")
ENV_OPTS=(
  -e HOME=/home/agi
  -e SLAM_WS="$WS_ROOT"
  -e BASH_ENV=/home/agi/.bashrc
  -e PYTHONNOUSERSITE=1
  -e PATH=/opt/ros/humble/bin:/usr/local/cuda/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
  -e LD_LIBRARY_PATH=/usr/local/lib:/usr/local/cuda/lib64:/opt/ros/humble/lib
)
if [ -n "$DDS_PROFILE" ]; then
  ENV_OPTS+=(-e FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros_dds_configuration.xml)
else
  echo "WARNING: no system DDS profile; using Fast DDS defaults" >&2
fi
STATIC_MOUNTS=(
  -v /etc/machine-id:/etc/machine-id:ro
  -v /usr/lib/aarch64-linux-gnu:/host-libs/aarch64-linux-gnu:ro
  -v /opt/ros:/opt/ros:ro
  -v /usr/local/bin/aima:/usr/local/bin/aima:ro
  -v /dev:/dev:rslave
  -v /run/dbus:/run/dbus:rslave
)

cfg_dump() {
  printf 'IMAGE=%s\nIMAGE_ID=%s\nNAME=%s\n' "$IMAGE" "$IMAGE_ID" "$NAME"
  printf '%s\n' "${RUN_OPTS[@]}" "${ENV_OPTS[@]}" "${STATIC_MOUNTS[@]}" "${GROUP_ADDS[@]}" "${MOUNTS[@]}"
  cat "$ENV_FILE"
  # A single-file bind mount keeps the old inode after an atomic file replacement.
  for file in "$BASHRC" ${DDS_PROFILE:+"$DDS_PROFILE"}; do
    printf 'file:%s:%s\n' "$file" "$(stat -c '%i:%s:%Y' "$file")"
  done
}
# Mounts produced by the /home/agi/*/ loop: a flat host path with no slash after
# /home/agi and no leading dot, so the fixed .ros mount stays in the core hash.
# Their set follows the host directory listing, so it is kept out of the core
# hash: a change there warns and starts the existing container instead of failing.
# The dump prints every mount as a lone "-v" line plus its spec; the "-v" lines
# are constant, so dropping them loses nothing.
DIR_SPEC_RE='^/home/agi/[^.][^/]*:/home/agi/[^/]*:rw$'
core_hash() {
  { grep -Ev '^-v$' || true; } | { grep -Ev "$DIR_SPEC_RE" || true; }
}
dir_specs() {
  grep -E "$DIR_SPEC_RE" || true
}

CFG_TEXT="$(cfg_dump)"
CFG_HASH="$(printf '%s\n' "$CFG_TEXT" | core_hash | sha256sum | cut -d ' ' -f 1)"
mkdir -p -- "$(dirname -- "$CFG_FILE")"

if podman container exists "$NAME"; then
  # The saved dump records what this container was actually created with, so it is
  # only rewritten once the container matches it. The label is a fallback for the
  # case where that file is gone.
  if [ -f "$CFG_FILE" ]; then
    OLD_HASH="$(core_hash < "$CFG_FILE" | sha256sum | cut -d ' ' -f 1)"
    OLD_DIRS="$(dir_specs < "$CFG_FILE" | sort)"
  else
    OLD_HASH="$(podman inspect -f '{{ index .Config.Labels "slam_cfg" }}' "$NAME")"
    OLD_DIRS=""
  fi
  NEW_DIRS="$(dir_specs <<< "$CFG_TEXT" | sort)"
  STATE="$(podman inspect -f '{{.State.Status}}' "$NAME")"
  if [ "${FORCE_RECREATE:-0}" = 1 ]; then
    echo "Recreating $NAME; its writable layer will be discarded."
    podman rm -f "$NAME" >/dev/null
  elif [ "$OLD_HASH" = "$CFG_HASH" ]; then
    STALE=0
    if [ "$NEW_DIRS" != "$OLD_DIRS" ]; then
      STALE=1
      echo "WARNING: directories under /home/agi differ from what $NAME was created with." >&2
      diff -u <(printf '%s\n' "$OLD_DIRS") <(printf '%s\n' "$NEW_DIRS") >&2 || true
      echo "$NAME: starting anyway; its mount set stays as created, so the paths above" >&2
      echo "are not visible inside it. Recreate when it is idle to pick them up:" >&2
      printf '  FORCE_RECREATE=1 IMAGE=%q NAME=%q BASHRC=%q bash %q\n' "$IMAGE" "$NAME" "$BASHRC" "$0" >&2
    fi
    if [ "$STATE" != running ]; then
      podman start "$NAME"
    fi
    echo "$NAME: configuration unchanged; container preserved."
    if [ "$STALE" = 0 ]; then
      printf '%s\n' "$CFG_TEXT" > "$CFG_FILE"
    fi
    exit 0
  else
    echo "ERROR: $NAME has a different or missing configuration fingerprint." >&2
    if [ -f "$CFG_FILE" ]; then
      diff -u "$CFG_FILE" <(printf '%s\n' "$CFG_TEXT") || true
    fi
    echo "Container left untouched. When it is idle, explicitly recreate with:" >&2
    printf '  FORCE_RECREATE=1 IMAGE=%q NAME=%q BASHRC=%q bash %q\n' "$IMAGE" "$NAME" "$BASHRC" "$0" >&2
    exit 1
  fi
fi

podman run -d --name "$NAME" --label "slam_cfg=$CFG_HASH" \
  "${RUN_OPTS[@]}" "${GROUP_ADDS[@]}" "${ENV_OPTS[@]}" \
  --env-file "$ENV_FILE" "${STATIC_MOUNTS[@]}" "${MOUNTS[@]}" "$IMAGE"
printf '%s\n' "$CFG_TEXT" > "$CFG_FILE"
