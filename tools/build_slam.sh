#!/usr/bin/env bash
# Build inside the configured SLAM container; never launch robot nodes.
if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
  printf '请用 bash 执行构建脚本，不要 source。\n' >&2
  return 2
fi
set -Eeuo pipefail

usage() {
  printf '%s\n' \
    '用法：bash tools/build_slam.sh [--slam-only]' \
    '  默认：准备固定版本依赖，构建 SDK 消息、外部依赖和 SLAM。' \
    '  --slam-only：复用已安装依赖，只构建 3D-BBS 和三个 SLAM 包。' \
    '  --help：显示帮助。' \
    '在已有 SLAM 容器内运行；AIMDK_DIR 可指定 SDK 目录，默认 ~/aimdk。'
}
SLAM_ONLY=0
case "${1:-}" in
  '') ;;
  --slam-only) SLAM_ONLY=1 ;;
  --help|-h) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
[[ $# -le 1 ]] || { usage >&2; exit 2; }

SLAM_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DEPS_ROOT="$SLAM_ROOT/third_party"
AIMDK_DIR="${AIMDK_DIR:-${HOME:-/home/agi}/aimdk}"
AIMDK_INSTALL_DIR="${AIMDK_INSTALL_DIR:-$AIMDK_DIR/install}"
ROS_ROOT=/opt/ros/humble
SYSTEM_PREFIX=/usr/local
LDCONF=/etc/ld.so.conf.d/ros-humble-multiarch.conf
CONTAINER_MARKER=/run/.containerenv
STAGE=准备检查
trap 'rc=$?; printf "构建失败：%s（退出码 %s，第 %s 行）。\n" "$STAGE" "$rc" "$LINENO" >&2; exit "$rc"' ERR
fail() { printf '错误：%s\n' "$*" >&2; exit 1; }
stage() { STAGE="$1"; printf '\n=== %s ===\n' "$STAGE"; }
require_file() { [[ -r "$1" ]] || fail "缺少 $1"; }
load_env() {
  require_file "$1"
  # ROS-generated setup scripts reference variables that may be unset.
  set +u
  source "$1"
  set -u
}
check_executable() { [[ -x "$1" ]] || fail "没有生成可执行文件：$1"; }

# Validate all existing sources before fetching or overwriting anything.
REPO_PATHS=(Livox-SDK2 livox_ws/src/livox_ros_driver2 rtabmap ros_deps_ws/src/rtabmap_ros ros_deps_ws/src/vision_opencv)
REPO_URLS=(https://github.com/Livox-SDK/Livox-SDK2.git https://github.com/Livox-SDK/livox_ros_driver2.git https://github.com/introlab/rtabmap.git https://github.com/introlab/rtabmap_ros.git https://github.com/ros-perception/vision_opencv.git)
REPO_TAGS=(v1.3.1 1.2.6 0.23.7 0.23.7-humble 3.2.1)
check_repo() {
  local dir="$1" url="$2" tag="$3" actual head pinned
  [[ -d "$dir/.git" || -f "$dir/.git" ]] || fail "$dir 不是 Git 源码目录；保留现有目录，请检查来源。"
  # remote get-url applies url.*.insteadOf rewrites, which hides the URL that
  # was actually cloned from when a mirror is configured. Read the raw config.
  actual="$(git -C "$dir" config --get remote.origin.url)"
  [[ "$actual" == "$url" ]] || fail "$dir 的来源为 $actual，预期为 $url；未修改现有源码。"
  head="$(git -C "$dir" rev-parse HEAD)"
  pinned="$(git -C "$dir" rev-parse "refs/tags/$tag^{commit}")"
  [[ "$head" == "$pinned" ]] || fail "$dir 不在 $tag；未切换版本，请检查已有源码。"
}
fetch_repo() {
  local dir="$1" url="$2" tag="$3" temp attempt rc
  if [[ -e "$dir" ]]; then
    check_repo "$dir" "$url" "$tag"
    printf '复用 %s (%s)\n' "$dir" "$tag"
    return
  fi
  mkdir -p -- "$(dirname -- "$dir")"
  for attempt in 1 2 3; do
    # 每次使用独立临时目录，中断的下载不会被当成完整源码。
    temp="$(mktemp -d "$(dirname -- "$dir")/.download-XXXXXX")"
    printf '下载 %s (%s)，第 %s/3 次，临时目录：%s\n' "$url" "$tag" "$attempt" "$temp"
    if timeout --kill-after=5s 120s git -c http.version=HTTP/1.1 clone \
        --branch "$tag" --depth 1 "$url" "$temp/source"; then
      check_repo "$temp/source" "$url" "$tag"
      mv -T -n -- "$temp/source" "$dir"
      [[ ! -e "$temp/source" ]] || fail "$dir 已出现，下载保留在 $temp/source。"
      rmdir -- "$temp"
      return
    else
      rc=$?
    fi
    printf '下载失败（退出码 %s）。\n' "$rc" >&2
    if [[ "$attempt" -lt 3 ]]; then
      sleep 2
    fi
  done
  fail "已尝试 3 次。请设置 Git 镜像（如 GIT_CONFIG_KEY_0=url.https://ghfast.top/https://github.com/.insteadOf GIT_CONFIG_VALUE_0=https://github.com/），或在网络可用的机器上浅克隆 $url 的 $tag 标签连同 .git 复制到 $dir 后重新构建。"
}
PATCH_PATHS=(rtabmap_sync/include/rtabmap_sync/stereo_sync.hpp rtabmap_sync/src/nodelets/stereo_sync.cpp)
check_icp_patch() {
  local repo="$DEPS_ROOT/rtabmap" name patch
  for name in icp-normal-angle local-icp-fallback; do
    patch="$SLAM_ROOT/patches/rtabmap/$name.patch"
    require_file "$patch"
    if git -C "$repo" apply --reverse --check "$patch" 2>/dev/null; then
      continue
    fi
    git -C "$repo" apply --check "$patch" || fail 'ICP 补丁与现有 RTAB-Map 源码不兼容；请先审阅已有改动。'
  done
}
apply_icp_patch() {
  local repo="$DEPS_ROOT/rtabmap" name patch
  check_icp_patch
  for name in icp-normal-angle local-icp-fallback; do
    patch="$SLAM_ROOT/patches/rtabmap/$name.patch"
    if ! git -C "$repo" apply --reverse --check "$patch" 2>/dev/null; then
      git -C "$repo" apply "$patch"
    fi
  done
}
check_patch_targets() {
  local repo="$DEPS_ROOT/ros_deps_ws/src/rtabmap_ros" rel target patch
  for rel in "${PATCH_PATHS[@]}"; do
    target="$repo/$rel"
    patch="$SLAM_ROOT/patches/rtabmap_sync/${rel##*/}"
    require_file "$target"
    require_file "$patch"
    if cmp -s "$target" "$patch"; then
      continue
    fi
    git -C "$repo" cat-file -e "HEAD:$rel"
    if ! git -C "$repo" show "HEAD:$rel" | cmp -s "$target" -; then
      fail "$target 含有自定义改动，未覆盖；请先审阅补丁。"
    fi
  done
}
apply_patches() {
  local repo="$DEPS_ROOT/ros_deps_ws/src/rtabmap_ros" rel target patch
  check_patch_targets
  for rel in "${PATCH_PATHS[@]}"; do
    target="$repo/$rel"
    patch="$SLAM_ROOT/patches/rtabmap_sync/${rel##*/}"
    if ! cmp -s "$target" "$patch"; then
      cp -- "$patch" "$target"
    fi
  done
}
prepare_driver() {
  local dir="$DEPS_ROOT/livox_ws/src/livox_ros_driver2"
  require_file "$dir/package_ROS2.xml"
  # Upstream build.sh deletes the whole workspace's build/install. Only its
  # ROS2 manifest preparation is needed; CMake installs launch_ROS2 directly.
  if [[ -e "$dir/package.xml" ]]; then
    cmp -s "$dir/package_ROS2.xml" "$dir/package.xml" || fail "$dir/package.xml 含有不同内容，未覆盖。"
  else
    cp -- "$dir/package_ROS2.xml" "$dir/package.xml"
  fi
}

stage 准备检查
[[ -f "$CONTAINER_MARKER" ]] || fail '请进入已有 Podman SLAM 容器后执行。'
for tool in cmake colcon nvcc git python3 cmp; do
  command -v "$tool" >/dev/null || fail "缺少命令：$tool"
done
require_file "$ROS_ROOT/setup.bash"
require_file "$SLAM_ROOT/src/3d_bbs/CMakeLists.txt"
for pkg in fast_lio fastlio_bbs_localization fastlio_pcd_localization; do
  require_file "$SLAM_ROOT/src/$pkg/package.xml"
done
[[ -d "$AIMDK_DIR/src/aimdk_msgs" ]] || fail "缺少 SDK 消息源码：$AIMDK_DIR/src/aimdk_msgs"
require_file "$SLAM_ROOT/tools/aimdk_msgs_prebuilt/build_aimdk_msgs.sh"
require_file "$SLAM_ROOT/tools/aimdk_msgs_prebuilt/check_aimdk_msgs.sh"
if [[ "$SLAM_ONLY" == 0 ]]; then
  command -v ldconfig >/dev/null || fail '缺少命令：ldconfig'
  for dir in "$SYSTEM_PREFIX" "$SYSTEM_PREFIX/lib" "$SYSTEM_PREFIX/include" "$(dirname -- "$LDCONF")"; do
    [[ -d "$dir" && -w "$dir" ]] || fail "安装目录不可写：$dir"
  done
  [[ ! -L "$LDCONF" ]] || fail "配置文件是符号链接，未修改：$LDCONF"
  [[ ! -e "$LDCONF" || -w "$LDCONF" ]] || fail "文件不可写：$LDCONF"
  if [[ -e "$LDCONF" ]]; then
    grep -Fxq "$ROS_ROOT/lib/aarch64-linux-gnu" "$LDCONF" || \
      fail "$LDCONF 未包含 ROS multiarch 路径；未覆盖现有配置。"
  fi
  for i in "${!REPO_PATHS[@]}"; do
    dir="$DEPS_ROOT/${REPO_PATHS[$i]}"
    if [[ -e "$dir" ]]; then
      check_repo "$dir" "${REPO_URLS[$i]}" "${REPO_TAGS[$i]}"
    fi
  done
  if [[ -e "$DEPS_ROOT/ros_deps_ws/src/rtabmap_ros" ]]; then check_patch_targets; fi
  if [[ -e "$DEPS_ROOT/rtabmap" ]]; then check_icp_patch; fi
else
  for setup in "$AIMDK_INSTALL_DIR/setup.bash" "$DEPS_ROOT/livox_ws/install/setup.bash" "$DEPS_ROOT/ros_deps_ws/install/setup.bash"; do
    [[ -r "$setup" ]] || fail "缺少已安装依赖：$setup；请先执行不带 --slam-only 的完整构建。"
  done
  check_executable "$SYSTEM_PREFIX/bin/rtabmap-export"
  grep -q 'RTABMAP_PARAM(Icp, MaxCorrespondenceAngle,' \
    "$SYSTEM_PREFIX/include/rtabmap-0.23/rtabmap/core/Parameters.h" || \
    fail '已安装 RTAB-Map 缺少 ICP 法向参数；请先执行不带 --slam-only 的完整构建。'
  grep -q 'RTABMAP_PARAM(RGBD, LocalIcpFallback,' \
    "$SYSTEM_PREFIX/include/rtabmap-0.23/rtabmap/core/Parameters.h" || \
    fail '已安装 RTAB-Map 缺少局部雷达验证参数；请先执行不带 --slam-only 的完整构建。'
fi
cd -- "$SLAM_ROOT"
load_env "$ROS_ROOT/setup.bash"
JOBS="${JOBS:-2}"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS" MAKEFLAGS="-j$JOBS"

if [[ "$SLAM_ONLY" == 0 ]]; then
  stage 获取外部依赖源码
  for i in "${!REPO_PATHS[@]}"; do
    fetch_repo "$DEPS_ROOT/${REPO_PATHS[$i]}" "${REPO_URLS[$i]}" "${REPO_TAGS[$i]}"
  done
  stage 应用双目同步补丁
  apply_patches
  stage 应用ICP配准补丁
  apply_icp_patch
  prepare_driver

  stage 构建并检查SDK消息
  AIMDK_DIR="$AIMDK_DIR" AIMDK_INSTALL_DIR="$AIMDK_INSTALL_DIR" \
    bash "$SLAM_ROOT/tools/aimdk_msgs_prebuilt/build_aimdk_msgs.sh"
  load_env "$AIMDK_INSTALL_DIR/setup.bash"

  stage 构建Livox-SDK2
  cmake -S "$DEPS_ROOT/Livox-SDK2" -B "$DEPS_ROOT/Livox-SDK2/build" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$SYSTEM_PREFIX"
  cmake --build "$DEPS_ROOT/Livox-SDK2/build" --parallel "$JOBS"
  cmake --install "$DEPS_ROOT/Livox-SDK2/build"
  ldconfig

  stage 构建Livox-ROS驱动
  cd -- "$DEPS_ROOT/livox_ws"
  colcon build --base-paths src --executor sequential --packages-select livox_ros_driver2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
  load_env "$DEPS_ROOT/livox_ws/install/setup.bash"

  stage 构建RTAB-Map核心库
  cd -- "$SLAM_ROOT"
  cmake -S "$DEPS_ROOT/rtabmap" -B "$DEPS_ROOT/rtabmap/build" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$SYSTEM_PREFIX" \
    -DWITH_QT=ON -DBUILD_TOOLS=ON
  cmake --build "$DEPS_ROOT/rtabmap/build" --parallel "$JOBS"
  cmake --install "$DEPS_ROOT/rtabmap/build"
  # Existing configuration was validated before any build; never truncate it.
  if [[ ! -e "$LDCONF" ]]; then
    printf '%s\n' "$ROS_ROOT/lib/aarch64-linux-gnu" > "$LDCONF"
  fi
  ldconfig

  stage 构建视觉和RTAB-Map-ROS依赖
  cd -- "$DEPS_ROOT/ros_deps_ws"
  colcon build --executor sequential \
    --packages-up-to rtabmap_slam rtabmap_sync rtabmap_odom rtabmap_util image_geometry \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    "-DRTABMap_DIR=$SYSTEM_PREFIX/lib/rtabmap-0.23"
else
  stage 检查已有SDK消息
  load_env "$AIMDK_INSTALL_DIR/setup.bash"
  EXPECT_DIR="$AIMDK_INSTALL_DIR" DIST_DIR="$AIMDK_DIR/src/aimdk_msgs/interface" \
    bash "$SLAM_ROOT/tools/aimdk_msgs_prebuilt/check_aimdk_msgs.sh"
  load_env "$DEPS_ROOT/livox_ws/install/setup.bash"
fi
load_env "$DEPS_ROOT/ros_deps_ws/install/setup.bash"

stage 构建CUDA版3D-BBS
cd -- "$SLAM_ROOT"
cmake -S src/3d_bbs -B src/3d_bbs/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_CUDA=ON \
  "-DCMAKE_INSTALL_PREFIX=$SLAM_ROOT/src/3d_bbs/install"
cmake --build src/3d_bbs/build --parallel "$JOBS"
cmake --install src/3d_bbs/build

stage 构建SLAM工作空间
colcon build --base-paths src --parallel-workers 1 \
  --packages-select fast_lio fastlio_bbs_localization fastlio_pcd_localization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

stage 检查构建产物
check_executable "$SLAM_ROOT/install/fast_lio/lib/fast_lio/fastlio_mapping"
check_executable "$SLAM_ROOT/install/fastlio_pcd_localization/lib/fastlio_pcd_localization/fastlio_pcd_localizer_node"
check_executable "$SLAM_ROOT/install/fastlio_bbs_localization/lib/fastlio_bbs_localization/fastlio_bbs_relocalizer"
check_executable "$SYSTEM_PREFIX/bin/rtabmap-export"
load_env "$SLAM_ROOT/install/setup.bash"
printf '\n构建完成。运行 SLAM 请重新进入容器 Bash，环境会自动加载；无需手动 source。\n'
