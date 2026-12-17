#!/usr/bin/env bash
# ── 2026-09-21 起本脚本**退役**：aimdk_msgs 不再走 third_party 快照 + setup.bash append。──
#
# 现在的口径（唯一）：用 SDK 自建的 aimdk_msgs（`~/aimdk/install/aimdk_msgs`），
# 环境由 `tools/env/slam_env.sh` 按标准 ament overlay 顺序 source：
#   /opt/ros/humble → ~/aimdk/install → $SLAM_WS/install
#
# 为什么废掉 append hack：`install/setup.bash` 是 colcon build **每次整份重生成**的文件，
# 追加进去的 export 会被静默冲掉（2026-09-20 现场撞过：build 完容器里立刻 ModuleNotFoundError）。
#
# 所以本脚本现在默认只做一件事：**把旧的 append 块从 setup.bash 里摘掉**（幂等）。
# 摘掉是必要的 —— 残留的块会在 source 完 ~/aimdk/install 之后，又把固件快照插到
# PYTHONPATH 最前面，导致 `import aimdk_msgs` 静默解析到 third_party 那份（对拍会看不出来）。
#
# 用法：
#   bash patch_workspace_env.sh [workspace_root]      # 默认 $HOME/workspace
#
# 兜底（**没有 run 权限拷不了 interface 源、也编不了**的机器上才用，不建议）：
#   ALLOW_APPEND_HACK=1 bash patch_workspace_env.sh [workspace_root]
#   → 恢复旧行为：把 $WS_ROOT/third_party/aimdk_msgs/{python3.10-dist-packages,lib} 追加进
#     setup.bash（含固件版本比对）。前提是用 run 账号拷过那份快照：
#     D=/home/agi/workspace/third_party/aimdk_msgs; SRC=/robot/software/common
#     mkdir -p $D/lib $D/python3.10-dist-packages
#     cp -a $SRC/lib/libaimdk_msgs__rosidl_*.so $D/lib/
#     cp -a $SRC/local/lib/python3.10/dist-packages/aimdk_msgs \
#           $SRC/local/lib/python3.10/dist-packages/aimdk_msgs-*.egg-info \
#           $D/python3.10-dist-packages/
#     cp -a $SRC/version.json $D/version.json.firmware
#     sudo chown -R agi:agi $D
#     注意这条路**每次 colcon build 后要重跑本脚本**。

set -euo pipefail

WS_ROOT="${1:-$HOME/workspace}"
SETUP_BASH="$WS_ROOT/install/setup.bash"
MARKER="# >>> waist_scan aimdk_msgs env (auto-added by patch_workspace_env.sh) >>>"
MARKER_END="# <<< waist_scan aimdk_msgs env <<<"

if [[ ! -f "$SETUP_BASH" ]]; then
  echo "ERROR: $SETUP_BASH not found. Run colcon build first." >&2
  exit 1
fi

remove_append_block() {
  if grep -qF "$MARKER" "$SETUP_BASH"; then
    local bak="$SETUP_BASH.bak.$(date +%Y%m%d%H%M%S)"
    cp -a "$SETUP_BASH" "$bak"
    # 用 awk 精确按整行匹配删标记块（含块前那个空行），比 sed 转义靠谱
    awk -v m="$MARKER" -v e="$MARKER_END" '
      $0 == m { skip = 1 }
      skip == 0 { print }
      $0 == e { skip = 0 }
    ' "$bak" > "$SETUP_BASH"
    # append 时块前多加了一个空行，清掉尾部多余的空行
    while [[ -s "$SETUP_BASH" && -z "$(tail -1 "$SETUP_BASH")" ]]; do
      sed -i -e '$d' "$SETUP_BASH"
    done
    echo "OK: 已从 $SETUP_BASH 摘掉 third_party append 块（备份 $bak）"
  else
    echo "OK: $SETUP_BASH 里没有 append 块，无需处理"
  fi
}

if [[ "${ALLOW_APPEND_HACK:-0}" != "1" ]]; then
  remove_append_block
  echo
  echo "现在 aimdk_msgs 走 SDK 自建的 ~/aimdk/install/aimdk_msgs，环境由"
  echo "  source ~/workspace/tools/env/slam_env.sh"
  echo "提供（容器里 container_bashrc 已引用，宿主上也 source 同一份）。"
  echo "自检：bash ~/workspace/tools/aimdk_msgs_prebuilt/check_aimdk_msgs.sh"
  exit 0
fi

# ============ 以下是兜底路径：ALLOW_APPEND_HACK=1 ============
LOCAL_ROOT="$WS_ROOT/third_party/aimdk_msgs"
LOCAL_PY_PATH="$LOCAL_ROOT/python3.10-dist-packages"
LOCAL_LIB_PATH="$LOCAL_ROOT/lib"
FW_ROOT="/robot/software/common"

echo "WARN: 走已退役的 append hack（ALLOW_APPEND_HACK=1）。每次 colcon build 后要重跑本脚本。" >&2

if [[ ! -d "$LOCAL_PY_PATH/aimdk_msgs" || ! -d "$LOCAL_LIB_PATH" ]]; then
  echo "ERROR: 找不到本地副本 $LOCAL_ROOT，append hack 没得用。" >&2
  echo "       按头部注释用 run 账号拷一份，或改用 SDK 自建的 aimdk_msgs。" >&2
  exit 1
fi
AIMDK_PY_PATH="$LOCAL_PY_PATH"
AIMDK_LIB_PATH="$LOCAL_LIB_PATH"

# 版本一致性校验：本地副本是某次固件版本的快照（interface tag 见 version.json.firmware）。
# OTA 后消息定义可能变化 → 「脚本跑得起来但收发对不上」，所以要拦。
if [[ -f "$LOCAL_ROOT/version.json.firmware" ]]; then
  echo "本地副本固件版本: $(tr -d '\n ' < "$LOCAL_ROOT/version.json.firmware")"
fi
if [[ -r "$FW_ROOT/version.json" ]]; then
  echo "固件当前版本    : $(tr -d '\n ' < "$FW_ROOT/version.json")"
  if [[ -f "$LOCAL_ROOT/version.json.firmware" ]] &&
     ! cmp -s "$LOCAL_ROOT/version.json.firmware" "$FW_ROOT/version.json"; then
    echo "ERROR: 本地副本与固件版本不一致 —— OTA 后需要按头部注释重新拷一份。" >&2
    exit 1
  fi
else
  echo "（当前账号读不到 $FW_ROOT/version.json，无法比对固件版本；agi 账号属正常）"
fi

if grep -qF "$MARKER" "$SETUP_BASH"; then
  echo "OK: $SETUP_BASH already patched, nothing to do."
  exit 0
fi

{
  echo ""
  echo "$MARKER"
  echo "export PYTHONPATH=\"$AIMDK_PY_PATH:\$PYTHONPATH\""
  echo "export LD_LIBRARY_PATH=\"$AIMDK_LIB_PATH:\$LD_LIBRARY_PATH\""
  echo "$MARKER_END"
} >> "$SETUP_BASH"

echo "OK: patched $SETUP_BASH"
echo "    PYTHONPATH += $AIMDK_PY_PATH"
echo "    LD_LIBRARY_PATH += $AIMDK_LIB_PATH"
