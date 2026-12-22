# Source only: ROS -> SDK -> dependencies -> SLAM -> optional navigation overlay.
# ROS setup scripts may read unset variables; restore the caller's nounset option.
_slam_env_nounset=0
case $- in *u*) _slam_env_nounset=1; set +u ;; esac
_slam_env_status=0
for _slam_env_ws in \
  /opt/ros/humble \
  "${HOME:-/home/agi}/aimdk/install" \
  "${SLAM_WS:+$SLAM_WS/third_party/livox_ws/install}" \
  "${SLAM_WS:+$SLAM_WS/third_party/ros_deps_ws/install}" \
  "${SLAM_WS:+$SLAM_WS/install}"
do
  # Overlay setup.bash replays build-time underlays, which may point at a
  # different SLAM workspace. ROS is already loaded before local overlays.
  if [ "$_slam_env_ws" != /opt/ros/humble ] && [ -r "$_slam_env_ws/local_setup.bash" ]; then
    . "$_slam_env_ws/local_setup.bash" || { _slam_env_status=1; break; }
  elif [ -r "$_slam_env_ws/setup.bash" ]; then
    # shellcheck disable=SC1091
    . "$_slam_env_ws/setup.bash" || { _slam_env_status=1; break; }
  elif [ "$_slam_env_ws" = /opt/ros/humble ]; then
    echo "[slam_env] Missing ROS: $_slam_env_ws/setup.bash" >&2
    _slam_env_status=1
    break
  fi
done
case ":${PYTHONPATH:-}:" in
  *third_party/aimdk_msgs*)
    echo "[slam_env] Remove the legacy third_party/aimdk_msgs overlay." >&2
    _slam_env_status=1 ;;
esac
unset _slam_env_ws
if [ "$_slam_env_nounset" = 1 ]; then set -u; fi
unset _slam_env_nounset
if [ "$_slam_env_status" != 0 ]; then
  unset _slam_env_status SLAM_ENV_SOURCED
  return 1
fi
unset _slam_env_status
export SLAM_ENV_SOURCED=1
