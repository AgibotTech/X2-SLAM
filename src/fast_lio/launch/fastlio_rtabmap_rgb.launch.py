#!/usr/bin/env python3
"""FAST-LIO2 + RTAB-Map 的双目视觉词袋回环实验入口（不依赖深度相机）。

以 ``fastlio_rtabmap_rgbd.launch.py`` 为基线复制而来，唯一差异：mapping(建图)
阶段接入 ``stereo_head_front`` 双目相机（左/右 RGB），由 ``stereo_sync``
用左右视差合成 RGBDImage 喂给 RTAB-Map 做外观词袋回环，替代 RGBD 的 depth 相机
——后续机型可能不再有深度相机。走廊等几何自相似场景下，纯几何回环无法分辨
"去程"和"回程"，是此前 2D 栅格重影问题的根因（见
project_corridor_reghosting_investigation）；视觉词袋从根上解决这个歧义。

两个阶段都接入双目视觉词袋：

* ``mode:=mapping``：清空指定数据库并增量建图，启动 ``stereo_sync`` 节点，
  建图节点订阅 RGBDImage 做外观词袋建图，地图发布在 ``/rtabmap/map``。
* ``mode:=localization``：PCD/BBS 冷启动确认后交给 RTAB-Map 持续定位，
  同样启动 ``stereo_sync`` 并让
  定位 rtabmap 实例（``pcd_occupancy_map_provider``）订阅 RGBDImage，用与建图
  一致的视觉词袋召回候选 + ICP 验证，做视觉辅助回环判断，辅助/纠正持续定位。

``fastlio_rtabmap.launch.py``（生产入口）保持不动，未来这两个文件如何合并/切换
由现场验证结果决定。

重要约束（与生产入口一致）：
* 点云必须是局部去畸变、z-up 的 ``/cloud_registered_body_zup``，不能使用世界系
  ``/cloud_registered``，否则 RTAB-Map 会重复施加位姿变换。
* FAST-LIO 位姿只经 TF ``camera_init -> body_zup`` 输入；不订阅 ``/Odometry``，
  从而避开 FAST-LIO pose covariance 非正定导致 RTAB-Map 崩溃的问题。
* 所有 RTAB-Map 内部 ``Xxx/Yyy`` 参数均使用字符串，符合 rtabmap 0.22 的 ROS 2
  参数类型要求。
"""

import logging
import os
import re
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (Shutdown, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.logging import get_logger, launch_config
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ROS 2 Humble routes output='log' stderr to the console too. Capture both
# streams in launch.log, then filter only the screen handler, never the record
# shared with the file handler. Launch already assembles split lines for us.
class _SlamConsole:
    _process = re.compile(
        r'(fastlio_mapping|fastlio_tf_bridge|stereo_dmabuf_bridge|stereo_sync|'
        r'slam_rtabmap|grid_map_saver|fastlio_pcd_handoff_bridge|'
        r'fastlio_bbs_relocalizer|fastlio_pcd_localizer_node|waist_scan_helper\.py)'
        r'-\d+(-stdout|-stderr)?')
    _error = re.compile(r'\[\s*(?:ERROR|FATAL|CRITICAL)\]|Traceback \(most recent|'
                        r'terminate called|what\(\):|\b\w*Error:|Segmentation fault|'
                        r'Assertion .* failed|No space left on device|Permission denied')
    # While shutting down after Ctrl+C, Python tracebacks and bridge exit
    # tracebacks are teardown noise; only these real errors should surface.
    _shutdown_error = re.compile(r'\[\s*(?:ERROR|FATAL|CRITICAL)\]|terminate called|'
                                 r'what\(\):|Segmentation fault|Assertion .* failed|'
                                 r'No space left on device|Permission denied')

    def __init__(self, context):
        self.context = context
        self.mapping = LaunchConfiguration('mode').perform(context) == 'mapping'
        self.label = 'mapping' if self.mapping else 'localization'
        self.log = get_logger(self.label)
        self.seen = set()
        self.missed = 0
        self.stereo_missed = 0
        self.failed = False
        self.interrupted = False

    def once(self, key, message, *, warning=False):
        if key not in self.seen:
            self.seen.add(key)
            (self.log.warning if warning else self.log.info)(message)

    def _mapping_save(self, line):
        if 'Saving database/long-term memory...done!' in line:
            self.once('db', 'Database saved ' + line.split('done!', 1)[1].strip())
        elif 'grid_map_saver: saved map to ' in line:
            self.once('grid', '2D map saved to ' + line.split('saved map to ', 1)[1])
        elif 'grid_map_saver: no frame received' in line or 'could not resolve an output path' in line:
            self.once('grid_fail', '2D map was not saved, see launch.log', warning=True)
        else:
            return False
        return True

    def filter(self, record):
        if record.name == 'slam_checks':
            return record.levelno >= logging.WARNING
        if record.name == 'launch':
            if 'user interrupted with ctrl-c' in record.getMessage():
                self.interrupted = True
            return True
        match = self._process.fullmatch(record.name)
        if not match:
            return True
        node, stream = match.groups()
        line = re.sub(r'\x1b\[[0-9;]*m', '', record.getMessage())
        if self.interrupted:
            # Ctrl+C teardown produces Python tracebacks and non-zero exits
            # from the bridge; drop those, but keep real errors and the map
            # save results that are emitted while shutting down.
            if not stream:
                return False
            if node == 'waist_scan_helper.py' and (
                    '[WARN]' in line or 'waist centered on shutdown' in line):
                return True
            if self.mapping and self._mapping_save(line):
                return False
            return bool(self._shutdown_error.search(line))
        if not stream:
            died = re.search(r'process has died .*exit code (-?\d+)', line)
            if died:
                if not self.context.is_shutdown or died[1] != '-2':
                    self.failed = True
                    phase = 'Runtime failure' if {'mapping', 'tracking'} & self.seen else 'Startup or initialization failed'
                    self.log.error(f'{phase}: {node} exited with code {died[1]}, see launch.log')
                return False
            return record.levelno >= logging.WARNING

        if node == 'slam_rtabmap' and 'not built with opencv-aruco' in line:
            return False
        if 'PCD map runtime checks rejected the map:' in line:
            self.failed = True
            self.log.error('Localization failed: PCD map runtime check rejected the map: ' + line.split('rejected the map:', 1)[1])
            return False
        if '[FATAL]' in line or '[WAIST_SCAN] handoff blocked' in line:
            self.failed = True
        if node == 'stereo_dmabuf_bridge':
            if '已发布 ' in line:
                if 'bridge_error' in self.seen:
                    self.seen.remove('bridge_error')
                    self.log.info('Stereo bridge recovered camera frames')
            elif ('recv error:' in line or 'Traceback (most recent call last)' in line
                  or re.match(r'^\s*\w*(?:Error|Exception):', line)):
                self.once('bridge_error', 'Stereo bridge is not receiving camera frames; check the camera service, see launch.log',
                          warning=True)
                return False
        if self._error.search(line):
            return True
        if node == 'stereo_dmabuf_bridge' and '未使用标定文件，改用 TF 外参' in line:
            self.once('calibration', 'Stereo bridge uses nominal TF extrinsics; accuracy may be affected', warning=True)
        if node == 'waist_scan_helper.py':
            return '[WARN]' in line or 'waist centered on shutdown' in line
        if 'Did not receive data since' in line and node == 'stereo_sync':
            self.stereo_missed += 1
            if self.stereo_missed >= 2:
                self.once('stereo_missing',
                          'stereo_sync is not receiving synchronized stereo data; check camera topics and timestamps',
                          warning=True)
        elif 'Did not receive data since' in line and node == 'slam_rtabmap':
            self.missed += 1
            if self.missed >= 2:
                self.once('missing', 'RTAB-Map is not receiving synchronized data; check sensors and timestamps', warning=True)
        if node == 'slam_rtabmap' and re.search(r'rtabmap \(\d+\): Rate=', line):
            if 'missing' in self.seen:
                self.log.info('RTAB-Map data reception recovered')
                self.seen.remove('missing')
            self.missed = 0
            if (self.mapping and not self.failed and not self.context.is_shutdown
                    and re.search(r'local map=[1-9]\d*', line)):
                self.once('mapping', 'Mapping started, RTAB-Map has generated a local map')
        elif self.mapping:
            self._mapping_save(line)
        elif not self.failed and not self.context.is_shutdown:
            self.localization(line)
        return False

    def localization(self, line):
        if '3D-BBS ready' in line and 'candidate' not in self.seen:
            self.once('bbs', '3D-BBS ready, waiting for a stationary scan')
        elif 'Loaded PCD map (' in line:
            self.once('pcd', 'PCD map loaded, localizing')
        elif '[PCD_BBS_CANDIDATE] x=' in line:
            self.once('candidate', 'Candidate pose found, verifying with point cloud matching')
        elif '[WAIST_SCAN] requested round ' in line:
            n = line.split('requested round ')[1].split(' ')[0]
            self.once('scan' + n, f'Waist scan round {n} requested, waiting for center confirmation')
        elif '[WAIST_SCAN] round ' in line and 'confirmed centered' in line:
            n = line.split('[WAIST_SCAN] round ')[1].split(' ')[0]
            self.once('center' + n, f'Waist scan round {n} confirmed centered, continuing localization')
        elif 'initial assembly window cleared:' in line and 'candidate' in self.seen:
            self.seen.discard('candidate')
            self.log.warning('Point cloud match failed in this round, waiting for a new candidate')
        elif 'cold-start confirmed; waiting' in line:
            self.once('settle', 'Point cloud localization confirmed, waiting for the robot to settle')
        elif 'handed off to RTAB-Map: published initialpose' in line:
            if 'tracking' not in self.seen:
                self.once('pose', 'Initial pose published, waiting for RTAB-Map takeover')
        elif "switching anchor source to RTAB-Map's own TF" in line:
            self.once('tracking', 'RTAB-Map took over continuous localization, FAST-LIO provides odometry')
        elif 'waiting for yaw coverage to complete initial localization' in line:
            self.log.warning('Waiting for yaw coverage to complete initial localization: observations without waist scan did not reach the default ~90° yaw coverage')
        elif 'settle timeout' in line or 'dropping this anchor candidate' in line:
            self.log.warning(line)


def _configure_console(context):
    if LaunchConfiguration('console_mode').perform(context) == 'summary':
        console = _SlamConsole(context)
        launch_config.get_screen_handler().addFilter(console)
        console.log.info('Starting, detailed log: ' + launch_config.get_log_file_path())
    return []


def _waist_scan_helper_exit(event, context):
    """Stop the localization chain only when the helper failed.

    Return code 0 means a normal handoff/STOP (or an idle signal exit) and must
    leave the rest of the launch alone; any other code is a failed or
    unconfirmed scan and stops the chain.
    """
    code = getattr(event, 'returncode', None)
    if code in (0, None):
        get_logger('slam_checks').info('[waist_scan_helper] exited normally (code={})'.format(code))
        return []
    get_logger('slam_checks').error('[waist_scan_helper] failed (code={}); stopping localization '
          'chain'.format(code))
    return [Shutdown(
        reason='waist_scan_helper exited with code {}'.format(code))]


def _pcd_localizer_exit(event, context):
    """Stop the chain when the localizer reports a terminal failure.

    The localizer returns 2 after a waist-scan failure (it also stops spinning);
    a normal handoff or SIGINT shutdown returns 0. Anything non-zero means the
    localization pipeline can no longer be trusted, so the rest of the launch
    must not keep running as if it were localized.
    """
    code = getattr(event, 'returncode', None)
    if code in (0, None):
        return []
    get_logger('slam_checks').error('[pcd_localizer] exited with code {} after a terminal failure; '
          'stopping localization chain'.format(code))
    return [Shutdown(
        reason='fastlio_pcd_localizer exited with code {}'.format(code))]


# Parameters the helper truly owns (values go to the Python node). Kept as a
# module-level table so the launch test can assert the wiring without importing
# the whole ROS launch graph.
WAIST_HELPER_PARAMETER_TYPES = {
    'waist_scan_zero_rad': float,
    'waist_scan_settle_tolerance_rad': float,
    'waist_scan_sweep_tolerance_rad': float,
    'waist_scan_settle_velocity_rad_s': float,
    'waist_scan_settle_hold_sec': float,
    'waist_scan_settle_min_samples': int,
    'waist_scan_segment_timeout_sec': float,
    'waist_scan_center_timeout_sec': float,
    'waist_scan_max_initial_yaw_rad': float,
    'waist_scan_max_return_yaw_rad': float,
    'waist_scan_round_cooldown_sec': float,
    'waist_scan_max_rounds': int,
    'waist_scan_feedback_timeout_sec': float,
    'waist_scan_state_timeout_sec': float,
    'waist_scan_posture_zero_tolerance_rad': float,
    'waist_scan_feedback_wait_sec': float,
    'waist_scan_input_priority': int,
    'waist_scan_axis_map_verified': bool,
}
# Kept only so old command lines still start; they no longer reach any motion
# loop. Deliberately NOT in WAIST_HELPER_PARAMETER_TYPES.
WAIST_DEPRECATED_PARAMETER_NAMES = (
    'waist_scan_step_rad',
    'waist_scan_convergence_rad',
    'waist_scan_timeout_sec',
    'waist_baseline_tolerance_rad',
)


def _waist_helper_parameters():
    return {
        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
        for name, kind in WAIST_HELPER_PARAMETER_TYPES.items()
    }


def _validate_mode(context, *args, **kwargs):
    """Fail early instead of starting FAST-LIO without an RTAB-Map node."""
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('mapping', 'localization'):
        raise RuntimeError(
            "mode must be 'mapping' or 'localization', got {!r}".format(mode))
    if mode == 'mapping':
        database_path = os.path.expanduser(
            LaunchConfiguration('database_path').perform(context))
        basename = os.path.basename(database_path)
        if not basename or basename.startswith('.') or not basename.endswith('.db'):
            raise RuntimeError(
                "database_path filename must be non-empty, must not start "
                "with '.', and must end with '.db' (got {!r}); pass a real "
                "map name, e.g. database_path:=/path/to/my_map.db".format(basename))
        if os.path.exists(database_path):
            raise RuntimeError(
                "mapping mode refuses to start: database_path already exists "
                "({!r}). Move/delete it, or pass a different database_path, "
                "before mapping again.".format(database_path))
    return []


def _read_battery_percentage(topic, timeout_sec):
    """Read battery_remaining_capacity_percentage once; returns int, or None."""
    code = (
        "import sys, time\n"
        "import rclpy\n"
        "from rclpy.node import Node\n"
        "from rclpy.qos import qos_profile_sensor_data\n"
        "from aimdk_msgs.msg import PmuState\n"
        "rclpy.init()\n"
        "node = Node('fastlio_battery_gate_probe')\n"
        "got = []\n"
        "def cb(msg):\n"
        "    got.append(int(msg.battery_remaining_capacity_percentage))\n"
        "node.create_subscription(PmuState, " + repr(topic) + ", cb, qos_profile_sensor_data)\n"
        "deadline = time.time() + " + repr(float(timeout_sec)) + "\n"
        "while not got and time.time() < deadline and rclpy.ok():\n"
        "    rclpy.spin_once(node, timeout_sec=0.1)\n"
        "node.destroy_node()\n"
        "rclpy.shutdown()\n"
        "print('BATTERY_PCT=' + str(got[0]) if got else 'BATTERY_PCT=NO_SIGNAL')\n"
    )
    try:
        proc = subprocess.run(
            [sys.executable, '-c', code],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=timeout_sec + 10.0,
        )
    except (subprocess.TimeoutExpired, OSError, ValueError):
        return None
    match = re.search(r'BATTERY_PCT=(\d+)', proc.stdout or '')
    if match:
        return int(match.group(1))
    return None


def _battery_gate(context, *args, **kwargs):
    """Fail early if battery percentage <= threshold; fail-open if unreadable."""
    enabled = LaunchConfiguration('battery_gate_enabled').perform(context)
    if enabled.strip().lower() in ('false', '0', ''):
        return []
    topic = LaunchConfiguration('battery_gate_topic').perform(context)
    timeout = float(LaunchConfiguration('battery_gate_timeout_sec').perform(context))
    min_pct = int(LaunchConfiguration('battery_min_percentage').perform(context))
    pct = _read_battery_percentage(topic, timeout)
    if pct is None:
        get_logger('slam_checks').warning(
            "[battery_gate] WARN: cannot read battery signal from {!r} "
            "(PMU offline / aimdk not sourced / no signal within {}s); "
            "starting anyway (fail-open).".format(topic, timeout))
        return []
    if pct <= min_pct:
        raise RuntimeError(
            "[battery_gate] REFUSE to start: battery {!r} is {}% <= threshold "
            "{}%. Charge before mapping/localization.".format(
                topic, pct, min_pct))
    get_logger('slam_checks').info(
        "[battery_gate] OK: battery {}% > threshold {}%.".format(pct, min_pct))
    return []


def _map_count_gate(context, *args, **kwargs):
    """Fail early in mapping mode if the map dir already holds the configured limit."""
    mode = LaunchConfiguration('mode').perform(context)
    if mode != 'mapping':
        return []
    max_maps = int(LaunchConfiguration('max_map_count').perform(context))
    if max_maps <= 0:
        return []
    database_path = os.path.expanduser(
        LaunchConfiguration('database_path').perform(context))
    maps_dir = os.path.dirname(database_path)
    count = 0
    if os.path.isdir(maps_dir):
        count = len([
            name for name in os.listdir(maps_dir)
            if name.endswith('.db') and os.path.isfile(os.path.join(maps_dir, name))
        ])
    if count >= max_maps:
        raise RuntimeError(
            "[map_count_gate] REFUSE to start mapping: {!r} already holds {} "
            "map(s) (limit max_map_count={}). Archive/delete some maps before "
            "mapping again.".format(maps_dir, count, max_maps))
    get_logger('slam_checks').info(
        "[map_count_gate] OK: {} map(s) in {!r} (limit {}).".format(
            count, maps_dir, max_maps))
    return []


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')

    # workspace 根目录：不写死 ~/workspace，从 fast_lio 的 install 前缀反推
    # （<ws>/install/fast_lio → <ws>），workspace 换名也能定位到 calib/ 下同一份
    # stereo_delta_R.yaml。尾部相对路径 calib/stereo_delta_R.yaml 固定不变。
    ws_root = os.path.dirname(os.path.dirname(get_package_prefix('fast_lio')))
    delta_r_file = os.path.join(ws_root, 'calib', 'stereo_delta_R.yaml')

    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_file = LaunchConfiguration('config_file')
    database_path = LaunchConfiguration('database_path')
    bbs_enabled = LaunchConfiguration('bbs_enabled')
    bbs_min_level_res = LaunchConfiguration('bbs_min_level_res')
    bbs_target_leaf_size = LaunchConfiguration('bbs_target_leaf_size')
    bbs_source_leaf_size = LaunchConfiguration('bbs_source_leaf_size')
    bbs_score_threshold_percentage = LaunchConfiguration('bbs_score_threshold_percentage')
    bbs_timeout_msec = LaunchConfiguration('bbs_timeout_msec')
    bbs_auto_localize_delay_msec = LaunchConfiguration('bbs_auto_localize_delay_msec')
    bbs_scan_release_delay_msec = LaunchConfiguration('bbs_scan_release_delay_msec')
    pcd_map_path = LaunchConfiguration('pcd_map_path')
    pcd_map_manifest = LaunchConfiguration('pcd_map_manifest')
    pcd_local_map_radius = LaunchConfiguration('pcd_local_map_radius')
    pcd_source_voxel_size = LaunchConfiguration('pcd_source_voxel_size')
    pcd_target_voxel_size = LaunchConfiguration('pcd_target_voxel_size')
    pcd_registration_rate = LaunchConfiguration('pcd_registration_rate')
    pcd_confirmation_frames = LaunchConfiguration('pcd_confirmation_frames')
    pcd_failures_before_bbs = LaunchConfiguration('pcd_failures_before_bbs')
    pcd_publish_tf = LaunchConfiguration('pcd_publish_tf')
    pcd_expected_yaw_deg = LaunchConfiguration('pcd_expected_yaw_deg')
    pcd_expected_yaw_tolerance_deg = LaunchConfiguration('pcd_expected_yaw_tolerance_deg')
    pcd_initial_assembly_enabled = LaunchConfiguration('pcd_initial_assembly_enabled')
    pcd_initial_max_frames = LaunchConfiguration('pcd_initial_max_frames')
    pcd_initial_timeout_sec = LaunchConfiguration('pcd_initial_timeout_sec')
    pcd_initial_required_yaw_deg = LaunchConfiguration('pcd_initial_required_yaw_deg')
    pcd_initial_yaw_tolerance_deg = LaunchConfiguration('pcd_initial_yaw_tolerance_deg')
    pcd_initial_frame_yaw_step_deg = LaunchConfiguration('pcd_initial_frame_yaw_step_deg')
    pcd_initial_max_translation = LaunchConfiguration('pcd_initial_max_translation')
    pcd_initial_voxel_size = LaunchConfiguration('pcd_initial_voxel_size')
    pcd_initial_min_points = LaunchConfiguration('pcd_initial_min_points')
    pcd_initial_min_range = LaunchConfiguration('pcd_initial_min_range')
    pcd_initial_max_range = LaunchConfiguration('pcd_initial_max_range')
    pcd_allow_unverified_map = LaunchConfiguration('pcd_allow_unverified_map')
    waist_scan_enabled = LaunchConfiguration('waist_scan_enabled')
    # The helper's own parameters are built by _waist_helper_parameters()
    # directly from WAIST_HELPER_PARAMETER_TYPES; only the values the localizer
    # also consumes need a named LaunchConfiguration here.
    waist_scan_round_cooldown_sec = LaunchConfiguration(
        'waist_scan_round_cooldown_sec')
    waist_scan_max_rounds = LaunchConfiguration('waist_scan_max_rounds')
    waist_scan_result_timeout_sec = LaunchConfiguration(
        'waist_scan_result_timeout_sec')
    grid_min_ground_height = LaunchConfiguration('grid_min_ground_height')
    grid_max_ground_height = LaunchConfiguration('grid_max_ground_height')
    grid_max_obstacle_height = LaunchConfiguration('grid_max_obstacle_height')
    grid_range_min = LaunchConfiguration('grid_range_min')
    grid_range_max = LaunchConfiguration('grid_range_max')
    grid_cell_size = LaunchConfiguration('grid_cell_size')
    grid_max_ground_angle = LaunchConfiguration('grid_max_ground_angle')
    grid_normal_k = LaunchConfiguration('grid_normal_k')
    grid_cluster_radius = LaunchConfiguration('grid_cluster_radius')
    grid_min_cluster_size = LaunchConfiguration('grid_min_cluster_size')
    grid_map_saver_enabled = LaunchConfiguration('grid_map_saver_enabled')
    grid_map_saver_output_path = LaunchConfiguration('grid_map_saver_output_path')
    rtabmap_detection_rate = LaunchConfiguration('rtabmap_detection_rate')
    rtabmap_localization_detection_rate = LaunchConfiguration(
        'rtabmap_localization_detection_rate')
    # 建图/定位分开控制栅格的地面-障碍分割方式（原来是共享的单一参数，会让
    # "建图想要法线、定位想要省 CPU" 这个需求无法表达；见下方两个 override dict）
    grid_normals_segmentation_mapping = LaunchConfiguration(
        'grid_normals_segmentation_mapping')
    grid_normals_segmentation_localization = LaunchConfiguration(
        'grid_normals_segmentation_localization')
    rgbd_kp_max_features = LaunchConfiguration('rgbd_kp_max_features')
    rgbd_vis_min_inliers = LaunchConfiguration('rgbd_vis_min_inliers')
    battery_gate_enabled = LaunchConfiguration('battery_gate_enabled')
    battery_min_percentage = LaunchConfiguration('battery_min_percentage')
    battery_gate_topic = LaunchConfiguration('battery_gate_topic')
    battery_gate_timeout_sec = LaunchConfiguration('battery_gate_timeout_sec')
    max_map_count = LaunchConfiguration('max_map_count')

    declare_mode = DeclareLaunchArgument(
        'mode', default_value='mapping',
        description="RTAB-Map mode: 'mapping' or 'localization'.",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='离线跑 bag 时设 true (需配合 ros2 bag play --clock); 真机设 false',
    )
    declare_config_file = DeclareLaunchArgument(
        'config_file', default_value='e1r_lidar_imu.yaml',
        description='FAST-LIO config 文件名 (在 fast_lio/config/ 下)',
    )
    declare_database_path = DeclareLaunchArgument(
        'database_path', default_value='~/.ros/rtabmap.db',
        description='RTAB-Map 数据库路径；mapping 会清空此文件，localization 会加载它。',
    )
    declare_bbs_enabled = DeclareLaunchArgument(
        'bbs_enabled', default_value='true',
        description='Automatically run 3D-BBS once in localization mode.',
    )
    declare_bbs_min_level_res = DeclareLaunchArgument(
        'bbs_min_level_res', default_value='0.2',
        description='3D-BBS finest translation resolution in meters.',
    )
    declare_bbs_target_leaf_size = DeclareLaunchArgument(
        'bbs_target_leaf_size', default_value='0.1',
    )
    declare_bbs_source_leaf_size = DeclareLaunchArgument(
        'bbs_source_leaf_size', default_value='0.2',
    )
    declare_bbs_score_threshold_percentage = DeclareLaunchArgument(
        'bbs_score_threshold_percentage', default_value='0.55',
    )
    declare_bbs_timeout_msec = DeclareLaunchArgument(
        'bbs_timeout_msec', default_value='10000',
    )
    declare_bbs_auto_localize_delay_msec = DeclareLaunchArgument(
        'bbs_auto_localize_delay_msec', default_value='2000',
        description='Wait after first scan before the one-shot BBS search.',
    )
    declare_bbs_scan_release_delay_msec = DeclareLaunchArgument(
        'bbs_scan_release_delay_msec', default_value='500',
        description='Delay after initialpose before releasing scans to RTAB-Map.',
    )
    declare_pcd_map_path = DeclareLaunchArgument(
        'pcd_map_path', default_value='',
        description='Read-only global PCD used by the PCD localization backend.',
    )
    declare_pcd_map_manifest = DeclareLaunchArgument(
        'pcd_map_manifest', default_value='',
        description='PCD/DB binding manifest; empty resolves to map_manifest.yaml beside the PCD.',
    )
    declare_pcd_local_map_radius = DeclareLaunchArgument(
        'pcd_local_map_radius', default_value='10.0')
    declare_pcd_source_voxel_size = DeclareLaunchArgument(
        'pcd_source_voxel_size', default_value='0.2')
    declare_pcd_target_voxel_size = DeclareLaunchArgument(
        'pcd_target_voxel_size', default_value='0.2')
    declare_pcd_registration_rate = DeclareLaunchArgument(
        'pcd_registration_rate', default_value='5.0',
        description='SE(2) registration rate in Hz; throttles ICP calls to reduce '
                    'false DEGRADED trips from brief geometry/occlusion noise.')
    declare_pcd_confirmation_frames = DeclareLaunchArgument(
        'pcd_confirmation_frames', default_value='3')
    declare_pcd_failures_before_bbs = DeclareLaunchArgument(
        'pcd_failures_before_bbs', default_value='3')
    declare_pcd_publish_tf = DeclareLaunchArgument(
        'pcd_publish_tf', default_value='false',
        description='Whether the PCD localizer itself broadcasts TF. Default false: '
                    'once localization is established, RTAB-Map is the sole '
                    'map->camera_init authority and the handoff bridge is the sole '
                    'map->base_footprint authority; leaving this true made the '
                    'localizer fight RTAB-Map for the same map->camera_init edge '
                    'during cold start (P1-6). Set true only to run the localizer '
                    'standalone without RTAB-Map.')
    declare_pcd_allow_unverified_map = DeclareLaunchArgument(
        'pcd_allow_unverified_map', default_value='false',
        description='Diagnostic-only override; status remains explicitly UNVERIFIED.')
    declare_waist_scan_enabled = DeclareLaunchArgument(
        'waist_scan_enabled', default_value='true',
        description='BBS候选通过后自主±45°摆腰扫描；默认开，定位全程无需人工旋转。'
                    '仅在机器人正常站立、无下蹲、保护状态正常时使用。')
    # 2026-11: the waist scan is now an absolute-target sequence around a fixed
    # neutral. The old step/convergence/timeout/baseline arguments below are kept
    # as deprecated aliases only: they no longer reach the helper's motion loop.
    declare_waist_scan_zero_rad = DeclareLaunchArgument(
        'waist_scan_zero_rad', default_value='0.0',
        description='腰部绝对零位(rad)。真机已确认 0 为中位；不从每轮当前位置重取。')
    declare_waist_scan_settle_tolerance_rad = DeclareLaunchArgument(
        'waist_scan_settle_tolerance_rad', default_value='0.035',
        description='回中/停稳角度容差(rad)；需与速度、连续新鲜样本同时满足。')
    declare_waist_scan_sweep_tolerance_rad = DeclareLaunchArgument(
        'waist_scan_sweep_tolerance_rad', default_value='0.04',
        description='正负45度扫描端点容差(rad)；回中仍使用独立的0.035 rad容差。')
    declare_waist_scan_settle_velocity_rad_s = DeclareLaunchArgument(
        'waist_scan_settle_velocity_rad_s', default_value='0.035',
        description='停稳速度上限(rad/s)；与角度容差同时连续满足。')
    declare_waist_scan_settle_hold_sec = DeclareLaunchArgument(
        'waist_scan_settle_hold_sec', default_value='0.5',
        description='停稳需连续保持的时间(秒)。')
    declare_waist_scan_settle_min_samples = DeclareLaunchArgument(
        'waist_scan_settle_min_samples', default_value='5',
        description='停稳至少需要的独立新鲜样本数；重复/旧样本不计入。')
    declare_waist_scan_segment_timeout_sec = DeclareLaunchArgument(
        'waist_scan_segment_timeout_sec', default_value='10.0',
        description='单段扫描超时(秒)。')
    declare_waist_scan_center_timeout_sec = DeclareLaunchArgument(
        'waist_scan_center_timeout_sec', default_value='10.0',
        description='回中段超时(秒)；超时即锁定失败，不再自动重试。')
    declare_waist_scan_max_initial_yaw_rad = DeclareLaunchArgument(
        'waist_scan_max_initial_yaw_rad', default_value='0.6',
        description='开始前允许的初始偏角上限(rad)；超出拒绝扫描。')
    declare_waist_scan_max_return_yaw_rad = DeclareLaunchArgument(
        'waist_scan_max_return_yaw_rad', default_value='1.35',
        description='Ctrl+C/停止时允许自动回中的最大偏角(rad)；超出不强行回位。')
    declare_waist_scan_round_cooldown_sec = DeclareLaunchArgument(
        'waist_scan_round_cooldown_sec', default_value='5.0',
        description='硬性轮间隔(秒)，从上一轮确认回中停稳后开始计时。')
    declare_waist_scan_max_rounds = DeclareLaunchArgument(
        'waist_scan_max_rounds', default_value='3',
        description='每次定位会话最多扫描轮数；运行中重复触发不重置计数。')
    declare_waist_scan_feedback_timeout_sec = DeclareLaunchArgument(
        'waist_scan_feedback_timeout_sec', default_value='0.5',
        description='关节反馈过期阈值(秒)；过期立即停止下发。')
    declare_waist_scan_state_timeout_sec = DeclareLaunchArgument(
        'waist_scan_state_timeout_sec', default_value='1.0',
        description='McCommonState 过期阈值(秒)。')
    declare_waist_scan_posture_zero_tolerance_rad = DeclareLaunchArgument(
        'waist_scan_posture_zero_tolerance_rad', default_value='0.03490658503988659',
        description='摆扫启动时腰部俯仰和侧倾允许的零位偏差（rad），默认 2°。')
    declare_waist_scan_feedback_wait_sec = DeclareLaunchArgument(
        'waist_scan_feedback_wait_sec', default_value='15.0',
        description='首轮等待新鲜反馈的最长时间(秒)。')
    declare_waist_scan_result_timeout_sec = DeclareLaunchArgument(
        'waist_scan_result_timeout_sec', default_value='60.0',
        description='C++ 侧等待 helper 本轮结果的上限(秒)；超时按失败处理，不交接。')
    declare_waist_scan_input_priority = DeclareLaunchArgument(
        'waist_scan_input_priority', default_value='80',
        description='摆腰输入源优先级；通过 SDK 仲裁申请控制权，默认 80。')
    declare_waist_scan_axis_map_verified = DeclareLaunchArgument(
        'waist_scan_axis_map_verified', default_value='false',
        description='McCommonState 腰部 pitch/roll 到 bend_forward/bend_sideways 的'
                    '命令映射是否已实机核对。默认 false：非零前弯/侧弯时拒绝自动扫描，'
                    '不猜测映射、不强行归零；中性姿态仍可正常扫描。真机启用前必须确认。')
    # Deprecated 2026-09 arguments: retained so old command lines still start.
    declare_waist_scan_step_rad = DeclareLaunchArgument(
        'waist_scan_step_rad', default_value='0.03',
        description='[已弃用] 旧相对步长参数；现在只取绝对目标，不再影响动作。')
    declare_waist_scan_convergence_rad = DeclareLaunchArgument(
        'waist_scan_convergence_rad', default_value='0.006',
        description='[已弃用] 旧收敛参数；请改用 waist_scan_settle_tolerance_rad。')
    declare_waist_scan_timeout_sec = DeclareLaunchArgument(
        'waist_scan_timeout_sec', default_value='30.0',
        description='[已弃用] 旧整段超时；请改用 waist_scan_segment_timeout_sec。')
    declare_waist_baseline_tolerance_rad = DeclareLaunchArgument(
        'waist_baseline_tolerance_rad', default_value='0.02',
        description='[已弃用] 旧基线容差；请改用 waist_scan_settle_tolerance_rad。')
    declare_pcd_expected_yaw_deg = DeclareLaunchArgument(
        'pcd_expected_yaw_deg', default_value='nan',
        description='冷启动朝向校验：操作员在启动时给出的机器人真实朝向(度)。'
                    '3D-BBS 候选 yaw 与此偏离超过 pcd_expected_yaw_tolerance_deg '
                    '时直接否决；默认 nan 表示不做朝向校验(自动通过)。')
    declare_pcd_expected_yaw_tolerance_deg = DeclareLaunchArgument(
        'pcd_expected_yaw_tolerance_deg', default_value='15.0',
        description='冷启动 BBS 候选朝向校验容差(度)。')
    declare_pcd_initial_assembly_enabled = DeclareLaunchArgument(
        'pcd_initial_assembly_enabled', default_value='true',
        description='多帧重定位：是否启用初始扫描窗口拼接。')
    declare_pcd_initial_max_frames = DeclareLaunchArgument(
        'pcd_initial_max_frames', default_value='30',
        description='多帧重定位：滚动窗口最多保留的视角帧数。')
    declare_pcd_initial_timeout_sec = DeclareLaunchArgument(
        'pcd_initial_timeout_sec', default_value='30.0',
        description='多帧重定位：窗口保留多久的旧帧(秒)；太小会导致攒不满 yaw 覆盖。'
                     '2026-09-10 15.0->30.0：配合腰部自主摆动扫描(±45°模式实测约16.8秒'
                     '物理耗时)，窗口必须大于总耗时，否则扫描前段的帧会在扫完后段之前'
                     '被裁剪掉，导致 yaw 覆盖度反而回缩、永远凑不够90°。')
    declare_pcd_initial_required_yaw_deg = DeclareLaunchArgument(
        'pcd_initial_required_yaw_deg', default_value='90.0',
        description='多帧重定位：冷启动确认所需的最小 yaw 覆盖(度)。')
    declare_pcd_initial_yaw_tolerance_deg = DeclareLaunchArgument(
        'pcd_initial_yaw_tolerance_deg', default_value='5.0',
        description='多帧重定位：yaw 覆盖达标容差(度)。')
    declare_pcd_initial_frame_yaw_step_deg = DeclareLaunchArgument(
        'pcd_initial_frame_yaw_step_deg', default_value='10.0',
        description='多帧重定位：相邻保留视角的最小 yaw 间隔(度)。')
    declare_pcd_initial_max_translation = DeclareLaunchArgument(
        'pcd_initial_max_translation', default_value='0.5',
        description='多帧重定位：窗口内允许的最大平移(米)，超限重建窗口。')
    declare_pcd_initial_voxel_size = DeclareLaunchArgument(
        'pcd_initial_voxel_size', default_value='0.1',
        description='多帧重定位：窗口拼图体素滤波尺寸(米)。')
    declare_pcd_initial_min_points = DeclareLaunchArgument(
        'pcd_initial_min_points', default_value='1000',
        description='多帧重定位：判定 ready 所需的最小拼图点数。')
    declare_pcd_initial_min_range = DeclareLaunchArgument(
        'pcd_initial_min_range', default_value='0.5',
        description='多帧重定位：单帧点云最小保留距离(米)。')
    declare_pcd_initial_max_range = DeclareLaunchArgument(
        'pcd_initial_max_range', default_value='100.0',
        description='多帧重定位：单帧点云最大保留距离(米)。')
    declare_grid_min_ground_height = DeclareLaunchArgument(
        'grid_min_ground_height', default_value='-1.35',
        description='RTAB-Map 2D 栅格地面最小高度(相对 body_zup 局部 z-up scan, 单位 m)',
    )
    declare_grid_max_ground_height = DeclareLaunchArgument(
        'grid_max_ground_height', default_value='-0.9',
        description='RTAB-Map 2D 栅格地面最大高度(相对 body_zup 局部 z-up scan, 单位 m)',
    )
    declare_grid_max_obstacle_height = DeclareLaunchArgument(
        'grid_max_obstacle_height', default_value='0.6',
        description='RTAB-Map 2D 栅格障碍物最大高度(相对 body_zup 局部 z-up scan, 单位 m)',
    )
    declare_grid_range_min = DeclareLaunchArgument(
        'grid_range_min', default_value='0.4',
        description='RTAB-Map 2D 栅格 scan 最小距离(单位 m)',
    )
    declare_grid_range_max = DeclareLaunchArgument(
        'grid_range_max', default_value='8.0',
        description='RTAB-Map 2D 栅格 scan 最大距离(单位 m)',
    )
    declare_grid_cell_size = DeclareLaunchArgument(
        'grid_cell_size', default_value='0.05',
        description='RTAB-Map 2D 栅格分辨率(米/格)',
    )
    declare_grid_max_ground_angle = DeclareLaunchArgument(
        'grid_max_ground_angle', default_value='25',
        description='RTAB-Map 法线分割: 地面法线相对 z-up 的最大夹角(deg)',
    )
    declare_grid_normal_k = DeclareLaunchArgument(
        'grid_normal_k', default_value='15',
        description='RTAB-Map 法线分割: 估计每个点法线时使用的邻居数量',
    )
    declare_grid_cluster_radius = DeclareLaunchArgument(
        'grid_cluster_radius', default_value='0.15',
        description='RTAB-Map 法线分割: ground/obstacle 聚类半径(单位 m)',
    )
    declare_grid_min_cluster_size = DeclareLaunchArgument(
        'grid_min_cluster_size', default_value='25',
        description='RTAB-Map 投影到 2D 栅格前保留的最小点簇大小',
    )
    declare_grid_map_saver_enabled = DeclareLaunchArgument(
        'grid_map_saver_enabled', default_value='true',
        description='mapping 阶段是否启用 grid_map_saver：建图结束时把 /rtabmap/map 最后一帧存成 map2d/ 下的 pgm+yaml',
    )
    declare_grid_map_saver_output_path = DeclareLaunchArgument(
        'grid_map_saver_output_path', default_value='',
        description='建图结束时保存地图(.pgm/.yaml)的路径前缀；留空则默认存到 database_path 同目录下的 map2d/ 子目录，文件名与db同名(不带.db)',
    )
    declare_rtabmap_detection_rate = DeclareLaunchArgument(
        'rtabmap_detection_rate', default_value='0.5',
        description='mapping 模式下 RTAB-Map 检测/处理频率(Hz)。默认 0.5 以压低 CPU'
                    '(只降处理频率/尖峰频率, 不降单次尖峰幅度)；地图点变稀、回环响应变慢，'
                    '如需更密建图可传 1.0。',
    )
    declare_rtabmap_localization_detection_rate = DeclareLaunchArgument(
        'rtabmap_localization_detection_rate', default_value='0.3',
        description='定位模式(map provider)的 RTAB-Map 检测频率(Hz)。0.3 进一步压低'
                    ' 平均/尖峰频次(只降频率, 不降单次尖峰高度)，代价是 /map 与 '
                    'map->camera_init 更新变稀(约 3.3s 一次)；定位对频率不敏感，一般可接受。',
    )
    # 3D 点法线地面/障碍分割：建图与定位分开两个参数（各自的 Node override dict 里生效，
    # 不放共享 rtabmap_params —— 放共享 dict 会让"为建图调的参数静默流到定位实例"，
    # 就是 2026-09-09 RGBD/OptimizeFromGraphEnd 那个致命坑的机制）。
    declare_grid_normals_segmentation_mapping = DeclareLaunchArgument(
        'grid_normals_segmentation_mapping', default_value='true',
        description='【仅建图】3D 点法线地面/障碍物分割开关，默认 true（栅格图更完整、'
                    '低矮平坦障碍物不会被当地面漏画）。false 回退用 z 高度阈值'
                    '(Min/MaxGroundHeight + MaxObstacleHeight) 分地面/障碍物，省大量 CPU，'
                    '但出来的 2D 图障碍物稀疏、碎。',
    )
    declare_grid_normals_segmentation_localization = DeclareLaunchArgument(
        'grid_normals_segmentation_localization', default_value='false',
        description='【仅定位】同一开关，默认 false（省 CPU 给 ICP/视觉回环/open_pnc）。'
                    '定位精度与导航都不受影响：该参数只作用于 occupancy grid 的地面/障碍分割，'
                    '不参与 ICP 匹配（Reg/Strategy=1 用 scan_cloud 激光本身）也不参与视觉词袋回环；'
                    '而 open_pnc 吃的是从 db 导出的静态 map_clean.yaml（建图时用法线算好烧进 db 的），'
                    '在线 /rtabmap/map 只用于可视化（Foxglove）。'
                    '注：open_pnc 的 use_grid_map_bridge 与此无关 —— 那是把系统自带 open_perception 的'
                    ' grid_map_msgs/GridMap（semantic/freespace/elevation 多图层）转成标准 '
                    'nav_msgs/OccupancyGrid 的可选工具节点，其 launch 注释明写 '
                    '"neither mode consumes its output"（导航两种模式都不消费它的输出）。',
    )
    declare_rgbd_kp_max_features = DeclareLaunchArgument(
        'rgbd_kp_max_features', default_value='300',
        description='mapping 阶段视觉词袋每帧特征点数量上限(Kp/MaxFeatures)，'
                    '控制描述子体积和CPU开销；配合 Mem/BinDataKept=false 一起'
                    '控制db增速（照片/深度不落盘，词袋与激光点云照常落盘）。',
    )
    declare_rgbd_vis_min_inliers = DeclareLaunchArgument(
        'rgbd_vis_min_inliers', default_value='20',
        description='视觉回环候选几何验证的最小内点数(Vis/MinInliers)。')
    declare_rectify_scale = DeclareLaunchArgument(
        'rectify_scale', default_value='0.35',
        description='stereo_sync δR 二次 rectify 的输出分辨率倍率(0<scale<=1)，'
                    '<1 时 remap 输出降采样图、同步缩放 camera_info 内参以大幅'
                    '降低 CPU 占用；1.0 = 全分辨率(旧行为)。')

    # —— 客户体验功能：电池启动控制 + 地图数量控制 ——
    declare_battery_gate_enabled = DeclareLaunchArgument(
        'battery_gate_enabled', default_value='true',
        description='是否启用电池低电量启动拦截（false 可用于离线回放/调测）。',
    )
    declare_battery_min_percentage = DeclareLaunchArgument(
        'battery_min_percentage', default_value='15',
        description='电池剩余容量百分比阈值：<= 该值则拒绝启动建图/定位。',
    )
    declare_battery_gate_topic = DeclareLaunchArgument(
        'battery_gate_topic', default_value='/aima/hal/pmu/state',
        description='电池状态话题（aimdk_msgs/msg/PmuState，取 '
                    'battery_remaining_capacity_percentage 字段）。',
    )
    declare_battery_gate_timeout_sec = DeclareLaunchArgument(
        'battery_gate_timeout_sec', default_value='5.0',
        description='等待电池信号的最长时间(秒)；超时按 fail-open 放行并告警。',
    )
    declare_max_map_count = DeclareLaunchArgument(
        'max_map_count', default_value='20',
        description='地图数量上限：mapping 模式下，database_path 所在目录的 .db '
                    '地图数达到该值时拒绝启动（<=0 表示不限制）。',
    )
    declare_stereo_extrinsic_file = DeclareLaunchArgument(
        'stereo_extrinsic_file',
        default_value='/home/agi/open_perception/config/stereo_extrinsic.json',
        description='双目外参 JSON（含 R/T）。文件不存在或不可用时，'
                    '桥接改用 CameraInfo 的内参 + TF 的左右目外参兜底。',
    )

    fast_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(fast_lio_share, 'launch', 'mapping.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'config_file': config_file,
            'rviz': 'false',
            'fastlio_output': 'both',
        }.items(),
    )
    # Publishes camera_init -> base_link from FAST-LIO /Odometry and the
    # robot physical base_link -> lidar_chest_front transform. In the
    # production (pure-LiDAR) launch file this only runs in localization
    # mode, since mapping there never touches the robot's physical URDF
    # tree (RTAB-Map only needs body_zup/camera_init from FAST-LIO).
    #
    # Here it must also run in mapping mode: the stereo camera adds
    # stereo_head_front, which only exists on the physical URDF tree
    # (base_link -> pelvis -> ... -> head_pitch_link ->
    # stereo_head_front, published by the robot's own
    # robot_state_publisher/HAL, independent of this launch file).
    # Without this bridge, body_zup (FAST-LIO's own tree) and
    # stereo_head_front sit in two disconnected TF trees and RTAB-Map's
    # convertRGBDMsgs() fails every frame with "Tf has two or more
    # unconnected trees" (2026-08-14 real-robot repro). Bridging
    # camera_init -> base_link makes camera_init the shared ancestor that
    # connects both trees.
    tf_bridge = Node(
        package='fast_lio', executable='fastlio_tf_bridge',
        name='fastlio_tf_bridge', output='both',
        parameters=[{'tf_lookup_timeout_sec': 0.25}],
    )

    # stereo_dmabuf_bridge: 两种模式都需要，为 stereo_sync 提供相机图像和 camera_info。
    # Child shells inherit the SDK overlay from the configured agi container.
    stereo_extrinsic_file = LaunchConfiguration('stereo_extrinsic_file')
    stereo_dmabuf_bridge = ExecuteProcess(
        name='stereo_dmabuf_bridge',
        cmd=[
            'bash', '-c',
            f'python3 {ws_root}/tools/stereo_bridge/stereo_dmabuf_bridge.py'
            ' --ros-args -p extrinsic_file:="${STEREO_EXTRINSIC_FILE}"',
        ],
        additional_env={'STEREO_EXTRINSIC_FILE': stereo_extrinsic_file},
        # 校正建不起来时桥接会退出；让整个 launch 一起停，避免空跑出一张空地图。
        on_exit=Shutdown(reason='立体校正未建立：外参文件缺失且 TF 外参不可用'),
        output='both',
    )

    # waist_scan_helper: 只在 localization 且 waist_scan_enabled=true 时启动。
    # 由 launch 生命周期管理：helper 非零退出 → 停掉整条定位链；正常交接退出
    # （0）→ 不影响 launch。Ctrl+C 时 launch 先发 SIGINT 让 helper 有界回中，
    # sigterm/sigkill 宽限显式放大，不依赖默认 5 秒强杀。
    waist_scan_helper = Node(
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization' and '", waist_scan_enabled, "' == 'true'",
        ])),
        package='fast_lio', executable='waist_scan_helper.py',
        name='waist_scan_helper', output='both',
        parameters=[_waist_helper_parameters()],
        # 15 s SIGTERM grace covers a bounded 10 s return plus 2 s service
        # cleanup; SIGKILL only after that (power loss/SIGKILL cannot guarantee
        # centering and is logged as unconfirmed).
        sigterm_timeout='15',
        sigkill_timeout='5',
    )
    # Helper lifecycle: 0 = normal handoff/stop (launch untouched); any non-zero
    # exit = a failed or unconfirmed scan, which must stop the localization
    # chain rather than leave a localizer that could still hand off.
    waist_scan_helper_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=waist_scan_helper,
            on_exit=_waist_scan_helper_exit,
        )
    )
    # The localizer's own terminal-failure exit code (2) is handled by
    # pcd_localizer_exit, registered next to pcd_localizer below.
    # The localizer turns a terminal waist failure into a non-zero exit; launch
    # must not keep the rest of the pipeline running in that case. A normal
    # handoff or Ctrl+C exits 0 and is left alone. Registered after
    # pcd_localizer so the target action exists (see the end of the function).

    # 双目视觉词袋在 mapping 与 localization 两个阶段都启动：用 stereo_sync
    # 同步 stereo_head_front 的左右 RGB，靠视差合成 RGBDImage 消息（无深度相机）。
    # mapping 喂给 mapping_node 做外观词袋建图；localization 喂给
    # pcd_occupancy_map_provider 做视觉辅助回环判断。
    stereo_sync_node = Node(
        package='rtabmap_sync', executable='stereo_sync',
        name='stereo_sync', output='both',
        parameters=[{
            'use_sim_time': use_sim_time,
            'approx_sync': True,
            'queue_size': 30,
            'sync_queue_size': 30,
            # camera_info 已改为"订阅一次即缓存"(latch/TRANSIENT_LOCAL)，不参与
            # message_filters 时间同步，因此 approx_sync 只同步左右两张 RGB 图。
            # 左右图硬件同步、时间戳差 ~4ms，阈值从 2.0 收紧到 0.02，既容下
            # 少量抖动，又不会让远距离错配的帧成对。
            'approx_sync_max_interval': 0.02,
            # qos 必须显式设 1(RELIABLE)：默认 0(SYSTEM_DEFAULT) 会让所有
            # 订阅端变成 BEST_EFFORT，而 bridge 的 camera_info 是
            # RELIABLE+TRANSIENT_LOCAL 只发一次的 latch 样本 —— BEST_EFFORT
            # 读者拿不到 TRANSIENT_LOCAL 历史样本，stereo_sync 收不到
            # camera_info 就每帧静默 return，/rgbd_image 永不发布，
            # rtabmap 一直刷 "Did not receive data"。(2026-09-03 A/B 实测:
            # qos=0 收 0 帧, qos=1 收 102 帧/8.46Hz)
            'qos': 1,
            # 双目在线自标定的持久化结果：左右相对旋转修正量 δR。文件存在时
            # stereo_sync 启动加载，对每帧左右图做二次 rectify（平分旋转）+ 更新
            # camera_info R；文件不存在则直通并 WARN（先跑 calib/stereo_self_calib.py）。
            'delta_R_file': '',  # 固件1.2: 桥接节点已做完整 fisheye rectify, 关 delta_R
            # δR 二次 rectify 的输出分辨率倍率：0.5 = 半分辨率，CPU 约降为 1/4；
            # 1.0 = 全分辨率(旧行为)。半分辨率下垂视差修正仍保持亚像元精度。
            'rectify_scale': ParameterValue(
                LaunchConfiguration('rectify_scale'), value_type=float),
        }],
        remappings=[
            ('left/image_rect', '/stereo_bridge/left/image_rect'),
            ('right/image_rect', '/stereo_bridge/right/image_rect'),
            ('left/camera_info', '/stereo_bridge/left/camera_info'),
            ('right/camera_info', '/stereo_bridge/right/camera_info'),
            # stereo_sync 合成后同样发布在 rgbd_image（rtabmap_msgs/RGBDImage）。
            ('rgbd_image', '/rgbd_image'),
        ],
    )

    # 这个字典完全以当前已验证的 mapping 启动参数为基准。定位只添加内存策略，
    # 不再悄悄丢失 ICP gate、proximity 或法线地面分割等几何约束。
    rtabmap_params = {
        'use_sim_time': use_sim_time,
        'database_path': database_path,
        'frame_id': 'body_zup',
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_scan_cloud': True,
        'subscribe_odom_info': False,
        'odom_frame_id': 'camera_init',
        'approx_sync': False,
        'wait_for_transform': 0.2,
        'qos': 1,

        'Reg/Strategy': '1',
        'Icp/PointToPlane': 'true',
        'Icp/Iterations': '8',
        'Icp/VoxelSize': '0.05',
        'Icp/Epsilon': '0.001',
        'Icp/CorrespondenceRatio': '0.225',
        'Icp/MaxCorrespondenceDistance': '0.15',
        'Icp/MaxTranslation': '0.3',
        'Icp/MaxRotation': '0.3',
        'Icp/PointToPlaneK': '5',
        'Icp/PointToPlaneRadius': '0.0',

        'RGBD/LinearUpdate': '0.05',
        'RGBD/AngularUpdate': '0.05',
        'Rtabmap/DetectionRate': ParameterValue(rtabmap_detection_rate, value_type=str),
        'Mem/NotLinkedNodesKept': 'false',
        'RGBD/ProximityBySpace': 'true',
        'RGBD/ProximityPathMaxNeighbors': '5',
        'RGBD/ProximityMaxGraphDepth': '0',
        # Was unset (defaults to 10 m). Confirmed via corelib/src/Rtabmap.cpp
        # (~line 2716, graph::findNearestNodes) that in localization mode
        # (Mem/IncrementalMemory=false) THIS is the actual candidate-search
        # radius for proximity detection -- ProximityMaxGraphDepth above is
        # only consulted when _memory->isIncremental() is true, i.e. it does
        # nothing here. Smaller radius = fewer of the 286 WM nodes considered
        # per scan = less CPU.
        'RGBD/LocalRadius': '2',
        'RGBD/OptimizeMaxError': '2',
        # 官方默认 false。09-03 改成 true 是想"降 CPU"，但那是误判：它不省 CPU
        # （只是换图优化的锚定节点）。真正的坑是 localization 模式会继承它：此时
        # rtabmap 不再修正 map->camera_init，而是把整张图搬到机器人脚下
        # （_mapCorrection 恒为单位阵，Rtabmap.cpp process() 的 optimizeFromGraphEnd
        # 分岔 + "Map correction should be identity" 断言）→ body_zup/base_footprint
        # 分叉、/map 倾斜对不上，正是 2026-09-09 定位故障的根因。必须 false。
        'RGBD/OptimizeFromGraphEnd': 'false',
        # G2O 单次收敛迭代 20 -> 10，直接砍单次图优化尖峰幅度。
        'Optimizer/Iterations': '10',
        'Reg/Force3DoF': 'true',
        # 视觉回环候选几何验证最小内点数；默认 20，门开合/自相似场景下
        # 外观相似但几何立不住的假候选易误报，提高拦住假回环。
        'Vis/MinInliers': ParameterValue(rgbd_vis_min_inliers, value_type=str),
        'Mem/STMSize': '5', 
        # 回环/图优化后一旦位姿图有变化就全量重建在线 /rtabmap/map（默认 0.01m
        # 是"位姿移动超过该值才重建"；设 0 = 任何修正都重建，消除在线地图的
        # 未刷新重影，代价是每次回环全量重投影的 CPU 上升）。
        'GridGlobal/UpdateError': '0.01',

        'Grid/Sensor': '0',
        'Grid/3D': 'false',
        'Grid/RayTracing': 'true',
        # 'Grid/NormalsSegmentation' 不在这里设：建图/定位要不同的值，分别在
        # mapping_node 和 pcd_occupancy_map_provider 的 override dict 里覆盖
        # （grid_normals_segmentation_mapping / _localization）。写在这个共享 dict 里
        # 会让两个实例一起变 —— 09-09 OptimizeFromGraphEnd 那个坑就是这么来的。
        'Grid/MaxGroundAngle': ParameterValue(grid_max_ground_angle, value_type=str),
        'Grid/NormalK': ParameterValue(grid_normal_k, value_type=str),
        'Grid/ClusterRadius': ParameterValue(grid_cluster_radius, value_type=str),
        'Grid/MinClusterSize': ParameterValue(grid_min_cluster_size, value_type=str),
        'Grid/FlatObstacleDetected': 'true',
        'Grid/NoiseFilteringRadius': '0.15',
        'Grid/NoiseFilteringMinNeighbors': '5',
        'Grid/CellSize': ParameterValue(grid_cell_size, value_type=str),
        'Grid/RangeMin': ParameterValue(grid_range_min, value_type=str),
        'Grid/RangeMax': ParameterValue(grid_range_max, value_type=str),
        'Grid/MinGroundHeight': ParameterValue(grid_min_ground_height, value_type=str),
        'Grid/MaxGroundHeight': ParameterValue(grid_max_ground_height, value_type=str),
        'Grid/MaxObstacleHeight': ParameterValue(grid_max_obstacle_height, value_type=str),
    }

    # mapping_node 在共享 rtabmap_params 基础上追加视觉词袋覆盖：打开
    # RGBDImage 订阅，并用 Mem/BinDataKept=false（照片/深度不落盘）+
    # Kp/MaxFeatures 控制db增速/CPU
    # 开销（详见文件头 docstring）。pcd_occupancy_map_provider (localization
    # 阶段的地图提供者) 不追加这些覆盖，继承 rtabmap_params 里的
    # subscribe_rgb/depth=False，保持纯几何、不受本文件影响。
    #
    # approx_sync 必须在这里覆盖成 True：共享 rtabmap_params 里的
    # approx_sync=False 是给纯激光场景设的 (scan_cloud 和 FAST-LIO odom
    # 走同一条时钟)。一旦订阅 /rgbd_image，它带的是相机自己的时间戳，跟
    # /cloud_registered_body_zup 不可能 exact 对齐，exact sync 会一直等不到
    # 匹配对、5秒打印一次 "Did not receive data" 卡死不出数据 (2026-08-14
    # 真机实测复现)。
    mapping_node = Node(
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
        package='rtabmap_slam', executable='rtabmap',
        namespace='rtabmap', name='rtabmap', output='both',
        parameters=[
            rtabmap_params,
            {
                # Surface-normal tolerance is independent of the 0.3 rad pose correction limit.
                'Icp/MaxCorrespondenceAngle': '0.6',
                'RGBD/LocalIcpFallback': 'true',
                'subscribe_rgb': False,
                'subscribe_depth': False,
                'subscribe_rgbd': True,
                'approx_sync': True,
                'Mem/ImageKept': 'false',
                'Mem/BinDataKept': 'false',
                'Kp/MaxFeatures': ParameterValue(rgbd_kp_max_features, value_type=str),
                # 建图用法线分割（栅格图完整、低矮障碍不漏）；本 Node 只在 mode=mapping
                # 时创建，所以不会污染定位实例。
                'Grid/NormalsSegmentation': ParameterValue(
                    grid_normals_segmentation_mapping, value_type=str),
            },
        ],
        remappings=[
            ('scan_cloud', '/cloud_registered_body_zup'),
            ('rgbd_image', '/rgbd_image'),
        ],
        arguments=['-d'],
        # 限制 rtabmap 内部 OpenMP/TBB 并行线程，压多核 CPU 尖峰(配合 executor_num_threads=2)
        exec_name='slam_rtabmap',
        prefix='env OMP_NUM_THREADS=2 TBB_NUM_THREADS=2',
    )

    # mapping 阶段：建图结束(收到SIGINT正常关闭)时，把 /rtabmap/map 最后一帧原样存成
    # map2d/ 下的 pgm+yaml。纯透传落盘，不做任何格子级过滤/锁定，不写数据库，
    # 不影响 RTAB-Map Viewer 或 rtabmap_db_to_map.sh 离线重算。
    grid_map_saver = Node(
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'mapping' and '", grid_map_saver_enabled, "'.lower() == 'true'"])),
        package='fast_lio', executable='grid_map_saver',
        name='grid_map_saver', output='both',
        parameters=[{
            'use_sim_time': use_sim_time,
            'output_path': ParameterValue(grid_map_saver_output_path, value_type=str),
            'database_path': database_path,
        }],
        remappings=[('grid_map', '/rtabmap/map')],
    )

    bbs_relocalizer = Node(
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization' and '",
            bbs_enabled, "'.lower() == 'true'",
        ])),
        package='fastlio_bbs_localization',
        executable='fastlio_bbs_relocalizer',
        name='fastlio_bbs_relocalizer',
        output='both',
        parameters=[{
            'use_sim_time': use_sim_time,
            'database_path': database_path,
            'target_pcd_path': pcd_map_path,
            'auto_localize': True,
            'publish_initialpose': False,
            'release_scan_gate': False,
            'output_global_pose_only': True,
            'min_level_res': ParameterValue(bbs_min_level_res, value_type=float),
            'target_leaf_size': ParameterValue(bbs_target_leaf_size, value_type=float),
            'source_leaf_size': ParameterValue(bbs_source_leaf_size, value_type=float),
            'score_threshold_percentage': ParameterValue(
                bbs_score_threshold_percentage, value_type=float),
            'timeout_msec': ParameterValue(bbs_timeout_msec, value_type=int),
            'auto_localize_delay_msec': ParameterValue(
                bbs_auto_localize_delay_msec, value_type=int),
            'scan_release_delay_msec': ParameterValue(
                bbs_scan_release_delay_msec, value_type=int),
        }],
    )

    pcd_localizer = Node(
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization'",
        ])),
        package='fastlio_pcd_localization',
        executable='fastlio_pcd_localizer_node',
        name='fastlio_pcd_localizer',
        output='both',
        parameters=[{
            'use_sim_time': use_sim_time,
            'pcd_path': pcd_map_path,
            'manifest_path': pcd_map_manifest,
            # Empty means the verified manifest supplies the bound DB path.
            'database_path': '',
            'allow_unverified_map': ParameterValue(
                pcd_allow_unverified_map, value_type=bool),
            'waist_scan_enabled': ParameterValue(
                waist_scan_enabled, value_type=bool),
            'waist_scan_max_rounds': ParameterValue(
                waist_scan_max_rounds, value_type=int),
            'waist_scan_round_cooldown_sec': ParameterValue(
                waist_scan_round_cooldown_sec, value_type=float),
            'waist_scan_result_timeout_sec': ParameterValue(
                waist_scan_result_timeout_sec, value_type=float),
            'local_map_xy_radius': ParameterValue(
                pcd_local_map_radius, value_type=float),
            'source_voxel_size': ParameterValue(
                pcd_source_voxel_size, value_type=float),
            'target_voxel_size': ParameterValue(
                pcd_target_voxel_size, value_type=float),
            'registration_rate_hz': ParameterValue(
                pcd_registration_rate, value_type=float),
            'confirmation_count': ParameterValue(
                pcd_confirmation_frames, value_type=int),
            'failure_count_to_degraded': ParameterValue(
                pcd_failures_before_bbs, value_type=int),
            'publish_tf': ParameterValue(pcd_publish_tf, value_type=bool),
            'pcd_expected_yaw_deg': ParameterValue(
                pcd_expected_yaw_deg, value_type=float),
            'pcd_expected_yaw_tolerance_deg': ParameterValue(
                pcd_expected_yaw_tolerance_deg, value_type=float),
            'pcd_initial_assembly_enabled': ParameterValue(
                pcd_initial_assembly_enabled, value_type=bool),
            'pcd_initial_max_frames': ParameterValue(
                pcd_initial_max_frames, value_type=int),
            'pcd_initial_timeout_sec': ParameterValue(
                pcd_initial_timeout_sec, value_type=float),
            'pcd_initial_required_yaw_deg': ParameterValue(
                pcd_initial_required_yaw_deg, value_type=float),
            'pcd_initial_yaw_tolerance_deg': ParameterValue(
                pcd_initial_yaw_tolerance_deg, value_type=float),
            'pcd_initial_frame_yaw_step_deg': ParameterValue(
                pcd_initial_frame_yaw_step_deg, value_type=float),
            'pcd_initial_max_translation': ParameterValue(
                pcd_initial_max_translation, value_type=float),
            'pcd_initial_voxel_size': ParameterValue(
                pcd_initial_voxel_size, value_type=float),
            'pcd_initial_min_points': ParameterValue(
                pcd_initial_min_points, value_type=int),
            'pcd_initial_min_range': ParameterValue(
                pcd_initial_min_range, value_type=float),
            'pcd_initial_max_range': ParameterValue(
                pcd_initial_max_range, value_type=float),
            'tf_lookup_timeout_sec': 0.5,
            'maximum_iterations': 20,
            'normal_radius': 0.5,
            'max_correspondence_distance': 0.3,
            'icp_iteration_trace': False,
            'profile_logging_enabled': False,
            'temporal_logging_enabled': False,
        }],
    )
    # A terminal waist failure makes the localizer exit non-zero after stopping
    # its own spin; the whole chain must then stop instead of running on as if
    # localization had succeeded. A normal handoff or Ctrl+C exits 0.
    pcd_localizer_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=pcd_localizer,
            on_exit=_pcd_localizer_exit,
        )
    )

    # Phase 1 (2026-08-12): this instance now does real continuous
    # localization -- subscribes to the same body_zup cloud the mapping node
    # uses, and publishes map->camera_init once RTAB-Map processes the
    # initialpose that pcd_localizer sends after cold-start confirmation.
    # 它直接打开 database_path 指向的原始 db（不再做运行时副本）：2026-09-09 实测
    # 定位模式关库时确实会写 db，但逐表比对后唯一变化是 Admin.time_enter 时间戳，
    # Node/Link/Feature/Word/Data/Statistics 全部字节一致，地图数据不受影响；
    # 且 PCD localizer 并不校验 db 哈希（map_manager.cpp 直接 (void)database_path）。
    #
    # 本文件让此节点在定位阶段也订阅双目合成的 /rgbd_image，用与建图一致的
    # 视觉词袋召回候选 + ICP 验证做视觉辅助回环判断（与建图 mapping_node 同参）。
    pcd_occupancy_map_provider = Node(
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization'",
        ])),
        package='rtabmap_slam', executable='rtabmap',
        namespace='rtabmap_map_provider', name='rtabmap_map_provider', output='both',
        parameters=[
            rtabmap_params,
            {
                # 与 rtabmap_params 同一张原始 db（显式写出，防共享字典漂移）。
                'database_path': database_path,
                'subscribe_scan_cloud': True,
                'subscribe_rgb': False,
                'subscribe_depth': False,
                'subscribe_rgbd': True,
                'approx_sync': True,
                'Mem/ImageKept': 'false',
                'Mem/BinDataKept': 'false',
                'Kp/MaxFeatures': ParameterValue(rgbd_kp_max_features, value_type=str),
                'Icp/CorrespondenceRatio': '0.2',
                # 定位不用法线分割（省 CPU 给 ICP/视觉回环/open_pnc）。不影响定位精度：
                # 该参数只管 occupancy grid 的地面/障碍分割，不参与 ICP 匹配与视觉回环；
                # 导航吃的是 db 导出的静态 map_clean.yaml，在线 /rtabmap/map 仅供可视化。
                # （open_pnc 的 use_grid_map_bridge 与此无关：那是把系统自带 open_perception 的
                #  GridMap 转成 OccupancyGrid 的可选工具，launch 注释写明导航两种模式都不消费它。）
                'Grid/NormalsSegmentation': ParameterValue(
                    grid_normals_segmentation_localization, value_type=str),
                # 定位模式必须 false：true 时 rtabmap 把整张图搬到机器人脚下、
                # map->camera_init 恒为单位阵（见 Rtabmap.cpp process() 的
                # optimizeFromGraphEnd 分岔）。显式覆盖，防共享 rtabmap_params 被改回 true。
                'RGBD/OptimizeFromGraphEnd': 'false',
                'publish_tf': True,
                'Mem/IncrementalMemory': 'False',
                'Mem/InitWMWithAllNodes': 'True',
                # 定位模式降档检测频率，显著降低该 rtabmap 实例的 ICP+栅格 CPU
                # (实测占满一核)。覆盖 rtabmap_params 里的 mapping 值。
                'Rtabmap/DetectionRate': ParameterValue(
                    rtabmap_localization_detection_rate, value_type=str),
            },
        ],
        remappings=[
            # Publish the 2D grid on /rtabmap/map (same name as mapping mode)
            # rather than /map: the robot's own navigation stack (costmap_ros_node)
            # also publishes /map, and two authorities on one topic make the grid
            # flicker/disappear in viz. SLAM's map keeps its own name here.
            ('map', '/rtabmap/map'),
            ('scan_cloud', '/cloud_registered_body_zup'),
            ('rgbd_image', '/rgbd_image'),
            # This node runs under namespace='rtabmap_map_provider', so the
            # relative topic name "initialpose" resolves to
            # /rtabmap_map_provider/initialpose by default -- pcd_localizer
            # and the handoff bridge both publish/subscribe the global
            # /initialpose, so without this remap RTAB-Map never sees the
            # handoff pose at all (map->camera_init stays at identity
            # forever, discovered 2026-08-12 from a frozen tf2_echo).
            ('initialpose', '/initialpose'),
        ],
        # 限制 rtabmap 内部 OpenMP/TBB 并行线程，压多核 CPU 尖峰(配合 executor_num_threads=2)
        exec_name='slam_rtabmap',
        prefix='env OMP_NUM_THREADS=2 TBB_NUM_THREADS=2',
    )

    # Phase 1 (2026-08-12): bridges the RTAB-Map-confirmed map->camera_init
    # correction (once no longer identity) or the pcd_localizer-confirmed
    # initialpose (at the handoff instant, before RTAB-Map has processed it)
    # into a single-hop map->base_footprint at IMU rate, matching the shape
    # Nav2 requires. See fastlio_pcd_handoff_bridge.cpp.
    pcd_handoff_bridge = Node(
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization'",
        ])),
        package='fast_lio', executable='fastlio_pcd_handoff_bridge',
        name='fastlio_pcd_handoff_bridge', output='both',
        parameters=[{
            'use_sim_time': use_sim_time,
            'imu_topic': '/aima/hal/sensor/lidar_chest_front/imu',
            # 必须 >= 一个 rtabmap 检测周期，否则会在 rtabmap 还没处理 initialpose
            # 之前就误读它自己 ICP 出的(朝向错的)非单位 map->camera_init，导致
            # base_footprint 方向错、与 base_link 及以下脱节。0.3Hz 周期 3.3s，设 4s。
            'min_settle_sec': 4.0,
        }],
    )

    return LaunchDescription([
        declare_mode,
        DeclareLaunchArgument(
            'console_mode', default_value='summary', choices=['summary', 'full'],
            description='终端输出关键状态或完整日志，两种模式均写入 launch.log。'),
        declare_use_sim_time,
        declare_config_file,
        declare_database_path,
        declare_bbs_enabled,
        declare_bbs_min_level_res,
        declare_bbs_target_leaf_size,
        declare_bbs_source_leaf_size,
        declare_bbs_score_threshold_percentage,
        declare_bbs_timeout_msec,
        declare_bbs_auto_localize_delay_msec,
        declare_bbs_scan_release_delay_msec,
        declare_pcd_map_path,
        declare_pcd_map_manifest,
        declare_pcd_local_map_radius,
        declare_pcd_source_voxel_size,
        declare_pcd_target_voxel_size,
        declare_pcd_registration_rate,
        declare_pcd_confirmation_frames,
        declare_pcd_failures_before_bbs,
        declare_pcd_publish_tf,
        declare_pcd_expected_yaw_deg,
        declare_pcd_expected_yaw_tolerance_deg,
        declare_pcd_initial_assembly_enabled,
        declare_pcd_initial_max_frames,
        declare_pcd_initial_timeout_sec,
        declare_pcd_initial_required_yaw_deg,
        declare_pcd_initial_yaw_tolerance_deg,
        declare_pcd_initial_frame_yaw_step_deg,
        declare_pcd_initial_max_translation,
        declare_pcd_initial_voxel_size,
        declare_pcd_initial_min_points,
        declare_pcd_initial_min_range,
        declare_pcd_initial_max_range,
        declare_pcd_allow_unverified_map,
        declare_waist_scan_enabled,
        declare_waist_scan_zero_rad,
        declare_waist_scan_settle_tolerance_rad,
        declare_waist_scan_sweep_tolerance_rad,
        declare_waist_scan_settle_velocity_rad_s,
        declare_waist_scan_settle_hold_sec,
        declare_waist_scan_settle_min_samples,
        declare_waist_scan_segment_timeout_sec,
        declare_waist_scan_center_timeout_sec,
        declare_waist_scan_max_initial_yaw_rad,
        declare_waist_scan_max_return_yaw_rad,
        declare_waist_scan_round_cooldown_sec,
        declare_waist_scan_max_rounds,
        declare_waist_scan_feedback_timeout_sec,
        declare_waist_scan_state_timeout_sec,
        declare_waist_scan_posture_zero_tolerance_rad,
        declare_waist_scan_feedback_wait_sec,
        declare_waist_scan_result_timeout_sec,
        declare_waist_scan_input_priority,
        declare_waist_scan_axis_map_verified,
        declare_waist_scan_step_rad,
        declare_waist_scan_convergence_rad,
        declare_waist_scan_timeout_sec,
        declare_waist_baseline_tolerance_rad,
        declare_grid_min_ground_height,
        declare_grid_max_ground_height,
        declare_grid_max_obstacle_height,
        declare_grid_range_min,
        declare_grid_range_max,
        declare_grid_cell_size,
        declare_grid_max_ground_angle,
        declare_grid_normal_k,
        declare_grid_cluster_radius,
        declare_grid_min_cluster_size,
        declare_grid_map_saver_enabled,
        declare_grid_map_saver_output_path,
        declare_rtabmap_detection_rate,
        declare_rtabmap_localization_detection_rate,
        declare_grid_normals_segmentation_mapping,
        declare_grid_normals_segmentation_localization,
declare_rgbd_kp_max_features,
         declare_rgbd_vis_min_inliers,
         declare_rectify_scale,
         declare_battery_gate_enabled,
        declare_battery_min_percentage,
        declare_battery_gate_topic,
        declare_battery_gate_timeout_sec,
        declare_max_map_count,
        declare_stereo_extrinsic_file,
        OpaqueFunction(function=_configure_console),
        OpaqueFunction(function=_battery_gate),
        OpaqueFunction(function=_map_count_gate),
        OpaqueFunction(function=_validate_mode),
        fast_lio_launch,
        tf_bridge,
        stereo_dmabuf_bridge,
        stereo_sync_node,
        mapping_node,
        grid_map_saver,
        pcd_occupancy_map_provider,
        pcd_handoff_bridge,
        bbs_relocalizer,
        pcd_localizer,
        pcd_localizer_exit,
        waist_scan_helper,
        waist_scan_helper_exit,
    ])
