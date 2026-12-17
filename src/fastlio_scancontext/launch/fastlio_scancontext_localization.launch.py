#!/usr/bin/env python3
"""FAST-LIO2 + Scan Context loop-closure backend (localization mode).

This launch is the drop-in *replacement* localization entry point that swaps
RTAB-Map's continuous scan-to-map localization for a Scan Context + GTSAM pose
graph, while keeping the existing, stable cold-start chain untouched:

* fast_lio frontend (mapping.launch.py)          - unchanged
* fastlio_bbs_relocalizer + fastlio_pcd_localizer - unchanged, publishes /initialpose
* RTAB-Map: pure occupancy-map provider            - no scan, no TF (only /map)
* fastlio_scancontext_backend (NEW)                - sole authority for
    map->camera_init (correction) and map->base_footprint (dead-reckoned)

The legacy fastlio_pcd_handoff_bridge and the RTAB-Map localization instance
are deliberately NOT started here, so the two TF edges have exactly one
publisher each.

Nothing in the existing fastlio_rtabmap.launch.py / its nodes is modified.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')
    scancontext_share = get_package_share_directory('fastlio_scancontext')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_file = LaunchConfiguration('config_file')
    database_path = LaunchConfiguration('database_path')

    pcd_map_path = LaunchConfiguration('pcd_map_path')
    pcd_map_manifest = LaunchConfiguration('pcd_map_manifest')
    pcd_local_map_radius = LaunchConfiguration('pcd_local_map_radius')
    pcd_source_voxel_size = LaunchConfiguration('pcd_source_voxel_size')
    pcd_target_voxel_size = LaunchConfiguration('pcd_target_voxel_size')
    pcd_registration_rate = LaunchConfiguration('pcd_registration_rate')
    pcd_confirmation_frames = LaunchConfiguration('pcd_confirmation_frames')
    pcd_failures_before_bbs = LaunchConfiguration('pcd_failures_before_bbs')
    pcd_expected_yaw_deg = LaunchConfiguration('pcd_expected_yaw_deg')
    pcd_expected_yaw_tolerance_deg = LaunchConfiguration(
        'pcd_expected_yaw_tolerance_deg')
    pcd_allow_unverified_map = LaunchConfiguration('pcd_allow_unverified_map')

    bbs_enabled = LaunchConfiguration('bbs_enabled')
    bbs_min_level_res = LaunchConfiguration('bbs_min_level_res')
    bbs_target_leaf_size = LaunchConfiguration('bbs_target_leaf_size')
    bbs_source_leaf_size = LaunchConfiguration('bbs_source_leaf_size')
    bbs_score_threshold_percentage = LaunchConfiguration(
        'bbs_score_threshold_percentage')
    bbs_timeout_msec = LaunchConfiguration('bbs_timeout_msec')
    bbs_auto_localize_delay_msec = LaunchConfiguration(
        'bbs_auto_localize_delay_msec')
    bbs_scan_release_delay_msec = LaunchConfiguration(
        'bbs_scan_release_delay_msec')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false')
    declare_config_file = DeclareLaunchArgument(
        'config_file', default_value='e1r_lidar_imu.yaml')
    declare_database_path = DeclareLaunchArgument(
        'database_path', default_value='~/.ros/rtabmap.db')

    declare_pcd_map_path = DeclareLaunchArgument('pcd_map_path', default_value='')
    declare_pcd_map_manifest = DeclareLaunchArgument(
        'pcd_map_manifest', default_value='')
    declare_pcd_local_map_radius = DeclareLaunchArgument(
        'pcd_local_map_radius', default_value='10.0')
    declare_pcd_source_voxel_size = DeclareLaunchArgument(
        'pcd_source_voxel_size', default_value='0.2')
    declare_pcd_target_voxel_size = DeclareLaunchArgument(
        'pcd_target_voxel_size', default_value='0.2')
    declare_pcd_registration_rate = DeclareLaunchArgument(
        'pcd_registration_rate', default_value='5.0')
    declare_pcd_confirmation_frames = DeclareLaunchArgument(
        'pcd_confirmation_frames', default_value='3')
    declare_pcd_failures_before_bbs = DeclareLaunchArgument(
        'pcd_failures_before_bbs', default_value='3')
    declare_pcd_expected_yaw_deg = DeclareLaunchArgument(
        'pcd_expected_yaw_deg', default_value='nan')
    declare_pcd_expected_yaw_tolerance_deg = DeclareLaunchArgument(
        'pcd_expected_yaw_tolerance_deg', default_value='15.0')
    declare_pcd_allow_unverified_map = DeclareLaunchArgument(
        'pcd_allow_unverified_map', default_value='false')

    declare_bbs_enabled = DeclareLaunchArgument('bbs_enabled', default_value='true')
    declare_bbs_min_level_res = DeclareLaunchArgument(
        'bbs_min_level_res', default_value='0.2')
    declare_bbs_target_leaf_size = DeclareLaunchArgument(
        'bbs_target_leaf_size', default_value='0.1')
    declare_bbs_source_leaf_size = DeclareLaunchArgument(
        'bbs_source_leaf_size', default_value='0.2')
    declare_bbs_score_threshold_percentage = DeclareLaunchArgument(
        'bbs_score_threshold_percentage', default_value='0.55')
    declare_bbs_timeout_msec = DeclareLaunchArgument(
        'bbs_timeout_msec', default_value='10000')
    declare_bbs_auto_localize_delay_msec = DeclareLaunchArgument(
        'bbs_auto_localize_delay_msec', default_value='2000')
    declare_bbs_scan_release_delay_msec = DeclareLaunchArgument(
        'bbs_scan_release_delay_msec', default_value='500')

    # ---- FAST-LIO frontend (unchanged) ----
    fast_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(fast_lio_share, 'launch', 'mapping.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'config_file': config_file,
            'rviz': 'false',
        }.items(),
    )

    # ---- camera_init -> base_link bridge (unchanged) ----
    localization_tf_bridge = Node(
        package='fast_lio', executable='fastlio_tf_bridge',
        name='fastlio_tf_bridge', output='screen',
        parameters=[{'tf_lookup_timeout_sec': 0.25}],
    )

    # ---- RTAB-Map as a PURE occupancy-map provider (no scan, no TF) ----
    # It loads the mapping DB and republishes /map for Nav2. It does NOT
    # subscribe to any sensor cloud and does NOT publish any TF, so it can never
    # collide with the scan-context backend on map->camera_init.
    rtabmap_params = {
        'use_sim_time': use_sim_time,
        'database_path': database_path,
        'frame_id': 'body_zup',
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_scan_cloud': False,
        'subscribe_odom_info': False,
        'odom_frame_id': 'camera_init',
        'publish_tf': False,
        'approx_sync': False,
        'wait_for_transform': 0.2,
        'qos': 1,
        'Mem/IncrementalMemory': 'False',
        'Mem/InitWMWithAllNodes': 'True',
        'Reg/Strategy': '1',
        'Reg/Force3DoF': 'true',
        'Grid/Sensor': '0',
        'Grid/3D': 'false',
        'Grid/RayTracing': 'true',
        'Grid/NormalsSegmentation': 'true',
        'Grid/CellSize': '0.05',
        'Grid/RangeMin': '0.5',
        'Grid/RangeMax': '6.0',
        'Grid/MinGroundHeight': '-1.35',
        'Grid/MaxGroundHeight': '-0.92',
        'Grid/MaxObstacleHeight': '0.93',
    }
    occupancy_map_provider = Node(
        package='rtabmap_slam', executable='rtabmap',
        namespace='rtabmap_map_provider', name='rtabmap_map_provider',
        output='screen',
        parameters=[rtabmap_params],
        remappings=[('map', '/map')],
        arguments=['--udebug'],
    )

    # ---- 3D-BBS relocalizer (unchanged; output pose only) ----
    bbs_relocalizer = Node(
        package='fastlio_bbs_localization',
        executable='fastlio_bbs_relocalizer',
        name='fastlio_bbs_relocalizer', output='screen',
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

    # ---- PCD cold-start localizer (unchanged; publishes /initialpose) ----
    # pcd_publish_tf is forced false: the scan-context backend is now the sole
    # TF authority. The localizer hands off via /initialpose (consumed by the
    # scan-context backend instead of RTAB-Map).
    pcd_localizer = Node(
        package='fastlio_pcd_localization',
        executable='fastlio_pcd_localizer_node',
        name='fastlio_pcd_localizer', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'pcd_path': pcd_map_path,
            'manifest_path': pcd_map_manifest,
            'database_path': '',
            'allow_unverified_map': ParameterValue(
                pcd_allow_unverified_map, value_type=bool),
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
            'publish_tf': False,
            'pcd_expected_yaw_deg': ParameterValue(
                pcd_expected_yaw_deg, value_type=float),
            'pcd_expected_yaw_tolerance_deg': ParameterValue(
                pcd_expected_yaw_tolerance_deg, value_type=float),
            'tf_lookup_timeout_sec': 0.5,
        }],
    )

    # ---- Scan Context + GTSAM backend (NEW) ----
    scancontext_backend = Node(
        package='fastlio_scancontext',
        executable='fastlio_scancontext_backend',
        name='fastlio_scancontext_backend', output='screen',
        parameters=[os.path.join(scancontext_share, 'config', 'scancontext_backend.yaml')],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_config_file,
        declare_database_path,
        declare_pcd_map_path,
        declare_pcd_map_manifest,
        declare_pcd_local_map_radius,
        declare_pcd_source_voxel_size,
        declare_pcd_target_voxel_size,
        declare_pcd_registration_rate,
        declare_pcd_confirmation_frames,
        declare_pcd_failures_before_bbs,
        declare_pcd_expected_yaw_deg,
        declare_pcd_expected_yaw_tolerance_deg,
        declare_pcd_allow_unverified_map,
        declare_bbs_enabled,
        declare_bbs_min_level_res,
        declare_bbs_target_leaf_size,
        declare_bbs_source_leaf_size,
        declare_bbs_score_threshold_percentage,
        declare_bbs_timeout_msec,
        declare_bbs_auto_localize_delay_msec,
        declare_bbs_scan_release_delay_msec,
        fast_lio_launch,
        localization_tf_bridge,
        occupancy_map_provider,
        bbs_relocalizer,
        pcd_localizer,
        scancontext_backend,
    ])