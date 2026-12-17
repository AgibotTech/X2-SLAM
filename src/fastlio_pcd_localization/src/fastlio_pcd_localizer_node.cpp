#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <filesystem>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "fastlio_pcd_localization/initial_scan_assembler.hpp"
#include "fastlio_pcd_localization/localization_core.hpp"
#include "fastlio_pcd_localization/msg/localization_status.hpp"
#include "fastlio_pcd_localization/pcl_backends.hpp"
#include "fastlio_pcd_localization/waist_scan_protocol.hpp"

namespace fastlio_pcd_localization {
namespace {

Pose poseToEigen(const geometry_msgs::msg::Pose& pose) {
  Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x,
                                pose.orientation.y, pose.orientation.z);
  Pose result = Pose::Identity();
  if (quaternion.norm() > 1e-9) result.linear() = quaternion.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return result;
}

geometry_msgs::msg::Pose eigenToPose(const Pose& transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond quaternion(transform.linear());
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();
  return pose;
}

}  // namespace

class FastlioPcdLocalizer : public rclcpp::Node {
 public:
  FastlioPcdLocalizer()
      : Node("fastlio_pcd_localizer"),
        tf_buffer_(get_clock(), tf2::durationFromSec(30.0)),
        tf_listener_(tf_buffer_),
        bbs_retry_gate_(5.0) {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");
    body_frame_ = declare_parameter<std::string>("body_frame", "body_zup");
    // Primary TF output: this node broadcasts map->base_footprint directly at
    // IMU rate. 2026-08-12: also re-broadcasts map->camera_init (the same ICP
    // correction factor, see publishCameraInitTransform()) so FAST-LIO's own
    // camera_init->{body_zup,body,base_link} tree becomes reachable from map/
    // base_footprint again -- PNC needs a connected tree from base_footprint
    // down to the body_zup-frame point cloud. camera_init has no other TF
    // publisher, so this adds exactly one parent, not two.
    base_footprint_frame_ =
        declare_parameter<std::string>("base_footprint_frame", "base_footprint");
    // E1R's built-in IMU, matching fast_lio's own imu_topic in
    // config/e1r_lidar_imu.yaml. It must be the same IMU FAST-LIO integrates:
    // the anchor stamp and the /Odometry twist used for extrapolation both live
    // on that clock, so the chest IMU would introduce a clock offset even where
    // it is publishing.
    imu_topic_ = declare_parameter<std::string>(
        "imu_topic", "/aima/hal/sensor/lidar_chest_front/imu");
    pcd_path_ = declare_parameter<std::string>("pcd_path", "");
    manifest_path_ = declare_parameter<std::string>("manifest_path", "");
    database_path_ = declare_parameter<std::string>("database_path", "");
    allow_unverified_map_ = declare_parameter<bool>("allow_unverified_map", false);
    // Default true: this TF is the localizer's only consumer-facing output.
    // The launch passes the value explicitly, so this default only applies to
    // ros2 run / the skeleton launch -- kept in step so the two agree.
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    imu_extrapolation_enabled_ =
        declare_parameter<bool>("imu_extrapolation_enabled", false);
    tf_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.1);
    max_scan_age_sec_ = declare_parameter<double>("max_scan_age_sec", 10.0);
    scan_match_tolerance_sec_ = declare_parameter<double>("scan_match_tolerance_sec", 0.02);
    local_map_radius_ = declare_parameter<double>("local_map_xy_radius", 10.0);
    local_map_z_min_ = declare_parameter<double>("local_map_z_min", -3.0);
    local_map_z_max_ = declare_parameter<double>("local_map_z_max", 3.2);
    registration_rate_hz_ = declare_parameter<double>("registration_rate_hz", 2.0);
    bbs_service_ = declare_parameter<std::string>(
        "bbs_localize_service", "/fastlio_bbs_relocalizer/localize");
    StateMachineConfig state_config;
    state_config.confirmation_count = declare_parameter<int>("confirmation_count", 3);
    state_config.failure_count_to_degraded =
        declare_parameter<int>("failure_count_to_degraded", 3);
    state_config.max_fitness = declare_parameter<double>("max_fitness", 0.020);
    state_config.min_inlier_ratio = declare_parameter<double>("min_inlier_ratio", 0.85);
    state_config.max_planar_condition_score =
        declare_parameter<double>("max_planar_condition_score", 60.0);
    state_config.strong_planar_lambda_min =
        declare_parameter<double>("strong_planar_lambda_min", 0.07);
    state_config.hard_planar_lambda_min =
        declare_parameter<double>("hard_planar_lambda_min", 0.02);
    state_config.weak_geometry_lambda_min =
        declare_parameter<double>("weak_geometry_lambda_min", 0.07);
    state_config.max_correction_xy_m =
        declare_parameter<double>("max_correction_xy_m", 0.75);
    state_config.max_correction_yaw_rad =
        declare_parameter<double>("max_correction_yaw_rad", 25.0 * M_PI / 180.0);
    state_config.max_interframe_translation_m =
        declare_parameter<double>("max_interframe_translation_m", 0.3);
    state_config.max_interframe_yaw_rad =
        declare_parameter<double>("max_interframe_yaw_rad", 2.0 * M_PI / 180.0);
    // Mirrored so [PCD_TEMPORAL] can print the budget next to the measurement.
    max_interframe_translation_m_ = state_config.max_interframe_translation_m;
    max_interframe_yaw_rad_ = state_config.max_interframe_yaw_rad;
    state_config.tracking_degraded_max_correction_xy_m =
        declare_parameter<double>("tracking_degraded_max_correction_xy_m", 0.3);
    state_config.tracking_degraded_max_correction_yaw_rad =
        declare_parameter<double>("tracking_degraded_max_correction_yaw_rad",
                                  5.0 * M_PI / 180.0);
    state_machine_ = std::make_unique<LocalizationStateMachine>(state_config);

    TrackingUpdateConfig tracking_config;
    tracking_config.enabled =
        declare_parameter<bool>("tracking_map_correction_enabled", true);
    tracking_config.alpha = declare_parameter<double>("tracking_update_alpha", 0.08);
    tracking_config.deadband_xy_m =
        declare_parameter<double>("tracking_update_deadband_xy_m", 0.02);
    tracking_config.deadband_yaw_rad =
        declare_parameter<double>("tracking_update_deadband_yaw_rad", 0.0087);
    tracking_config.confirm_frames = static_cast<std::uint32_t>(
        declare_parameter<int>("tracking_update_confirm_frames", 1));
    tracking_config.consistency_xy_m =
        declare_parameter<double>("tracking_update_consistency_xy_m", 0.03);
    tracking_config.consistency_yaw_rad =
        declare_parameter<double>("tracking_update_consistency_yaw_rad", 0.01745);
    tracking_config.max_fitness =
        declare_parameter<double>("tracking_update_max_fitness", 0.012);
    tracking_config.min_inlier_ratio =
        declare_parameter<double>("tracking_update_min_inlier_ratio", 0.90);
    tracking_config.min_lambda =
        declare_parameter<double>("tracking_update_min_lambda", 0.02);
    tracking_policy_ =
        std::make_unique<TrackingMapCorrectionPolicy>(tracking_config);

    RegistrationConfig registration_config;
    registration_config.source_voxel_size =
        declare_parameter<double>("source_voxel_size", 0.2);
    registration_config.target_voxel_size =
        declare_parameter<double>("target_voxel_size", 0.2);
    registration_config.normal_radius = declare_parameter<double>("normal_radius", 0.5);
    registration_config.max_correspondence_distance =
        declare_parameter<double>("max_correspondence_distance", 0.5);
    registration_config.maximum_iterations =
        declare_parameter<int>("maximum_iterations", 50);
    registration_config.minimum_correspondences = static_cast<std::size_t>(
        declare_parameter<int>("minimum_correspondences", 30));
    registration_config.rotation_scale_m =
        declare_parameter<double>("planar_rotation_scale_m", 5.0);
    registration_config.min_relative_cost_improvement =
        declare_parameter<double>("min_relative_cost_improvement", 0.0);
    registration_config.cost_plateau_patience =
        declare_parameter<int>("cost_plateau_patience", 2);
    registration_config.crop_source_to_local_map =
        declare_parameter<bool>("crop_source_to_local_map", true);
    // TEMP-ICP-TRACE: default true on purpose. Syncing this code to the robot
    // requires a colcon build either way, and the value is frozen into
    // RegistrationConfig here in the constructor -- so `ros2 param set` on a
    // running node is a silent no-op. Shipping it false would mean burning a
    // robot session to discover the log is empty. Delete with the rest of the
    // probe; do not build launch plumbing around it.
    registration_config.collect_iteration_trace =
        declare_parameter<bool>("icp_iteration_trace", true);
    icp_iteration_trace_ = registration_config.collect_iteration_trace;
    registration_backend_ = std::make_unique<PclRegistrationBackend>(registration_config);

    // Diagnostic-log toggles, disabled by default per 2026-08-12 request. State
    // machine transition logs (tracking degraded / trusted anchor established /
    // BBS candidate confirmed etc.) and BBS-related logs are always kept.
    profile_logging_enabled_ = declare_parameter<bool>("profile_logging_enabled", true);
    temporal_logging_enabled_ = declare_parameter<bool>("temporal_logging_enabled", true);

    InitialAssemblyConfig assembly_config;
    assembly_config.enabled =
        declare_parameter<bool>("pcd_initial_assembly_enabled", true);
    assembly_enabled_ = assembly_config.enabled;
    assembly_config.max_frames = static_cast<std::size_t>(
        declare_parameter<int>("pcd_initial_max_frames", 30));
    assembly_config.timeout_sec =
        declare_parameter<double>("pcd_initial_timeout_sec", 5.0);
    assembly_config.required_yaw_rad =
        declare_parameter<double>("pcd_initial_required_yaw_deg", 90.0) *
        M_PI / 180.0;
    assembly_config.yaw_tolerance_rad =
        declare_parameter<double>("pcd_initial_yaw_tolerance_deg", 5.0) *
        M_PI / 180.0;
    assembly_config.frame_yaw_step_rad =
        declare_parameter<double>("pcd_initial_frame_yaw_step_deg", 10.0) *
        M_PI / 180.0;
    assembly_config.max_translation_m =
        declare_parameter<double>("pcd_initial_max_translation", 0.5);
    assembly_config.voxel_size =
        declare_parameter<double>("pcd_initial_voxel_size", 0.1);
    assembly_config.min_points = static_cast<std::size_t>(
        declare_parameter<int>("pcd_initial_min_points", 1000));
    assembly_config.min_range_m =
        declare_parameter<double>("pcd_initial_min_range", 0.5);
    assembly_config.max_range_m =
        declare_parameter<double>("pcd_initial_max_range", 100.0);
    assembly_config.body_frame = body_frame_;
    initial_assembler_ =
        std::make_unique<InitialScanAssembler>(std::move(assembly_config));
    provisional_timeout_sec_ = std::max(
        30.0, declare_parameter<double>("pcd_provisional_timeout_sec", 30.0));
    bbs_candidate_validation_timeout_sec_ = std::max(
        1.0, declare_parameter<double>("pcd_bbs_candidate_validation_timeout_sec", 30.0));
    // Decimates the IMU-driven broadcast to this rate (0 or less = every IMU
    // message). 100 Hz off a 200 Hz IMU drops every other sample; extrapolation
    // still uses the newest anchor and twist, so the only cost is 10 ms of
    // output quantization. Stays far above the keepalive quiet window
    // (0.8/tf_keepalive_rate_hz_), so the heartbeat remains suppressed.
    tf_publish_rate_hz_ = declare_parameter<double>("tf_publish_rate_hz", 100.0);
    tf_keepalive_rate_hz_ =
        declare_parameter<double>("tf_keepalive_rate_hz", 10.0);
    bbs_retry_cooldown_sec_ =
        declare_parameter<double>("pcd_bbs_retry_cooldown_sec", 5.0);
    bbs_retry_gate_ = BbsRetryGate(bbs_retry_cooldown_sec_);
    min_bbs_hit_rate_ =
        declare_parameter<double>("pcd_min_bbs_hit_rate", 0.55);
    bbs_metric_max_age_sec_ =
        declare_parameter<double>("pcd_bbs_metric_max_age_sec", 2.0);
    // 2026-08-18 expected-yaw gate: the operator supplies the robot's believed
    // heading (map-frame yaw, degrees) at launch. A cold-start BBS candidate
    // whose yaw diverges from this by more than the tolerance is a confident
    // wrong answer -- reject it outright instead of feeding it multi-frame ICP.
    // NaN (the default) disables the gate and auto-accepts the candidate.
    expected_yaw_deg_ =
        declare_parameter<double>("pcd_expected_yaw_deg",
                                  std::numeric_limits<double>::quiet_NaN());
    expected_yaw_tolerance_deg_ =
        declare_parameter<double>("pcd_expected_yaw_tolerance_deg", 15.0);
    tf_diag_enabled_ = declare_parameter<bool>("pcd_tf_diag_enabled", false);

    // 2026-09-10 waist scan: autonomous ±45° waist sweep after BBS candidate passes
    // the expected-yaw gate. C++ side only requests rounds and consumes the
    // correlated String status; all aimdk_msgs/motion control is in
    // waist_scan_helper.py. Disabled by default; set waist_scan_enabled:=true.
    //
    // The old Bool trigger/done pair could not be correlated with a request, so
    // a stale Bool true could be mistaken for this round's success. The gate
    // below accepts only the STRING status carrying the outstanding
    // session/request id; legacy Bool is never used and never authorizes a
    // handoff (see waist_scan_protocol.hpp).
    waist_scan_enabled_ = declare_parameter<bool>("waist_scan_enabled", false);
    const int waist_max_rounds =
        static_cast<int>(declare_parameter<int>("waist_scan_max_rounds", 3));
    const double waist_cooldown_sec =
        declare_parameter<double>("waist_scan_round_cooldown_sec", 5.0);
    waist_scan_result_timeout_sec_ = std::max(
        5.0, declare_parameter<double>("waist_scan_result_timeout_sec", 60.0));
    waist_scan_gate_ = WaistScanGate(
        waist_scan_enabled_, static_cast<unsigned>(std::max(1, waist_max_rounds)),
        std::max(0.0, waist_cooldown_sec));
    // Motion parameters are owned by the Python helper (a Node action in the
    // launch file). The four legacy declarations below are kept only so an old
    // launch/config that sets them does not abort startup; they no longer have
    // any effect in C++.
    (void)declare_parameter<double>("waist_scan_step_rad", 0.03);
    (void)declare_parameter<double>("waist_scan_convergence_rad", 0.02);
    (void)declare_parameter<double>("waist_scan_timeout_sec", 30.0);
    (void)declare_parameter<double>("waist_baseline_tolerance_rad", 0.02);

    MapManagerConfig map_config;
    map_config.fine_voxel_size = declare_parameter<double>("map_fine_voxel_size", 0.1);
    map_config.coarse_voxel_size = declare_parameter<double>("map_coarse_voxel_size", 0.2);
    map_config.query_voxel_size = registration_config.target_voxel_size;
    map_config.grid_cell_size = declare_parameter<double>("map_grid_cell_size", 2.0);
    map_config.minimum_local_points = static_cast<std::size_t>(
        declare_parameter<int>("minimum_local_points", 1000));
    map_config.map_frame = map_frame_;
    map_manager_ = std::make_unique<XyGridMapManager>(map_config);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/pcd_localizer/pose", 10);
    status_pub_ = create_publisher<msg::LocalizationStatus>("/pcd_localizer/status", 10);
    fitness_pub_ = create_publisher<std_msgs::msg::Float32>("/pcd_localizer/fitness", 10);
    inlier_pub_ = create_publisher<std_msgs::msg::Float32>("/pcd_localizer/inlier_ratio", 10);
    local_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/pcd_localizer/local_map", rclcpp::QoS(1).transient_local());
    request_bbs_pub_ = create_publisher<std_msgs::msg::Bool>(
        "/pcd_localizer/request_bbs", 10);
    // Phase-1 handoff target: RTAB-Map's CoreWrapper subscribes to
    // initialpose with TRANSIENT_LOCAL durability (confirmed 2026-08-12 via
    // an EDP "INCOMPATIBLE QOS ... offer VOLATILE" warning on the real
    // robot -- a plain volatile QoS(1) publisher here connects to nothing
    // and RTAB-Map never sees a single message). transient_local() also
    // still matches a plain-volatile subscriber (the handoff bridge), since
    // a writer offering the stronger durability satisfies a reader asking
    // for the weaker one.
    initialpose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", rclcpp::QoS(1).transient_local());
    // Terminal waist failures are handled by the abort watcher started at the
    // end of this constructor, outside the executor callback.
    // C++ side only gates handoff; it never commands motion. Created even when
    // disabled so the topics exist for introspection; beginRound* gates all
    // traffic. The helper is STARTED/STOPPED by the launch file lifecycle.
    waist_scan_request_pub_ = create_publisher<std_msgs::msg::String>(
        "/pcd_localizer/waist_scan_request", 10);
    waist_scan_status_sub_ = create_subscription<std_msgs::msg::String>(
        "/pcd_localizer/waist_scan_status", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          const auto status = parseWaistStatus(msg->data);
          if (!status) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "ignoring malformed waist scan status: '%.80s'",
                                 msg->data.c_str());
            return;
          }
          const bool relevant =
              waist_scan_gate_.onStatus(*status, monotonicSeconds());
          if (!relevant) {
            RCLCPP_DEBUG(get_logger(),
                         "ignoring waist status for other request "
                         "(session=%lu request=%lu phase=%s)",
                         static_cast<unsigned long>(status->session),
                         static_cast<unsigned long>(status->request),
                         waistPhaseName(status->phase));
            return;
          }
          if (status->phase == WaistPhase::kCentered && status->ok) {
            RCLCPP_INFO(get_logger(),
                        "[WAIST_SCAN] round %u confirmed centered "
                        "(session=%lu request=%lu)",
                        status->round,
                        static_cast<unsigned long>(status->session),
                        static_cast<unsigned long>(status->request));
          } else if (status->phase == WaistPhase::kFailed ||
                     status->phase == WaistPhase::kExhausted) {
            RCLCPP_ERROR(get_logger(),
                         "[WAIST_SCAN] helper reported %s (%s); handoff is "
                         "blocked and no retry will be issued",
                         waistPhaseName(status->phase),
                         status->reason.c_str());
            abortHandoffAfterWaistFailure();
          } else if (status->phase == WaistPhase::kStopped) {
            // The helper already returned/stopped on its own; nothing to kill.
            RCLCPP_WARN(get_logger(),
                        "[WAIST_SCAN] helper stopped (%s)",
                        status->reason.c_str());
          }
        });
    bbs_client_ = create_client<std_srvs::srv::Trigger>(bbs_service_);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      // Sole authority for map->base_footprint. The primary broadcast path is
      // onImu() (IMU rate, dead-reckoned off the trusted anchor); this loop is
      // only a fallback that keeps the edge alive if the IMU stream itself
      // pauses. Both use the same tf_broadcaster_ and the same trusted anchor,
      // so there is still exactly one TF authority for this edge.
      // Runs on a plain std::thread (not an rclcpp timer/executor thread):
      // MultiThreadedExecutor was tried here to keep this heartbeat from
      // being starved by onScan's ICP work, but on this robot it left the
      // node's DDS participant without any bound UDP sockets (verified via
      // `ss`/`ros2 node list` — reproducible even with only 2 executor
      // threads, and absent once reverted to rclcpp::spin). A detached
      // std::thread gets the same "never blocked by onScan" property
      // without touching the executor at all.
      const auto period = std::chrono::duration<double>(
          tf_keepalive_rate_hz_ > 0.0 ? 1.0 / tf_keepalive_rate_hz_ : 0.1);
      tf_keepalive_thread_ = std::thread([this, period]() {
        while (!tf_keepalive_stop_.load(std::memory_order_relaxed)) {
          publishTfKeepAlive();
          std::this_thread::sleep_for(
              std::chrono::duration_cast<std::chrono::nanoseconds>(period));
        }
      });
    }

    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered_body_zup", rclcpp::SensorDataQoS(),
        std::bind(&FastlioPcdLocalizer::onScan, this, std::placeholders::_1));
    // IMU drives the map->base_footprint broadcast: the anchor only refreshes at
    // registration_rate_hz_ (~2 Hz), so between ICP results the pose is
    // dead-reckoned from angular_velocity.z and the latest /Odometry twist.
    // onScan runs a synchronous ICP that saturates the node's default executor:
    // measured on this robot, IMU callbacks ran at the full 200 Hz while the
    // node was idle and collapsed to ~0.5 Hz the moment registration started
    // (imu_seen went from +400 to +1 per 2 s in [TF_DIAG]). Both the IMU and the
    // /Odometry twist feed the map->base_footprint dead reckoning, so they get
    // their own MutuallyExclusive group driven by a dedicated
    // SingleThreadedExecutor on its own thread. Deliberately NOT a
    // MultiThreadedExecutor for the whole node: that was tried here and left
    // this participant with no bound UDP sockets (see tf_keepalive_thread_).
    fast_path_group_ = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive,
        /*automatically_add_to_executor_with_node=*/false);
    rclcpp::SubscriptionOptions fast_path_options;
    fast_path_options.callback_group = fast_path_group_;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FastlioPcdLocalizer::onImu, this, std::placeholders::_1),
        fast_path_options);
    // Only the twist is consumed here (body-frame linear velocity for the
    // extrapolation above); the FAST-LIO pose in this message is deliberately
    // ignored — the trusted anchor comes from ICP against the PCD map.
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr message) {
          std::lock_guard<std::mutex> lock(anchor_mutex_);
          last_twist_ = message->twist.twist;
        },
        fast_path_options);
    bbs_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/fastlio_bbs_relocalizer/global_pose", 10,
        std::bind(&FastlioPcdLocalizer::onBbsCandidate, this, std::placeholders::_1));
    bbs_score_sub_ = create_subscription<std_msgs::msg::Int32>(
        "/fastlio_bbs_relocalizer/score", 10,
        [this](const std_msgs::msg::Int32::SharedPtr value) {
          bbs_score_ = value->data;
          bbs_metric_received_sec_ = now().seconds();
        });
    bbs_hit_rate_sub_ = create_subscription<std_msgs::msg::Float32>(
        "/fastlio_bbs_relocalizer/score_percentage", 10,
        [this](const std_msgs::msg::Float32::SharedPtr value) {
          bbs_hit_rate_ = value->data;
          bbs_metric_received_sec_ = now().seconds();
        });

    if (manifest_path_.empty() && !pcd_path_.empty()) {
      manifest_path_ = std::filesystem::path(pcd_path_).parent_path() / "map_manifest.yaml";
    }
    const MapLoadStatus map_status = map_manager_->load(
        pcd_path_, manifest_path_, database_path_, allow_unverified_map_);
    database_file_hash_changed_ = map_status.database_file_hash_changed;
    if (map_status.loaded) {
      state_machine_->mapLoaded(map_status.verified, map_status.detail);
      RCLCPP_INFO(get_logger(), "Loaded PCD map (%zu raw points, %s)",
                  map_manager_->pointCount(), map_status.detail.c_str());
      if (!map_status.verified) {
        RCLCPP_WARN(get_logger(), "PCD manifest audit warning: %s",
                    map_status.detail.c_str());
      }
    } else {
      state_machine_->rejectInput(RejectionReason::MAP_NOT_LOADED,
                                  map_status.detail);
      RCLCPP_ERROR(get_logger(), "PCD map runtime checks rejected the map: %s",
                   map_status.detail.c_str());
    }
    publishStatus(now());
    // BUILD_TAG is a string literal on purpose: it is the only thing that shows
    // up in `strings <binary>`, so it is the one reliable way to tell a freshly
    // built node from a stale one before spending a robot session on it.
    // Comments and identifiers do not survive compilation; bump this on every
    // behavioural change to the TF output path.
    RCLCPP_INFO(get_logger(),
                "PCD localizer started (constrained SE(2) point-to-plane, "
                "single-hop TF %s->%s, publish_tf=%s, tf_output=%s, "
                "BUILD_TAG=%s)",
                map_frame_.c_str(), base_footprint_frame_.c_str(),
                publish_tf_ ? "true" : "false",
                "sample_driven_10hz", kBuildTag);
    // Started last on purpose: this executor can dispatch onImu the instant it
    // spins, so every member those callbacks touch must already be constructed.
    fast_path_executor_ =
        std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    fast_path_executor_->add_callback_group(fast_path_group_,
                                           get_node_base_interface());
    fast_path_thread_ = std::thread([this]() { fast_path_executor_->spin(); });
    if (waist_scan_enabled_) {
      // Terminal waist failures must stop the process, but rclcpp::shutdown()
      // is not called from inside an executor callback: this watcher does it
      // once the abort flag is set, then the executor unwinds normally and
      // main() returns a non-zero exit for launch.
      abort_watcher_thread_ = std::thread([this]() {
        while (!abort_watcher_stop_.load(std::memory_order_relaxed)) {
          if (localization_aborted_.load(std::memory_order_relaxed)) {
            RCLCPP_FATAL(get_logger(),
                         "stopping the localization chain after a terminal "
                         "waist-scan failure");
            rclcpp::shutdown();
            return;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      });
    }
  }

  ~FastlioPcdLocalizer() override {
    tf_keepalive_stop_.store(true, std::memory_order_relaxed);
    abort_watcher_stop_.store(true, std::memory_order_relaxed);
    if (abort_watcher_thread_.joinable()) abort_watcher_thread_.join();
    if (tf_keepalive_thread_.joinable()) tf_keepalive_thread_.join();
    if (fast_path_executor_) fast_path_executor_->cancel();
    if (fast_path_thread_.joinable()) fast_path_thread_.join();
  }

  // Read once by main() after spin returns to turn a terminal waist-scan
  // failure into a non-zero process exit (launch then stops the chain).
  bool waistFailureExit() const {
    return localization_aborted_.load(std::memory_order_relaxed);
  }

 private:
  static double monotonicSeconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  static double stampSeconds(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  }

  void onScan(const sensor_msgs::msg::PointCloud2::SharedPtr scan) {
    // Phase 1: RTAB-Map owns continuous tracking after handoff; stay dormant.
    if (handed_off_.load(std::memory_order_relaxed)) return;
    // A terminal waist-scan failure stops the whole localization pipeline: no
    // further ICP, initialpose, or BBS retry from this node.
    if (localization_aborted_.load(std::memory_order_relaxed)) return;
    scans_.push_back(scan);
    while (scans_.size() > 300) scans_.pop_front();
    latest_scan_id_ = static_cast<std::uint64_t>(stampNanoseconds(scan->header.stamp));
    // Fail closed if the helper never answers this round (monotonic clock).
    // Checked before any TF/registration work so a missing helper cannot also
    // stall the watchdog behind repeated TF failures.
    if (checkWaistResultTimeout()) return;
    if (state_machine_->status().state == State::WAITING_FOR_MAP) {
      publishStatus(scan->header.stamp);
      return;
    }
    if (scan->header.frame_id != body_frame_) {
      reject(RejectionReason::REGISTRATION_REJECTED,
             "source cloud frame is not " + body_frame_, scan->header.stamp);
      return;
    }

    Pose camera_to_body;
    try {
      camera_to_body = lookupCameraToBody(scan->header.stamp);
    } catch (const tf2::TransformException& error) {
      waitOrReject(RejectionReason::TF_MISSING, error.what(), scan->header.stamp);
      return;
    } catch (const std::runtime_error& error) {
      waitOrReject(RejectionReason::STAMP_EXPIRED, error.what(), scan->header.stamp);
      return;
    }
    // 2026-08-18: handoff only after the robot has settled. The body_zup yaw
    // drifts while rotating fast; handoffToRtabmap() re-looks it up, so we wait
    // for the yaw rate to stay under the threshold for a few consecutive scans.
    if (handoff_waiting_for_settle_ && handoff_settle_map_to_camera_init_) {
      const double now_sec = stampSeconds(scan->header.stamp);
      // P1-7: never let the settle gate hold the handoff forever -- but with
      // waist scanning enabled a timeout is a FAILURE, not permission to hand
      // off. An unconfirmed (or failed) waist return must produce no
      // initialpose and no retry. A correlated round that is still legitimately
      // in flight is allowed to run to its own bounded result timeout; the
      // per-scan yaw-rate sampling below continues, but waistAtBaseline()
      // cannot pass until the helper confirms this round.
      if (now_sec - handoff_settle_start_stamp_ > kHandoffSettleTimeoutSec) {
        if (waist_scan_enabled_ && waist_scan_gate_.armed() &&
            !waist_scan_gate_.failed()) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "[WAIST_SCAN] settle gate held open while round %u is "
              "outstanding (bounded by waist_scan_result_timeout_sec=%.1f s)",
              waist_scan_gate_.round(), waist_scan_result_timeout_sec_);
        } else {
          const WaistScanGate::Decision decision =
              waist_scan_gate_.onSettleTimeout();
          if (!decision.handoff_allowed) {
            RCLCPP_ERROR(get_logger(),
                         "[WAIST_SCAN] settle timeout (%.1f s) with %s; "
                         "refusing handoff to RTAB-Map (no initialpose, no "
                         "retry)",
                         kHandoffSettleTimeoutSec, decision.detail.c_str());
            handoff_waiting_for_settle_ = false;
            handoff_settle_map_to_camera_init_.reset();
            abortHandoffAfterWaistFailure();
            return;
          }
          RCLCPP_WARN(get_logger(),
                      "settle timeout (%.1f s) elapsed; handing off to "
                      "RTAB-Map despite the yaw rate never staying below "
                      "%.1f deg/s",
                      kHandoffSettleTimeoutSec,
                      kHandoffSettleMaxYawRate * 180.0 / M_PI);
          handoff_waiting_for_settle_ = false;
          handoffToRtabmap(*handoff_settle_map_to_camera_init_, camera_to_body,
                           scan->header.stamp,
                           /*confirm_yaw_rate_rad_s=*/kHandoffSettleMaxYawRate);
          handoff_settle_map_to_camera_init_.reset();
          return;
        }
      }
      const double yaw = yawOf(camera_to_body);
      const double dt = now_sec - handoff_settle_last_stamp_;
      if (dt > 0.0) {
        const double yaw_rate =
            std::abs(normalizedAngle(yaw - handoff_settle_last_yaw_)) / dt;
        handoff_settle_last_yaw_ = yaw;
        handoff_settle_last_stamp_ = now_sec;
        if (yaw_rate < kHandoffSettleMaxYawRate &&
            handoff_settle_last_delta_xy_ < kHandoffSettleMaxResidualM &&
            waistAtBaseline()) {
          if (++handoff_settle_stable_ >= kHandoffSettleMinFrames) {
            handoff_waiting_for_settle_ = false;
            handoffToRtabmap(*handoff_settle_map_to_camera_init_,
                             camera_to_body, scan->header.stamp, yaw_rate);
            handoff_settle_map_to_camera_init_.reset();
            return;
          }
        } else {
          handoff_settle_stable_ = 0;
        }
      }
    }
    state_machine_->scanSeen();
    const State state = state_machine_->status().state;
    // A BBS candidate is being validated against an already-trusted anchor.
    // This runs in parallel with, and never blocks, the regular TRACKING
    // pipeline below: on success it promotes trusted_map_to_camera_init_; on
    // failure or timeout it is dropped and TRACKING/the anchor are untouched.
    if (state_machine_->status().validating_candidate &&
        bbs_candidate_map_to_camera_init_) {
      if (bbs_candidate_started_sec_ &&
          stampSeconds(scan->header.stamp) - *bbs_candidate_started_sec_ >
              bbs_candidate_validation_timeout_sec_) {
        state_machine_->candidateValidationTimedOut(
            "candidate did not reach confirmation before timeout");
        bbs_candidate_map_to_camera_init_.reset();
        bbs_candidate_started_sec_.reset();
        publishStatus(scan->header.stamp);
      } else if (!last_candidate_registration_stamp_ ||
                stampSeconds(scan->header.stamp) - *last_candidate_registration_stamp_ >=
                    1.0 / std::max(0.1, registration_rate_hz_ > 0.0 ? registration_rate_hz_ : 2.0)) {
        last_candidate_registration_stamp_ = stampSeconds(scan->header.stamp);
        refineBbsCandidate(
            *scan, predictMapToBody(*bbs_candidate_map_to_camera_init_, camera_to_body),
            camera_to_body,
            static_cast<std::uint64_t>(stampNanoseconds(scan->header.stamp)));
      }
    }
    if (state == State::DEGRADED) {
      abortTrackingAnchor();
      // No TF published here: onImu() keeps broadcasting the last trusted
      // map->base_footprint anchor, which is exactly the "freeze the last good
      // pose" behaviour the previous per-scan publish provided.
      publishStatus(scan->header.stamp);
      requestBbsIfDegraded();
      return;
    }
    const bool initializing =
        state == State::PROVISIONAL || state == State::LOCAL_REFINING;
    const auto& correction =
        initializing ? provisional_map_to_camera_init_ : trusted_map_to_camera_init_;
    if (initializing && provisional_progress_stamp_ &&
        stampSeconds(scan->header.stamp) - *provisional_progress_stamp_ >
            provisional_timeout_sec_) {
      state_machine_->provisionalTimedOut(
          "provisional candidate did not reach three independent confirmations");
      provisional_map_to_camera_init_.reset();
      abortTrackingAnchor();
      resetInitialAssembly("provisional timeout");
      publishStatus(scan->header.stamp);
      requestBbsIfDegraded();
      return;
    }
    if ((initializing || state == State::TRACKING) && correction) {
      if (registration_rate_hz_ > 0.0 && last_registration_stamp_ &&
          stampSeconds(scan->header.stamp) - *last_registration_stamp_ <
              1.0 / registration_rate_hz_) {
        return;
      }
      last_registration_stamp_ = stampSeconds(scan->header.stamp);
      sensor_msgs::msg::PointCloud2 source = *scan;
      if (initializing && assembly_enabled_ && !trusted_map_to_camera_init_) {
        const double yaw_before = initial_assembler_->status().yaw_coverage_rad;
        const AssemblyAddResult add_result = initial_assembler_->add(
            *scan, camera_to_body, stampNanoseconds(scan->header.stamp));
        if (add_result == AssemblyAddResult::TF_MISSING ||
            add_result == AssemblyAddResult::STAMP_MISMATCH ||
            add_result == AssemblyAddResult::INVALID_FRAME) {
          state_machine_->holdProvisional(
              add_result == AssemblyAddResult::TF_MISSING
                  ? RejectionReason::TF_MISSING
                  : RejectionReason::STAMP_EXPIRED,
              initial_assembler_->status().detail);
          publishStatus(scan->header.stamp);
          return;
        }
        if (add_result == AssemblyAddResult::INSUFFICIENT_POINTS) {
          state_machine_->holdProvisional(
              RejectionReason::INSUFFICIENT_POINTS,
              initial_assembler_->status().detail);
          publishStatus(scan->header.stamp);
          return;
        }
        if (add_result == AssemblyAddResult::REBUILT_EXCESSIVE_TRANSLATION) {
          state_machine_->holdProvisional(
              RejectionReason::EXCESSIVE_TRANSLATION,
              "initial assembly window rebuilt after translation exceeded limit");
          publishStatus(scan->header.stamp);
          return;
        }
        const bool waiting_after_degeneracy =
            state_machine_->status().state == State::PROVISIONAL &&
            state_machine_->status().waiting_for_new_view;
        if (add_result == AssemblyAddResult::SKIPPED_DUPLICATE_YAW) {
          state_machine_->waitForYawCoverage(
              "waiting for a new yaw view; repeated orientation was skipped");
          publishStatus(scan->header.stamp);
          return;
        }
        if (initial_assembler_->status().yaw_coverage_rad > yaw_before) {
          provisional_progress_stamp_ = stampSeconds(scan->header.stamp);
        }
        if (add_result != AssemblyAddResult::SKIPPED_DUPLICATE_YAW) {
          sensor_msgs::msg::PointCloud2 assembled =
              initial_assembler_->assembleLatest(
                  camera_to_body, stampNanoseconds(scan->header.stamp));
          if (waiting_after_degeneracy && !initial_assembler_->status().ready) {
            state_machine_->waitForYawCoverage(
                "waiting for configured yaw coverage and assembled point count");
            publishStatus(scan->header.stamp);
            return;
          }
          if (initial_assembler_->status().accumulated_frames > 1) {
            source = std::move(assembled);
          }
        }
      }
      const std::uint64_t source_id =
          initializing && assembly_enabled_ &&
                  initial_assembler_->status().accumulated_frames > 1
              ? initial_assembler_->status().window_revision
              : static_cast<std::uint64_t>(stampNanoseconds(source.header.stamp));
      refine(source, predictMapToBody(*correction, camera_to_body), camera_to_body,
             source_id);
      return;
    }
    publishStatus(scan->header.stamp);
  }

  void onBbsCandidate(const geometry_msgs::msg::PoseStamped::SharedPtr candidate) {
    // Phase 1: RTAB-Map owns continuous tracking after handoff; stay dormant.
    if (handed_off_.load(std::memory_order_relaxed)) return;
    if (localization_aborted_.load(std::memory_order_relaxed)) return;
    if (state_machine_->status().state == State::WAITING_FOR_MAP) {
      publishStatus(candidate->header.stamp);
      return;
    }
    const bool has_trusted = state_machine_->status().has_trusted_correction;
    // With a trusted anchor already established, a candidate that fails any
    // of these early checks is simply not usable yet -- drop it silently
    // rather than counting it as a TRACKING failure (a bad/late BBS
    // candidate says nothing about whether the current anchor is correct).
    if (candidate->header.frame_id != map_frame_) {
      if (has_trusted) return;
      reject(RejectionReason::REGISTRATION_REJECTED,
             "BBS candidate frame is not map", candidate->header.stamp);
      return;
    }
    if (bbs_hit_rate_ && bbs_metric_received_sec_ &&
        now().seconds() - *bbs_metric_received_sec_ <= bbs_metric_max_age_sec_ &&
        *bbs_hit_rate_ < min_bbs_hit_rate_) {
      if (has_trusted) return;
      reject(RejectionReason::BBS_CANDIDATE_REJECTED,
             "BBS candidate hit rate is below configured threshold",
             candidate->header.stamp);
      return;
    }
    auto scan = findScan(candidate->header.stamp);
    {
      // 2026-08-18 diagnostic: surface why a BBS candidate is silently dropped
      // (findScan miss = the sampled scan aged out of scans_). cand_stamp must
      // fall inside [oldest, newest] for a hit; if it is older than oldest the
      // buffer window (300 frames) was still too short for the ~10s BBS latency.
      const double cand_sec = stampSeconds(candidate->header.stamp);
      const double oldest =
          scans_.empty() ? -1.0 : stampSeconds(scans_.front()->header.stamp);
      const double newest =
          scans_.empty() ? -1.0 : stampSeconds(scans_.back()->header.stamp);
      RCLCPP_WARN(get_logger(),
                  "[PCD_FINDSCAN] cand=%.6fs hit=%d scans=%zu "
                  "oldest=%.6fs newest=%.6fs tol=%.3fs",
                  cand_sec, scan ? 1 : 0, scans_.size(), oldest, newest,
                  scan_match_tolerance_sec_);
    }
    if (!scan) {
      if (has_trusted) return;
      reject(RejectionReason::SCAN_NOT_RECEIVED,
             "no source scan matching BBS timestamp", candidate->header.stamp);
      return;
    }
    const auto candidate_stamp_ns = stampNanoseconds(candidate->header.stamp);
    if (last_bbs_candidate_stale_stamp_ns_ &&
        candidate_stamp_ns <= *last_bbs_candidate_stale_stamp_ns_) {
      // The same (or an older) candidate stamp already failed a TF lookup
      // because it fell outside the TF history: never retry it, only fresh
      // stamps are worth another attempt. Prevents an infinite loop of
      // "Lookup would require extrapolation into the past" on a fixed stamp.
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
                            "dropping repeated BBS candidate at a stamp already "
                            "outside TF history");
      return;
    }
    Pose camera_to_body;
    try {
      camera_to_body = lookupCameraToBody(scan->header.stamp);
    } catch (const tf2::TransformException& error) {
      last_bbs_candidate_stale_stamp_ns_ = candidate_stamp_ns;
      if (has_trusted) return;
      reject(RejectionReason::TF_MISSING, error.what(), scan->header.stamp);
      return;
    } catch (const std::runtime_error& error) {
      last_bbs_candidate_stale_stamp_ns_ = candidate_stamp_ns;
      if (has_trusted) return;
      reject(RejectionReason::STAMP_EXPIRED, error.what(), scan->header.stamp);
      return;
    }
    last_bbs_candidate_stale_stamp_ns_.reset();

    if (has_trusted) {
      // Background validation only: never touch trusted_map_to_camera_init_,
      // provisional_map_to_camera_init_, tracking_anchor_established_, or
      // TRACKING/TF here. state_machine_->bbsCandidateReceived() records that
      // a candidate is being validated without changing state_.
      state_machine_->bbsCandidateReceived();
      const Pose bbs_map_to_body = poseToEigen(candidate->pose);
      bbs_candidate_map_to_camera_init_ =
          measureMapToCameraInit(bbs_map_to_body, camera_to_body);
      bbs_candidate_latest_correction_.reset();
      bbs_candidate_started_sec_ = stampSeconds(scan->header.stamp);
      last_candidate_registration_stamp_ = stampSeconds(scan->header.stamp);
      bbs_request_in_flight_ = false;
      refineBbsCandidate(*scan, bbs_map_to_body, camera_to_body,
                        static_cast<std::uint64_t>(stampNanoseconds(scan->header.stamp)));
      return;
    }

    // 2026-08-18: replace the old human yes/no gate with an expected-yaw gate.
    // The operator supplies the robot's believed heading at launch
    // (pcd_expected_yaw_deg, degrees); 3D-BBS yaw is unreliable in symmetric
    // scenes, so a candidate whose yaw diverges from that heading by more than
    // pcd_expected_yaw_tolerance_deg is a confident wrong answer and is rejected
    // outright. The assembly window is intentionally NOT cleared here (same
    // rationale as the old code): its contents are odometry-relative and stay
    // valid for the next candidate.
    const Pose bbs_map_to_body = poseToEigen(candidate->pose);
    const double bbs_yaw_deg = yawOf(bbs_map_to_body) * 180.0 / M_PI;
    RCLCPP_WARN(get_logger(),
                "[PCD_BBS_CANDIDATE] x=%.2f y=%.2f yaw=%.1fdeg score=%s hit=%.1f%%",
                bbs_map_to_body.translation().x(),
                bbs_map_to_body.translation().y(), bbs_yaw_deg,
                bbs_score_ ? std::to_string(*bbs_score_).c_str() : "?",
                bbs_hit_rate_ ? *bbs_hit_rate_ * 100.0 : -1.0);
    bbs_request_in_flight_ = false;
    if (std::isfinite(expected_yaw_deg_)) {
      const double diff_deg =
          std::abs(normalizedAngle(yawOf(bbs_map_to_body) -
                                   expected_yaw_deg_ * M_PI / 180.0)) *
          180.0 / M_PI;
      if (diff_deg > expected_yaw_tolerance_deg_) {
        state_machine_->rejectInput(RejectionReason::BBS_CANDIDATE_REJECTED,
                                    "BBS yaw diverges from expected yaw");
        RCLCPP_WARN(get_logger(),
                    "[PCD_BBS_CANDIDATE] yaw=%.1fdeg diverges from expected "
                    "%.1fdeg by %.1fdeg (> %.1fdeg); candidate rejected, "
                    "restart the task",
                    bbs_yaw_deg, expected_yaw_deg_, diff_deg,
                    expected_yaw_tolerance_deg_);
        return;
      }
      RCLCPP_WARN(get_logger(),
                  "[PCD_BBS_CANDIDATE] yaw=%.1fdeg within %.1fdeg of expected "
                  "%.1fdeg; accepting into multi-frame ICP",
                  bbs_yaw_deg, expected_yaw_tolerance_deg_, expected_yaw_deg_);
    } else {
      RCLCPP_WARN(get_logger(),
                  "pcd_expected_yaw_deg not set; accepting BBS candidate "
                  "without the expected-yaw gate");
    }
    acceptBbsCandidate(bbs_map_to_body, camera_to_body, *scan,
                       stampNanoseconds(scan->header.stamp));
  }

  // Cold-start accept: equivalent to the old "yes" answer. Takes over the
  // provisional candidate and runs the first (multi-view) ICP refinement.
  void acceptBbsCandidate(const Pose& bbs_map_to_body, const Pose& camera_to_body,
                          const sensor_msgs::msg::PointCloud2& scan,
                          std::uint64_t stamp_ns) {
    state_machine_->bbsCandidateReceived();
    abortTrackingAnchor();
    bbs_map_to_body_ = bbs_map_to_body;
    bbs_camera_init_to_body_ = camera_to_body;
    bbs_stamp_ns_ = stamp_ns;
    provisional_started_stamp_ = stampSeconds(scan.header.stamp);
    provisional_progress_stamp_ = provisional_started_stamp_;
    provisional_map_to_camera_init_ =
        measureMapToCameraInit(bbs_map_to_body, camera_to_body);

    // Cold-start lineage: an outstanding round keeps its globally unique
    // session/request id, so a late status can only ever match that round. A
    // new candidate therefore coalesces with it rather than resetting the
    // budget (a stream of candidates must not loop the scan forever).
    sensor_msgs::msg::PointCloud2 candidate_source = scan;
    std::uint64_t candidate_source_id = stamp_ns;
    if (assembly_enabled_) {
      initial_assembler_->add(scan, camera_to_body, stamp_ns);
      // Refine against the assembled multi-view cloud whenever the window has
      // more than the one scan that arrived with this candidate.
      if (initial_assembler_->status().accumulated_frames > 1) {
        candidate_source =
            initial_assembler_->assembleLatest(camera_to_body, stamp_ns);
        candidate_source_id = initial_assembler_->status().window_revision;
      }
    }
    bbs_request_in_flight_ = false;
    last_registration_stamp_ = stampSeconds(scan.header.stamp);
    refine(candidate_source, bbs_map_to_body, camera_to_body, candidate_source_id);

    // 2026-09-10: request the correlated waist-scan round from the helper. The
    // settle path above will not hand off until the helper confirms this exact
    // session/request as CENTERED.
    if (waist_scan_enabled_) {
      requestWaistRound();
    }
  }


  sensor_msgs::msg::PointCloud2::SharedPtr findScan(
      const builtin_interfaces::msg::Time& stamp) {
    sensor_msgs::msg::PointCloud2::SharedPtr best;
    double best_delta = scan_match_tolerance_sec_;
    for (const auto& scan : scans_) {
      const double delta = std::abs(stampSeconds(scan->header.stamp) -
                                    stampSeconds(stamp));
      if (delta <= best_delta) {
        best = scan;
        best_delta = delta;
      }
    }
    return best;
  }

  Pose lookupCameraToBody(const builtin_interfaces::msg::Time& stamp) {
    if (max_scan_age_sec_ > 0.0 &&
        (now() - rclcpp::Time(stamp)).seconds() > max_scan_age_sec_) {
      throw std::runtime_error("scan timestamp is older than configured TF history");
    }
    const auto transform = tf_buffer_.lookupTransform(
        odom_frame_, body_frame_, stamp, tf2::durationFromSec(tf_timeout_sec_));
    return tf2::transformToEigen(transform.transform);
  }

  // Rolling per-stage breakdown of refine(), printed on the same cadence and in
  // the same spirit as fast_lio's own [FASTLIO_PROFILE]. Everything here is
  // observation only; no control flow reads it. Runs on the executor thread that
  // already owns refine(), so plain doubles are fine (no atomics needed).
  void accumulateRefineProfile(double query_ms, double copy_ms, double publish_ms,
                               double align_ms, double total_ms,
                               const RegistrationResult& result) {
    auto& p = refine_profile_;
    p.query_ms += query_ms;
    p.copy_ms += copy_ms;
    p.publish_ms += publish_ms;
    p.align_ms += align_ms;
    p.source_prep_ms += result.source_prep_ms;
    p.target_prep_ms += result.target_prep_ms;
    p.normals_ms += result.normals_ms;
    p.kdtree_ms += result.kdtree_ms;
    p.icp_ms += result.icp_ms;
    p.total_ms += total_ms;
    p.max_total_ms = std::max(p.max_total_ms, total_ms);
    p.source_points += result.source_points;
    p.target_points += result.target_points;
    p.iterations += result.iterations_run;
    ++p.samples;
    // refine() is skipped entirely while DEGRADED (see the state gate in
    // onScan), so a pure sample-count trigger can sit unflushed for a minute
    // when the node is stuck failing and only gets one align per BBS candidate.
    // Flush on whichever comes first: enough samples, or a time budget.
    const double current_sec = now().seconds();
    if (p.first_sample_sec <= 0.0) p.first_sample_sec = current_sec;
    const bool enough_samples = p.samples >= kRefineProfileSamples;
    const bool waited_long_enough =
        current_sec - p.first_sample_sec >= kRefineProfileMaxWaitSec;
    if (!enough_samples && !waited_long_enough) return;
    const double n = static_cast<double>(p.samples);
    if (profile_logging_enabled_) {
      RCLCPP_INFO(
          get_logger(),
          "[PCD_PROFILE] n=%u total_ms(avg/max)=%.1f/%.1f | query=%.1f copy=%.1f "
          "publish=%.1f align=%.1f | src_prep=%.1f tgt_prep=%.1f normals=%.1f "
          "kdtree=%.1f icp=%.1f | pts(src/tgt)=%.0f/%.0f iters=%.1f",
          p.samples, p.total_ms / n, p.max_total_ms, p.query_ms / n, p.copy_ms / n,
          p.publish_ms / n, p.align_ms / n, p.source_prep_ms / n,
          p.target_prep_ms / n, p.normals_ms / n, p.kdtree_ms / n, p.icp_ms / n,
          static_cast<double>(p.source_points) / n,
          static_cast<double>(p.target_points) / n,
          static_cast<double>(p.iterations) / n);
    }
    p = RefineProfile{};
  }

  // PERMANENT (see IcpExitReason in interfaces.hpp). Kept when the
  // TEMP-ICP-TRACE probe below is deleted: it is the only thing that
  // distinguishes a settled solver from one that ran out of iterations.
  static const char* icpExitReasonName(IcpExitReason reason) {
    switch (reason) {
      case IcpExitReason::CONVERGED: return "converged";
      case IcpExitReason::ITERATION_LIMIT: return "iteration_limit";
      case IcpExitReason::TOO_FEW_CORRESPONDENCES: return "too_few_correspondences";
      case IcpExitReason::SOLVER_FAILED: return "solver_failed";
      case IcpExitReason::NON_FINITE_DELTA: return "non_finite_delta";
      case IcpExitReason::COST_PLATEAU: return "cost_plateau";
      case IcpExitReason::UNKNOWN: break;
    }
    return "unknown";
  }

  // TEMP-ICP-TRACE: per-iteration dump of the SE(2) point-to-plane solver,
  // enabled by the icp_iteration_trace parameter. Reads only diagnostic fields;
  // deliberately separate from accumulateRefineProfile() because this is
  // per-iteration detail for a bounded investigation, not a rolling average
  // meant to stay on. Delete the whole function once the cause is pinned down.
  //
  // How to read it:
  //   raw     - solver increment BEFORE the 0.2 m / 5 deg per-iteration clamp
  //   scale   - clamp divisor; > 1.00 means the step was clipped, and while it
  //             is clipped the 1e-4 m / 1e-5 rad convergence test can never pass
  //   applied - increment actually composed into the pose
  //   mse     - mean squared point-to-plane residual at the pose this iteration
  //             started from; if it stops falling while applied stays large the
  //             solver is grinding without improving the fit
  //   lmin    - smallest eigenvalue of the averaged Gauss-Newton Hessian; small
  //             values mean an unconstrained direction, where the undamped
  //             solve amplifies residual noise and raw can oscillate in sign
  void logIcpIterationTrace(const RegistrationResult& result) {
    if (!icp_iteration_trace_) return;
    RCLCPP_INFO(get_logger(),
                "[PCD_ICP_ITER] --- refine: exit=%s iters=%d pts(src/tgt)=%zu/%zu "
                "cropped=%zu r=%.1fm fitness=%.6f inlier=%.3f lambda_min=%.4f icp_ms=%.1f",
                icpExitReasonName(result.exit_reason), result.iterations_run,
                result.source_points, result.target_points,
                result.source_points_outside_local_map, result.local_map_radius_m,
                result.fitness, result.inlier_ratio, result.planar_lambda_min,
                result.icp_ms);
    for (const auto& row : result.iteration_trace) {
      RCLCPP_INFO(
          get_logger(),
          "[PCD_ICP_ITER] i=%02d raw(dx=%+.5f dy=%+.5f dyaw=%+.6f) scale=%.2f "
          "applied(dx=%+.5f dy=%+.5f dyaw=%+.6f) corr=%zu mse=%.6f lmin=%.4f",
          row.iteration, row.raw_dx, row.raw_dy, row.raw_dyaw, row.clamp_scale,
          row.applied_dx, row.applied_dy, row.applied_dyaw, row.correspondences,
          row.mean_squared_error, row.hessian_lambda_min);
    }
  }

  // The temporal-consistency gate compares two consecutive ACCEPTED
  // map->camera_init corrections against a fixed 0.15 m / 2 deg budget, with no
  // regard for how far apart in time they are. Printed on PASS as well as trip:
  // the passing distribution is the only way to tell whether the budget is
  // generous (so a trip means ICP really jumped) or tight (so trips are the
  // gate's own fault). dt=0 means the gate did not run -- no previous
  // acceptance to compare against.
  void logTemporalConsistency(const RegistrationResult& result,
                              const char* source) {
    if (!temporal_logging_enabled_) return;
    if (result.interframe_dt_sec <= 0.0 && result.interframe_translation_m <= 0.0) {
      return;
    }
    const bool tripped =
        result.rejection_reason == RejectionReason::TEMPORAL_INCONSISTENCY;
    RCLCPP_INFO(get_logger(),
                "[PCD_TEMPORAL] %s dt=%.2fs delta_xy=%.4fm delta_yaw=%.3fdeg "
                "budget=%.3fm/%.2fdeg %s",
                source, result.interframe_dt_sec, result.interframe_translation_m,
                result.interframe_yaw_rad * 180.0 / M_PI,
                max_interframe_translation_m_,
                max_interframe_yaw_rad_ * 180.0 / M_PI,
                tripped ? "TRIPPED" : "pass");
  }

  // Registration quality of a 3D-BBS candidate, paired with how far that
  // candidate sits from the anchor we already trust. Candidates far from the
  // anchor are the closest thing available to labelled WRONG poses, so this is
  // what calibrates max_fitness: without it the "wrong pose" fitness figure is
  // a geometric estimate, not a measurement.
  void logBbsCandidateQuality(const RegistrationResult& result,
                              const Pose& candidate_correction, bool accepted) {
    double delta_xy = -1.0;
    double delta_yaw = -1.0;
    {
      std::lock_guard<std::mutex> lock(trusted_pose_mutex_);
      if (trusted_map_to_camera_init_) {
        delta_xy = se2TranslationDeltaXy(candidate_correction,
                                         *trusted_map_to_camera_init_);
        delta_yaw = se2YawDelta(candidate_correction,
                                *trusted_map_to_camera_init_);
      }
    }
    RCLCPP_INFO(get_logger(),
                "[PCD_CANDIDATE] %s fitness=%.6f inlier=%.3f lambda_min=%.4f "
                "cond=%.1f pts(src/tgt)=%zu/%zu cropped=%zu | "
                "vs_anchor_xy=%.3fm vs_anchor_yaw=%.2fdeg",
                accepted ? "ACCEPTED" : "rejected", result.fitness,
                result.inlier_ratio, result.planar_lambda_min,
                result.planar_condition_score, result.source_points,
                result.target_points, result.source_points_outside_local_map,
                delta_xy, delta_yaw * 180.0 / M_PI);
  }

  void resetInitialAssembly(const std::string& reason) {
    RCLCPP_WARN(get_logger(), "initial assembly window cleared: %s", reason.c_str());
    initial_assembler_->reset();
  }

  // Returns true if waist scan is disabled or this scan's correlated round has
  // been confirmed CENTERED by the helper. The legacy Bool path is gone, so a
  // stale or unrelated signal cannot satisfy this.
  bool waistAtBaseline() {
    if (!waist_scan_enabled_) return true;
    return waist_scan_gate_.handoffDecision().handoff_allowed;
  }

  // Sends the next correlated waist round. Called after a cold-start BBS
  // candidate has been accepted. Failure to even start a round latches the gate
  // so a later settle timeout cannot hand off on an unconfirmed waist.
  void requestWaistRound() {
    if (!waist_scan_enabled_ || !waist_scan_request_pub_) return;
    const auto result = waist_scan_gate_.beginRoundAt(monotonicSeconds());
    switch (result) {
      case WaistScanGate::BeginResult::kStarted: {
        std_msgs::msg::String message;
        message.data = waist_scan_gate_.requestPayload();
        waist_scan_request_pub_->publish(message);
        waist_scan_request_sent_sec_ = monotonicSeconds();
        waist_scan_retry_pending_ = false;
        RCLCPP_WARN(get_logger(),
                    "[WAIST_SCAN] requested round %u (session=%lu request=%lu)",
                    waist_scan_gate_.round(),
                    static_cast<unsigned long>(waist_scan_gate_.session()),
                    static_cast<unsigned long>(waist_scan_gate_.request()));
        return;
      }
      case WaistScanGate::BeginResult::kCooldown:
        // Not a failure: the hard inter-round cooldown is still running. Retry
        // from onScan once it expires; the round budget is unchanged.
        waist_scan_retry_pending_ = true;
        RCLCPP_WARN(get_logger(),
                    "[WAIST_SCAN] round %u blocked by cooldown (%.1f s "
                    "remaining); will retry after it expires",
                    waist_scan_gate_.round() + 1,
                    waist_scan_gate_.cooldownRemaining(monotonicSeconds()));
        return;
      case WaistScanGate::BeginResult::kExhausted:
        RCLCPP_ERROR(get_logger(),
                     "[WAIST_SCAN] round budget exhausted (%u rounds); "
                     "stopping localization instead of scanning again",
                     waist_scan_gate_.round());
        abortHandoffAfterWaistFailure();
        return;
      case WaistScanGate::BeginResult::kFailed:
        RCLCPP_ERROR(get_logger(),
                     "[WAIST_SCAN] waist scan already failed; no retry");
        abortHandoffAfterWaistFailure();
        return;
      case WaistScanGate::BeginResult::kPending:
        RCLCPP_WARN(get_logger(),
                    "[WAIST_SCAN] a waist round is already outstanding; "
                    "coalescing");
        return;
      case WaistScanGate::BeginResult::kDisabled:
        return;
    }
  }

  // Terminal waist failure: drop any pending handoff and fail closed. No
  // initialpose, no new BBS retry, and the process exits non-zero so the
  // launch chain stops instead of leaving a localizer that could still hand
  // off. When the helper is still alive it is asked to STOP so it can perform
  // its own bounded return; a helper that already reported failure exits by
  // itself and is not sent anything further.
  void abortHandoffAfterWaistFailure() {
    handoff_waiting_for_settle_ = false;
    handoff_settle_map_to_camera_init_.reset();
    waist_scan_gate_.markResultTimeout();
    if (waist_scan_request_pub_ && waist_scan_enabled_) {
      // STOP (not DISABLE/delete): the helper performs its own bounded return
      // and then releases only its own input source. A helper that already
      // reported FAILED is exiting on its own; the extra STOP is a no-op there.
      std_msgs::msg::String message;
      message.data = waist_scan_gate_.stopPayload();
      waist_scan_request_pub_->publish(message);
    }
    RCLCPP_ERROR(get_logger(),
                 "[WAIST_SCAN] handoff blocked: waist scan did not confirm a "
                 "safe return; not publishing initialpose");
    if (waist_scan_enabled_ &&
        !localization_aborted_.exchange(true, std::memory_order_relaxed)) {
      RCLCPP_FATAL(get_logger(),
                   "[WAIST_SCAN] stopping the localization chain (non-zero "
                   "exit); restart only after inspecting the waist");
      // abort_watcher_thread_ performs rclcpp::shutdown() outside the executor.
    }
  }

  // Watchdog for a helper that never answers the outstanding request.  Called
  // from onScan; uses a monotonic clock.  Returns true when the node has been
  // aborted and the caller must stop processing this scan.
  bool checkWaistResultTimeout() {
    if (!waist_scan_enabled_) return false;
    if (waist_scan_retry_pending_ && !waist_scan_gate_.armed() &&
        !waist_scan_gate_.failed() &&
        waist_scan_gate_.cooldownRemaining(monotonicSeconds()) <= 0.0) {
      // Cooldown expired: issue the deferred round through the same path.
      requestWaistRound();
    }
    if (!waist_scan_gate_.armed()) return false;
    if (!waist_scan_request_sent_sec_) return false;
    if (monotonicSeconds() - *waist_scan_request_sent_sec_ <=
        waist_scan_result_timeout_sec_) {
      return false;
    }
    if (waist_scan_gate_.markResultTimeout()) {
      waist_scan_request_sent_sec_.reset();
      RCLCPP_ERROR(get_logger(),
                   "[WAIST_SCAN] no status for round %u within %.1f s; "
                   "failing closed",
                   waist_scan_gate_.round(), waist_scan_result_timeout_sec_);
      abortHandoffAfterWaistFailure();
      return true;
    }
    return false;
  }

  // Abandon any partially confirmed TRACKING correction candidate and force the
  // next TRACKING acceptance to re-establish the anchor directly. Used whenever
  // tracking continuity breaks: registration failure into DEGRADED, degraded
  // frames, a new BBS candidate, or a provisional timeout. Never touches the
  // frozen trusted_map_to_camera_init_ itself, so safety gates keep publishing
  // the last good anchor.
  void abortTrackingAnchor() {
    if (tracking_policy_) tracking_policy_->clearPending();
    tracking_anchor_established_ = false;
  }

  void refine(const sensor_msgs::msg::PointCloud2& source,
              const Pose& initial_map_body, const Pose& camera_to_body,
              std::uint64_t source_id) {
    using ProfClock = std::chrono::steady_clock;
    const auto prof_ms_since = [](const ProfClock::time_point& from) {
      return std::chrono::duration<double, std::milli>(ProfClock::now() - from).count();
    };
    const auto refine_started = ProfClock::now();
    LocalMapResult local_map = map_manager_->getLocalMap(
        initial_map_body.translation(), local_map_radius_,
        local_map_z_min_, local_map_z_max_);
    const double query_ms = prof_ms_since(refine_started);
    if (!local_map.center_inside_bounds || !local_map.center_inside_coverage) {
      reject(RejectionReason::MAP_OUTSIDE_COVERAGE,
             "prediction is outside occupied PCD coverage", source.header.stamp);
      return;
    }
    if (!local_map.cloud || !local_map.enough_points) {
      reject(RejectionReason::LOCAL_MAP_TOO_SPARSE,
             "local PCD target has insufficient points", source.header.stamp);
      return;
    }
    const auto copy_started = ProfClock::now();
    sensor_msgs::msg::PointCloud2 local_map_message = *local_map.cloud;
    local_map_message.header.stamp = source.header.stamp;
    local_map_message.header.frame_id = map_frame_;
    const double copy_ms = prof_ms_since(copy_started);
    // Visualization-only topic: publishing a full local map at
    // registration_rate_hz_ is not free, so skip it when nobody is listening.
    const auto publish_started = ProfClock::now();
    if (local_map_pub_->get_subscription_count() > 0) {
      local_map_pub_->publish(local_map_message);
    }
    const double publish_ms = prof_ms_since(publish_started);
    const double psi_deg = yawOf(camera_to_body) * 180.0 / M_PI;
    // 2026-08-18 fix (initial localization yaw drift): FAST-LIO emits the body_zup
    // scan as R_yaw(psi)^T * R * p (de-headed); registering it directly against
    // the map makes the ICP read back yaw == psi, so the true map->camera_init is
    // lost (result.pose_map_body yaw was measured == psi, i.e. map->camera_init
    // pinned to 0). De-head the source into the camera_init frame first, then
    // register map->camera_init directly and never measureMapToCameraInit again.
    const Pose map_to_camera_init_guess =
        initial_map_body * camera_to_body.inverse();
    pcl::PointCloud<pcl::PointXYZ> source_cloud;
    pcl::fromROSMsg(source, source_cloud);
    pcl::PointCloud<pcl::PointXYZ> source_cloud_init;
    pcl::transformPointCloud(source_cloud, source_cloud_init,
                             camera_to_body.matrix().cast<float>());
    sensor_msgs::msg::PointCloud2 source_init;
    pcl::toROSMsg(source_cloud_init, source_init);
    source_init.header = source.header;
    const auto align_started = ProfClock::now();
    RegistrationResult result = registration_backend_->align(
        source_init, local_map_message, map_to_camera_init_guess);
    const double align_ms = prof_ms_since(align_started);
    // 2026-08-18 diagnostic: ICP yaw drift (debug-only since 2026-08-20).
    // With the de-heading fix applied, result yaw is map->camera_init and
    // should stay near cam_init_guess yaw, i.e. delta must now be ~0.
    RCLCPP_DEBUG(get_logger(),
                 "[PCD_ICP_YAW] cam_init_guess_yaw=%.2fdeg psi=%.2fdeg -> "
                 "result_cam_init_yaw=%.2fdeg delta=%.2fdeg src_pts=%zu",
                 yawOf(map_to_camera_init_guess) * 180.0 / M_PI, psi_deg,
                 yawOf(result.pose_map_body) * 180.0 / M_PI,
                 yawOf(result.pose_map_body) * 180.0 / M_PI -
                     yawOf(map_to_camera_init_guess) * 180.0 / M_PI,
                 result.source_points);
    accumulateRefineProfile(query_ms, copy_ms, publish_ms, align_ms,
                            prof_ms_since(refine_started), result);
    logIcpIterationTrace(result);  // TEMP-ICP-TRACE
    last_registration_result_ = result;
    has_registration_result_ = true;
    publishMetric(fitness_pub_, result.fitness);
    publishMetric(inlier_pub_, result.inlier_ratio);
    const Pose correction = result.pose_map_body;
    const bool registration_accepted = state_machine_->processRegistration(
        result, map_to_camera_init_guess, correction,
        static_cast<std::uint64_t>(stampNanoseconds(source.header.stamp)),
        source_id);
    // After processRegistration, not before: the temporal-consistency fields are
    // filled by the gate inside it. Covers both branches so passing frames are
    // recorded too.
    logTemporalConsistency(result, "track");
    if (!registration_accepted) {
      last_registration_result_ = result;
      RCLCPP_WARN(get_logger(), "SE(2) registration not accepted: %s",
                  result.detail.c_str());
      // A frame that failed the state machine's gates can never support a
      // pending map-correction candidate.
      if (tracking_policy_) tracking_policy_->clearPending();
      if (!state_machine_->status().has_provisional_candidate &&
          state_machine_->status().state == State::DEGRADED) {
        provisional_map_to_camera_init_.reset();
        tracking_anchor_established_ = false;
        // Window kept on purpose: the candidate was wrong, but the accumulated
        // scan geometry is odometry-relative and stays valid for the next one.
      }
      const bool in_tracking =
          state_machine_->status().state == State::TRACKING;
      if (in_tracking && trusted_map_to_camera_init_) {
        geometry_msgs::msg::PoseStamped degraded_pose;
        degraded_pose.header.stamp = source.header.stamp;
        degraded_pose.header.frame_id = map_frame_;
        degraded_pose.pose = eigenToPose(result.pose_map_body);
        pose_pub_->publish(degraded_pose);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "tracking degraded (lambda_min=%.4f inlier=%.3f "
                             "correction=%.3f m/%.2f deg): %s. Publishing ICP "
                             "result with low confidence",
                             result.planar_lambda_min, result.inlier_ratio,
                             result.correction_xy_m,
                             result.correction_yaw_rad * 180.0 / M_PI,
                             result.rejection_reason ==
                                     RejectionReason::MAP_MISMATCH_SUSPECTED
                                 ? "geometry is fine and the pose is not "
                                   "disputed, so the local map looks STALE -- "
                                   "consider re-mapping this area"
                                 : "weak planar geometry");
      }
      publishStatus(source.header.stamp);
      requestBbsIfDegraded();
      return;
    }

    last_registration_result_ = result;
    provisional_map_to_camera_init_ = correction;
    const State post_state = state_machine_->status().state;
    if (post_state == State::TRACKING) {
      if (!tracking_anchor_established_ || !trusted_map_to_camera_init_) {
        // Cold-start confirmation (or a future re-init the state machine's
        // gates decide to re-run): the first trusted map->camera_init anchor
        // is established from this confirmed correction. Phase 1: instead of
        // taking over continuous TF/ICP ourselves, hand the confirmed pose to
        // RTAB-Map and go dormant -- see handoffToRtabmap().
        {
          std::lock_guard<std::mutex> lock(trusted_pose_mutex_);
          trusted_map_to_camera_init_ = correction;
        }
        tracking_anchor_established_ = true;
        if (tracking_policy_) tracking_policy_->clearPending();
        // 2026-08-18: don't handoff while the robot is still rotating. The
        // body_zup yaw (camera_to_body) drifts during fast rotation, and
        // handoffToRtabmap() re-looks it up; waiting for the robot to settle
        // avoids carrying that drift into the initialpose. The actual handoff
        // happens in onScan() once |yaw rate| stays below the threshold.
        handoff_settle_map_to_camera_init_ = correction;
        handoff_waiting_for_settle_ = true;
        handoff_settle_stable_ = 0;
        handoff_settle_last_yaw_ = yawOf(camera_to_body);
        handoff_settle_last_stamp_ = stampSeconds(source.header.stamp);
        handoff_settle_start_stamp_ = stampSeconds(source.header.stamp);
        handoff_settle_last_delta_xy_ = 1e9;
        RCLCPP_INFO(get_logger(),
                    "cold-start confirmed; waiting for the robot to settle "
                    "before handing off to RTAB-Map");
      } else {
        // Steady-state TRACKING: only nudge the anchor when a high-confidence,
        // temporally consistent correction is confirmed over several frames.
        TrackingMeasurement measurement;
        measurement.correction = correction;
        measurement.fitness = result.fitness;
        measurement.inlier_ratio = result.inlier_ratio;
        measurement.planar_lambda_min = result.planar_lambda_min;
        measurement.low_confidence = state_machine_->status().low_confidence;
        measurement.scan_stamp =
            static_cast<std::uint64_t>(stampNanoseconds(source.header.stamp));
        const auto outcome =
            tracking_policy_->evaluate(*trusted_map_to_camera_init_, measurement);
        if (handoff_waiting_for_settle_) {
          handoff_settle_last_delta_xy_ = outcome.delta_xy_m;
        }
        if (outcome.decision == TrackingUpdateDecision::CONFIRMED_UPDATED) {
          {
            std::lock_guard<std::mutex> lock(trusted_pose_mutex_);
            trusted_map_to_camera_init_ = outcome.updated_trusted;
          }
          updateBaseFootprintAnchor(outcome.updated_trusted, camera_to_body,
                                    source.header.stamp);
          if (handoff_waiting_for_settle_) {
            handoff_settle_map_to_camera_init_ = outcome.updated_trusted;
          }
          RCLCPP_INFO(get_logger(),
                      "trusted map->base_footprint slowly corrected (alpha=%.3f, "
                      "delta_xy=%.3fm, delta_yaw=%.3frad)",
                      tracking_policy_->config().alpha, outcome.delta_xy_m,
                      outcome.delta_yaw_rad);
        } else {
          // The correction is not moving, but the ROBOT is. Re-seat the anchor
          // at this scan's camera_init->body_zup with the trusted correction
          // unchanged: same map->camera_init, current robot pose, fresh stamp.
          //
          // Without this the anchor keeps the pose AND the stamp it had when it
          // was last confirmed, so onImu's dt runs past kMaxExtrapolationSec and
          // the extrapolation branch stops firing -- map->base_footprint then
          // publishes at full rate with a frozen value, which is exactly what
          // tf2_echo showed. Refreshing only the stamp would be worse: dt would
          // snap back to ~0 and the TF would jump backwards to the old pose.
          updateBaseFootprintAnchor(*trusted_map_to_camera_init_, camera_to_body,
                                    source.header.stamp);
          if (outcome.decision != TrackingUpdateDecision::DEADBAND &&
              outcome.decision != TrackingUpdateDecision::DISABLED) {
            RCLCPP_DEBUG(get_logger(),
                         "tracking correction held (%s, pending=%u)",
                         outcome.detail.c_str(), outcome.pending_count);
          }
        }
        // The trusted map->camera_init correction itself is only ever changed on
        // CONFIRMED_UPDATED; the branch above moves the anchor along with the
        // odometry, not the correction.
      }
      provisional_started_stamp_.reset();
      provisional_progress_stamp_.reset();
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = source.header.stamp;
    pose.header.frame_id = map_frame_;
    pose.pose = eigenToPose(result.pose_map_body);
    pose_pub_->publish(pose);
    publishStatus(source.header.stamp);
  }

  // Validates a BBS candidate against the local map while a trusted anchor
  // already exists. Deliberately does not touch trusted_map_to_camera_init_,
  // provisional_map_to_camera_init_, or publish any TF: it only feeds
  // state_machine_'s candidate-confirmation bookkeeping. Promotion happens
  // here, exactly once, when candidate_ready_to_promote flips true.
  void refineBbsCandidate(const sensor_msgs::msg::PointCloud2& source,
                          const Pose& initial_map_body, const Pose& camera_to_body,
                          std::uint64_t source_id) {
    LocalMapResult local_map = map_manager_->getLocalMap(
        initial_map_body.translation(), local_map_radius_,
        local_map_z_min_, local_map_z_max_);
    if (!local_map.center_inside_bounds || !local_map.center_inside_coverage ||
        !local_map.cloud || !local_map.enough_points) {
      state_machine_->candidateValidationRejected(
          RejectionReason::MAP_OUTSIDE_COVERAGE,
          "candidate prediction is outside PCD coverage or too sparse");
      bbs_candidate_map_to_camera_init_.reset();
      bbs_candidate_started_sec_.reset();
      publishStatus(source.header.stamp);
      return;
    }
    sensor_msgs::msg::PointCloud2 local_map_message = *local_map.cloud;
    local_map_message.header.stamp = source.header.stamp;
    local_map_message.header.frame_id = map_frame_;
    const Pose map_to_camera_init_guess =
        initial_map_body * camera_to_body.inverse();
    pcl::PointCloud<pcl::PointXYZ> source_cloud;
    pcl::fromROSMsg(source, source_cloud);
    pcl::PointCloud<pcl::PointXYZ> source_cloud_init;
    pcl::transformPointCloud(source_cloud, source_cloud_init,
                             camera_to_body.matrix().cast<float>());
    sensor_msgs::msg::PointCloud2 source_init;
    pcl::toROSMsg(source_cloud_init, source_init);
    source_init.header = source.header;
    RegistrationResult result = registration_backend_->align(
        source_init, local_map_message, map_to_camera_init_guess);
    logIcpIterationTrace(result);  // TEMP-ICP-TRACE
    (void)source_id;  // candidate validation dedups on observation_id only
    const Pose correction = result.pose_map_body;
    const bool accepted = state_machine_->processCandidateValidation(
        result, map_to_camera_init_guess,
        static_cast<std::uint64_t>(stampNanoseconds(source.header.stamp)));
    logTemporalConsistency(result, "cand");
    logBbsCandidateQuality(result, correction, accepted);
    if (!accepted) {
      RCLCPP_DEBUG(get_logger(), "BBS candidate validation frame rejected: %s",
                  result.detail.c_str());
      bbs_candidate_map_to_camera_init_.reset();
      bbs_candidate_started_sec_.reset();
      publishStatus(source.header.stamp);
      return;
    }
    bbs_candidate_latest_correction_ = correction;
    if (state_machine_->status().candidate_ready_to_promote) {
      {
        std::lock_guard<std::mutex> lock(trusted_pose_mutex_);
        trusted_map_to_camera_init_ = *bbs_candidate_latest_correction_;
      }
      updateBaseFootprintAnchor(*bbs_candidate_latest_correction_,
                                camera_to_body, source.header.stamp);
      tracking_anchor_established_ = true;
      if (tracking_policy_) tracking_policy_->clearPending();
      state_machine_->candidateValidationConfirmed();
      bbs_candidate_map_to_camera_init_.reset();
      bbs_candidate_started_sec_.reset();
      RCLCPP_INFO(get_logger(),
                  "BBS candidate confirmed; trusted map->base_footprint re-established");
    }
    publishStatus(source.header.stamp);
  }

  // Broadcasts the fast output edge map->base_footprint (IMU rate, dead-
  // reckoned between ICP updates). See publishCameraInitTransform() below for
  // the second, slower edge map->camera_init added 2026-08-12.
  void publishTransform(const Pose& map_to_base_footprint,
                        const builtin_interfaces::msg::Time& stamp) {
    geometry_msgs::msg::TransformStamped transform =
        tf2::eigenToTransform(map_to_base_footprint);
    transform.header.stamp = stamp;
    transform.header.frame_id = map_frame_;
    transform.child_frame_id = base_footprint_frame_;
    tf_broadcaster_->sendTransform(transform);
    last_tf_broadcast_sec_.store(stampSeconds(stamp), std::memory_order_relaxed);
  }

  // 2026-08-12: reconnects FAST-LIO's camera_init->{body_zup,body,base_link}
  // tree to map/base_footprint by re-broadcasting the same ICP correction
  // factor that map->base_footprint is composed from. camera_init has no
  // other TF publisher on this robot, so it gets exactly one parent (map);
  // this does not touch or slow down the map->base_footprint fast path.
  // Timestamps must stay monotonic on this edge specifically (separate from
  // last_tf_broadcast_sec_, which tracks base_footprint's own edge) --
  // callers are either the scan/ICP thread (scan stamp, infrequent) or
  // publishTfKeepAlive() (now(), only once ICP has gone quiet), never both at
  // once, matching the existing base_footprint quiet-window handoff.
  // Phase-1 (2026-08-12): called exactly once, from the cold-start
  // confirmation branch in refine() (state -> TRACKING for the first time).
  // Publishes the confirmed map->camera_init correction to RTAB-Map's
  // initialpose topic, then marks the node dormant. Per the "time-gap"
  // pitfall this was designed against: RTAB-Map's setInitialPose() combines
  // whatever pose we send here with ITS OWN odometry sample at the moment it
  // next processes a scan, not at the moment this message was sent. If we
  // sent the scan-stamp pose here and the robot moved between confirmation
  // and RTAB-Map's next process() cycle, the handoff would carry that motion
  // as a one-time TF jump. The map->camera_init correction itself does not
  // go stale (camera_init is FAST-LIO's fixed origin), so we re-look-up the
  // freshest available camera_init->body_zup sample right before publishing
  // and recompose with that instead of the confirmation-time transform.
  void handoffToRtabmap(const Pose& map_to_camera_init,
                        const Pose& camera_to_body_at_confirmation,
                        const builtin_interfaces::msg::Time& confirm_stamp,
                        double confirm_yaw_rate_rad_s) {
    // Last line of defence: with waist scanning enabled, initialpose may only
    // be published after this session's correlated round confirmed CENTERED.
    // This is checked here as well as at the settle gate so no other path can
    // force an unsafe handoff.
    const auto gate = waist_scan_gate_.handoffDecision();
    if (!gate.handoff_allowed) {
      RCLCPP_ERROR(get_logger(),
                   "[WAIST_SCAN] handoff refused (%s); not publishing "
                   "initialpose",
                   gate.detail.c_str());
      abortHandoffAfterWaistFailure();
      return;
    }
    Pose camera_to_body_now = camera_to_body_at_confirmation;
    builtin_interfaces::msg::Time pose_stamp = confirm_stamp;
    try {
      const auto latest =
          tf_buffer_.lookupTransform(odom_frame_, body_frame_, tf2::TimePointZero);
      camera_to_body_now = tf2::transformToEigen(latest.transform);
      pose_stamp = latest.header.stamp;
    } catch (const tf2::TransformException& error) {
      RCLCPP_WARN(get_logger(),
                  "handoff: could not re-look-up %s->%s at handoff time (%s); "
                  "publishing initialpose from the confirmation-time pose "
                  "instead of the current one",
                  odom_frame_.c_str(), body_frame_.c_str(), error.what());
    }
    // Diagnostic only (2026-08-17): the 08-14 note's "confirm-time vs re-lookup
    // time-gap" hypothesis for handoff angle errors was never actually
    // measured. Log the total rotation between the confirmation-time and
    // re-looked-up camera_to_body samples, the time gap between them, and the
    // yaw rate at confirmation, to see whether angle error correlates with
    // the robot still rotating when confirmation fired. Does not change the
    // composition below.
    {
      const double time_gap_ms =
          (stampSeconds(pose_stamp) - stampSeconds(confirm_stamp)) * 1000.0;
      const double angle_gap_deg =
          Eigen::AngleAxisd(camera_to_body_at_confirmation.rotation().inverse() *
                             camera_to_body_now.rotation())
              .angle() *
          180.0 / M_PI;
      const double confirm_yaw_rate_deg_s =
          confirm_yaw_rate_rad_s * 180.0 / M_PI;
      if (angle_gap_deg > 2.0) {
        RCLCPP_WARN(get_logger(),
                    "handoff diagnostic: confirm->re-lookup gap=%.1fms, "
                    "camera_to_body rotation delta=%.2fdeg, "
                    "yaw rate at confirmation=%.2fdeg/s",
                    time_gap_ms, angle_gap_deg, confirm_yaw_rate_deg_s);
      } else {
        RCLCPP_INFO(get_logger(),
                    "handoff diagnostic: confirm->re-lookup gap=%.1fms, "
                    "camera_to_body rotation delta=%.2fdeg, "
                    "yaw rate at confirmation=%.2fdeg/s",
                    time_gap_ms, angle_gap_deg, confirm_yaw_rate_deg_s);
      }
    }
    const Pose map_to_body_now = predictMapToBody(map_to_camera_init, camera_to_body_now);
    // 2026-08-18 diagnostic: print the yaw of every factor in the handoff
    // composition so one run localizes a fixed heading bias to (a) the
    // ICP-confirmed map->camera_init, (b) the re-looked-up camera_init->body_zup,
    // or (c) the rtabmap base mismatch. Verify in-runtime:
    //   composed map->body yaw ≈ map->camera_init yaw + camera_to_body@relookup yaw
    // (body_zup has zero roll/pitch, so matrix-compose == yaw add).
    RCLCPP_WARN(get_logger(),
                "[PCD_HANDOFF_YAW] map->camera_init yaw=%.2fdeg | "
                "camera_to_body@confirm yaw=%.2fdeg | "
                "camera_to_body@relookup yaw=%.2fdeg | "
                "composed map->body yaw=%.2fdeg",
                yawOf(map_to_camera_init) * 180.0 / M_PI,
                yawOf(camera_to_body_at_confirmation) * 180.0 / M_PI,
                yawOf(camera_to_body_now) * 180.0 / M_PI,
                yawOf(map_to_body_now) * 180.0 / M_PI);
    geometry_msgs::msg::PoseWithCovarianceStamped initial_pose;
    initial_pose.header.stamp = pose_stamp;
    initial_pose.header.frame_id = map_frame_;
    initial_pose.pose.pose = eigenToPose(map_to_body_now);
    // Small, fixed confidence: RTAB-Map's setInitialPose() only consumes the
    // mean pose (x, y, yaw), not this covariance -- see the plan's note on
    // the historical 9999-covariance misreading. Values are placeholders
    // sized like a typical AMCL 2D-pose-estimate, not a measured quantity.
    initial_pose.pose.covariance[0] = 0.01;    // x
    initial_pose.pose.covariance[7] = 0.01;    // y
    initial_pose.pose.covariance[35] = 0.01;   // yaw
    initialpose_pub_->publish(initial_pose);
    handed_off_.store(true, std::memory_order_relaxed);
    // 2026-09-10: the waist sweep is over and the pcd_localizer is now dormant
    // (no further BBS candidates), so tell the Python waist-scan helper to exit.
    // Same topic, inverted payload: true = start sweep, false = shutdown.
    if (waist_scan_enabled_ && waist_scan_request_pub_) {
      std_msgs::msg::String stop;
      stop.data = waist_scan_gate_.stopPayload();
      waist_scan_request_pub_->publish(stop);
      RCLCPP_INFO(get_logger(), "[WAIST_SCAN] sent normal stop to Python helper");
    }
    RCLCPP_INFO(get_logger(),
                "handed off to RTAB-Map: published initialpose, pcd_localizer "
                "TF/ICP now dormant (process kept alive)");
  }

  void publishCameraInitTransform(const Pose& map_to_camera_init,
                                  const builtin_interfaces::msg::Time& stamp) {
    if (!publish_tf_ || !tf_broadcaster_) return;
    const double stamp_sec = stampSeconds(stamp);
    const double last =
        last_camera_init_broadcast_sec_.load(std::memory_order_relaxed);
    if (last > 0.0 && stamp_sec <= last) return;
    geometry_msgs::msg::TransformStamped transform =
        tf2::eigenToTransform(map_to_camera_init);
    transform.header.stamp = stamp;
    transform.header.frame_id = map_frame_;
    transform.child_frame_id = odom_frame_;
    tf_broadcaster_->sendTransform(transform);
    last_camera_init_broadcast_sec_.store(stamp_sec, std::memory_order_relaxed);
  }


  // Called from onScan/refine (the rclcpp::spin thread) whenever an ICP result
  // is accepted. Converts the trusted map->camera_init correction into the
  // map->base_footprint anchor using the camera_init->body_zup transform that
  // was looked up at this scan's stamp, so the anchor is time-consistent.
  void updateBaseFootprintAnchor(const Pose& map_to_camera_init,
                                 const Pose& camera_to_body,
                                 const builtin_interfaces::msg::Time& stamp) {
    const Pose map_to_body = predictMapToBody(map_to_camera_init, camera_to_body);
    {
      std::lock_guard<std::mutex> lock(anchor_mutex_);
      // Kept next to the anchor so onImu can recompose it with live odometry
      // without reaching for trusted_pose_mutex_ (which the spin thread holds
      // while writing) -- two locks in one hot path is how deadlocks start.
      trusted_map_to_camera_init_snapshot_ = map_to_camera_init;
      trusted_map_to_base_footprint_ = map_to_body;
      anchor_present_.store(true, std::memory_order_relaxed);
      trusted_stamp_ = rclcpp::Time(stamp);
    }
    // sendTransform() outside the lock, same discipline as onImu.
    publishCameraInitTransform(map_to_camera_init, stamp);
  }

  // Primary TF path. map->base_footprint decomposes into two factors with very
  // different time constants:
  //
  //     map->base_footprint = (map->camera_init)  o  (camera_init->body_zup)
  //                            correction, slow,      FAST-LIO, live at 10 Hz+
  //                            only ICP moves it      always fresh
  //
  // so this recomposes them every time instead of snapshotting the product once
  // and dead-reckoning from it. The old version took map->body at anchor time
  // and integrated IMU forward, which threw away FAST-LIO's live odometry and
  // tied the freshness of a real-time transform to how often ICP happened to
  // succeed -- when the anchor stopped being confirmed, dt ran past
  // kMaxExtrapolationSec and the transform published at full rate with a frozen
  // value. As long as FAST-LIO is alive this must track the robot, whether or
  // not localization is updating.
  //
  // IMU is still used, but only to bridge the sub-100 ms gap between FAST-LIO's
  // latest sample and this IMU stamp, where constant velocity actually holds.
  // Dead-reckoning from the anchor stays as the fallback for FAST-LIO going
  // silent, which is the one case where freezing is the honest answer.
  void onImu(const sensor_msgs::msg::Imu::SharedPtr message) {
    imu_messages_seen_.fetch_add(1, std::memory_order_relaxed);
    // Phase 1: RTAB-Map/the new bridge node own map->base_footprint after
    // handoff; publishing it here too would be two authorities on one edge.
    if (handed_off_.load(std::memory_order_relaxed)) return;
    if (!publish_tf_ || !tf_broadcaster_) return;
    const double imu_stamp_sec = stampSeconds(message->header.stamp);
    if (tf_publish_rate_hz_ > 0.0) {
      // Compared only against other IMU stamps -- never against the keepalive
      // thread's now(), so the two clocks are not mixed here.
      const double last = last_imu_tf_stamp_sec_.load(std::memory_order_relaxed);
      const double delta = imu_stamp_sec - last;
      if (last > 0.0 && delta >= 0.0 && delta < 1.0 / tf_publish_rate_hz_) return;
    }
    Pose anchor;
    Pose correction;
    double anchor_sec = 0.0;
    geometry_msgs::msg::Twist twist;
    {
      // Snapshot under the lock and release it immediately: sendTransform()
      // must never run while holding anchor_mutex_, otherwise the DDS write
      // would block updateBaseFootprintAnchor() on the spin thread.
      std::lock_guard<std::mutex> lock(anchor_mutex_);
      if (!trusted_map_to_base_footprint_) return;
      anchor = *trusted_map_to_base_footprint_;
      correction = trusted_map_to_camera_init_snapshot_;
      anchor_sec = trusted_stamp_.seconds();
      twist = last_twist_;
    }

    Pose predicted;
    builtin_interfaces::msg::Time sample_stamp;
    double extrapolate_from_sec = 0.0;
    Pose extrapolate_base;
    bool have_live_odometry = false;
    try {
      // TimePointZero asks for the latest available sample rather than one at a
      // particular time, which is what makes this immune to the anchor going
      // stale.
      const auto latest = tf_buffer_.lookupTransform(odom_frame_, body_frame_,
                                                     tf2::TimePointZero);
      sample_stamp = latest.header.stamp;
      extrapolate_from_sec = stampSeconds(sample_stamp);
      // One published transform per FAST-LIO sample, and only ever forward.
      //
      // TimePointZero asks for "whichever sample has the newest stamp", and on
      // this robot those stamps jitter (E1R clock; see the near-zero-stamp bug
      // fixed 2026-08-05, which only rejected stamps outside a sane range).
      // Asking once per IMU tick therefore bounced between samples taken at
      // different times, and republishing each answer turned that bounce into
      // 5-52 deg of yaw between consecutive publications 13 ms apart -- while
      // the time-average stayed correct, which is why tf2_echo looked fine.
      //
      // Requiring a strictly newer stamp removes the bounce structurally,
      // whatever its cause. What is published is then exactly what FAST-LIO
      // produced, at FAST-LIO's own rate and stamp: an honest 10 Hz rather than
      // 80 Hz of the same value plus jitter. Downstream that wants more can
      // interpolate, which is tf2's normal job and strictly better than
      // extrapolating from a velocity we had to guess.
      if (extrapolate_from_sec <= last_published_sample_sec_) return;
      predicted = predictMapToBody(correction,
                                   tf2::transformToEigen(latest.transform));
      extrapolate_base = predicted;
      have_live_odometry = true;
    } catch (const tf2::TransformException&) {
      // FAST-LIO is not publishing. Say nothing here rather than dead-reckoning
      // the anchor on the IMU clock: publishTfKeepAlive() already covers
      // liveliness, on one clock, and mixing the two is how stamps stop being
      // monotonic on the wire.
      return;
    }

    // Derive the body velocity by differencing consecutive FAST-LIO samples.
    // /Odometry.twist is NOT a usable source: laserMapping.cpp only fills twist
    // on /fastlio_bias, so last_twist_ is identically zero and any translation
    // extrapolation built on it contributes nothing. Differencing the transform
    // we already look up costs nothing extra and gives xy and yaw a single,
    // consistent source on a single clock.
    if (have_live_odometry) {
      if (prev_odom_valid_) {
        const double sample_dt = extrapolate_from_sec - prev_odom_sec_;
        // Lower bound matters as much as the upper one. FAST-LIO samples are
        // ~0.1 s apart; dividing by a gap far below that turns sampling noise
        // into an enormous rate. A 1e-4 s floor let yaw rates of 6-240 rad/s
        // through, which showed up as 5-180 deg of yaw between publications
        // 13 ms apart.
        if (sample_dt >= kMinSampleGapSec && sample_dt <= kMaxSampleGapSec) {
          const Eigen::Vector3d velocity =
              (predicted.translation() - prev_odom_pose_.translation()) / sample_dt;
          const double yaw_rate =
              normalizedAngle(yawOf(predicted) - yawOf(prev_odom_pose_)) / sample_dt;
          // Second line of defence: whatever the gap, a legged robot does not
          // exceed these. Anything past them is a bad pair of samples, not
          // motion, and must not be projected forward.
          if (velocity.head<2>().norm() <= kMaxPlausibleSpeed &&
              std::abs(yaw_rate) <= kMaxPlausibleYawRate) {
            odom_velocity_map_ = velocity;
            odom_yaw_rate_ = yaw_rate;
            odom_velocity_valid_ = true;
          } else {
            odom_velocity_valid_ = false;
            implausible_velocity_.fetch_add(1, std::memory_order_relaxed);
          }
        }
      }
      if (extrapolate_from_sec > prev_odom_sec_) {
        prev_odom_pose_ = predicted;
        prev_odom_sec_ = extrapolate_from_sec;
        prev_odom_valid_ = true;
      }
    }

    // Bridge whatever is left between the base sample and this IMU stamp.
    //
    // OFF by default, because both halves of it are currently unsound:
    //  - translation needs a body velocity, and /Odometry.twist is never filled
    //    (fast_lio's laserMapping.cpp only populates twist on /fastlio_bias), so
    //    last_twist_ is identically zero and this contributes nothing;
    //  - rotation uses angular_velocity.z * dt, and dt here is the age of
    //    FAST-LIO's latest sample, which is far larger than one sensor period.
    //    Measured 2026-08-10: yaw swinging up to 76 deg between consecutive
    //    publications 14 ms apart.
    // Composing the correction with live odometry is correct on its own; it just
    // steps at FAST-LIO's rate instead of interpolating. A 10 Hz staircase is
    // honest. Inventing motion from a zero velocity and a stale dt is not.
    //
    // To interpolate properly, derive the velocity by differencing consecutive
    // camera_init->body_zup samples rather than trusting the twist field.
    const double dt = imu_stamp_sec - extrapolate_from_sec;
    max_extrapolation_dt_.store(std::max(max_extrapolation_dt_.load(), dt));
    // kMaxExtrapolationSec is deliberately tight: FAST-LIO runs at 10 Hz, so a
    // gap much beyond one period means its samples are not arriving when
    // expected, and extrapolating across that is how 76 deg of yaw appeared
    // between two publications 14 ms apart. Out of range -> hold the last
    // composed pose, which is a staircase but never invents motion.
    if (imu_extrapolation_enabled_ && odom_velocity_valid_ && dt > 0.0 &&
        dt <= kMaxExtrapolationSec) {
      predicted.translation().x() += odom_velocity_map_.x() * dt;
      predicted.translation().y() += odom_velocity_map_.y() * dt;
      predicted.linear() =
          (Eigen::AngleAxisd(odom_yaw_rate_ * dt, Eigen::Vector3d::UnitZ()) *
           extrapolate_base.linear());
      tf_extrapolated_.fetch_add(1, std::memory_order_relaxed);
    }
    (void)twist;
    if (have_live_odometry) {
      tf_from_live_odometry_.fetch_add(1, std::memory_order_relaxed);
    }
    // The sample's own stamp, not the IMU stamp: the pose IS that sample, so
    // labelling it with a later time would misrepresent when it was measured
    // and defeat any downstream interpolation.
    publishTransform(predicted, sample_stamp);
    last_published_sample_sec_ = extrapolate_from_sec;
    last_imu_tf_stamp_sec_.store(imu_stamp_sec, std::memory_order_relaxed);
    tf_from_imu_.fetch_add(1, std::memory_order_relaxed);
  }

  // Fallback liveliness only. onImu() normally publishes far faster than this;
  // this fires the un-extrapolated anchor if the IMU stream itself goes quiet,
  // so a downstream buffer never ages out the edge. Skipped whenever a TF was
  // broadcast recently, which keeps stamps monotonic on the wire. The quiet
  // window must stay BELOW this timer's own period, or the thread throttles
  // itself to half rate (0.2 s against a 10 Hz timer published every other tick
  // -- measured as 5.5 Hz on the robot). 0.8/rate sits between the timer period
  // and the IMU interval, so it yields to a live IMU stream without gating the
  // fallback against its own previous tick.
  void publishTfKeepAlive() {
    // Phase 1: same rationale as onImu() -- do not contend with RTAB-Map/the
    // bridge node for map->base_footprint or map->camera_init once handed off.
    if (handed_off_.load(std::memory_order_relaxed)) return;
    if (!tf_broadcaster_) return;
    // Separates the three ways this edge can go quiet, which is otherwise
    // indistinguishable from the outside: no IMU messages reaching the node at
    // all (imu_seen flat), IMU arriving but the callback starved off the
    // executor by onScan's synchronous ICP (imu_seen flat while the topic is
    // known live), or IMU flowing but no anchor yet (from_imu flat, anchor=0).
    if (tf_diag_enabled_) {
      RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "[TF_DIAG] imu_seen=%lu tf_from_imu=%lu live_odom=%lu extrap=%lu "
          "max_dt=%.3fs bad_vel=%lu v=%.2fm/s yaw_rate=%.2frad/s "
          "tf_from_keepalive=%lu anchor=%d",
          static_cast<unsigned long>(imu_messages_seen_.load(std::memory_order_relaxed)),
          static_cast<unsigned long>(tf_from_imu_.load(std::memory_order_relaxed)),
          static_cast<unsigned long>(tf_from_live_odometry_.load(std::memory_order_relaxed)),
          static_cast<unsigned long>(tf_extrapolated_.load(std::memory_order_relaxed)),
          max_extrapolation_dt_.load(),
          static_cast<unsigned long>(implausible_velocity_.load(std::memory_order_relaxed)),
          odom_velocity_map_.head<2>().norm(), odom_yaw_rate_,
          static_cast<unsigned long>(tf_from_keepalive_.load(std::memory_order_relaxed)),
          anchor_present_.load(std::memory_order_relaxed) ? 1 : 0);
    }
    const rclcpp::Time stamp = now();
    const double quiet_sec = kKeepAliveQuietSec;

    // Edge 1: map->base_footprint (IMU-driven fast path). Independent gate --
    // must not block edge 2 below, since camera_init is fed by ICP alone and
    // goes quiet on a completely different, much slower cadence.
    const double last_sec = last_tf_broadcast_sec_.load(std::memory_order_relaxed);
    // Must exceed the interval between onImu's publications, which is now one
    // FAST-LIO period (~0.1 s) rather than one IMU period. At the old
    // 0.8/rate = 0.08 s this heartbeat would slip in between them and put a
    // now()-stamped anchor on the wire in the middle of a stream of
    // sample-stamped ones -- two clocks, and stamps no longer monotonic.
    if (!(last_sec > 0.0 && stamp.seconds() - last_sec < quiet_sec)) {
      std::optional<Pose> snapshot;
      {
        std::lock_guard<std::mutex> lock(anchor_mutex_);
        snapshot = trusted_map_to_base_footprint_;
      }
      if (snapshot) {
        publishTransform(*snapshot, stamp);
        tf_from_keepalive_.fetch_add(1, std::memory_order_relaxed);
      }
    }

    // Edge 2 (2026-08-12): map->camera_init. Republish with now() only once
    // the ICP-driven publishCameraInitTransform() calls (scan stamps) have
    // gone quiet, so the edge does not fall out of the tf2 buffer during long
    // ICP gaps (e.g. BBS retry loops in DEGRADED) -- same quiet-window
    // handoff as edge 1, checked on its own independent timer.
    if (!anchor_present_.load(std::memory_order_relaxed)) return;
    const double last_camera_init_sec =
        last_camera_init_broadcast_sec_.load(std::memory_order_relaxed);
    if (last_camera_init_sec > 0.0 &&
        stamp.seconds() - last_camera_init_sec < quiet_sec) {
      return;
    }
    Pose camera_init_snapshot;
    {
      std::lock_guard<std::mutex> lock(anchor_mutex_);
      camera_init_snapshot = trusted_map_to_camera_init_snapshot_;
    }
    publishCameraInitTransform(camera_init_snapshot, stamp);
  }

  void waitOrReject(RejectionReason reason, const std::string& detail,
                    const builtin_interfaces::msg::Time& stamp) {
    if (state_machine_->status().state == State::WAITING_FOR_SCAN) {
      state_machine_->waitForScan(reason, detail);
      publishStatus(stamp);
    } else if (state_machine_->status().has_provisional_candidate) {
      state_machine_->holdProvisional(reason, detail);
      publishStatus(stamp);
    } else {
      reject(reason, detail, stamp);
    }
  }

  void reject(RejectionReason reason, const std::string& detail,
              const builtin_interfaces::msg::Time& stamp) {
    state_machine_->rejectInput(reason, detail);
    publishStatus(stamp);
    requestBbsIfDegraded();
  }

  void requestBbsIfDegraded() {
    if (localization_aborted_.load(std::memory_order_relaxed)) return;
    if (state_machine_->status().state != State::DEGRADED || bbs_request_in_flight_) return;
    // Relocalization cannot fix degenerate geometry: the initial guess is already
    // right, the scene simply does not constrain SE(2). Running 3D-BBS anyway
    // spends 2.5-5.6 s of CPU on the same Orin and measurably slows the FAST-LIO
    // frontend (frame_total_ms avg 26->41 ms, max 48->138 ms against a 100 ms
    // LiDAR period), while onBbsCandidate also tears down the anchor that was
    // already correct.
    //
    // MAP_MISMATCH_SUSPECTED is skipped for the same reason from the other
    // direction: the geometry is fine and the pose is not disputed, the map just
    // no longer describes this place. A global search runs against that very
    // same map, so it can only return a worse answer -- observed on 2026-08-10
    // as 13 consecutive BBS runs whose yaw estimates spanned 69 to -179 deg at
    // 97-99.7% hit rate, i.e. confidently matching the wrong places.
    if (state_machine_->status().reason == RejectionReason::PLANAR_DEGENERACY ||
        state_machine_->status().reason ==
            RejectionReason::MAP_MISMATCH_SUSPECTED ||
        state_machine_->status().reason ==
            RejectionReason::TEMPORAL_INCONSISTENCY) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "skipping BBS request: last rejection was %s, which "
                           "relocalization cannot recover",
                           state_machine_->status().reason ==
                                   RejectionReason::PLANAR_DEGENERACY
                               ? "planar degeneracy"
                               : state_machine_->status().reason ==
                                         RejectionReason::MAP_MISMATCH_SUSPECTED
                                     ? "a suspected stale local map"
                                     : "an interframe correction step larger "
                                       "than the budget");
      return;
    }
    if (!latest_scan_id_ ||
        !bbs_retry_gate_.canRequest(now().seconds(), *latest_scan_id_)) {
      return;
    }
    if (!bbs_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "BBS localize service is not ready");
      return;
    }
    bbs_request_in_flight_ = true;
    bbs_retry_gate_.markRequested(now().seconds(), *latest_scan_id_);
    std_msgs::msg::Bool notification;
    notification.data = true;
    request_bbs_pub_->publish(notification);
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    bbs_client_->async_send_request(
        request, [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture response) {
          bbs_request_in_flight_ = false;
          if (!response.get()->success) {
            RCLCPP_ERROR(get_logger(), "BBS recovery request failed: %s",
                         response.get()->message.c_str());
          }
        });
  }

  void publishMetric(
      const rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr& publisher,
      double value) {
    std_msgs::msg::Float32 message;
    message.data = static_cast<float>(value);
    publisher->publish(message);
  }

  void publishStatus(const builtin_interfaces::msg::Time& stamp) {
    const auto& current = state_machine_->status();
    // Edge-triggered: log once when entering the "waiting for yaw coverage"
    // condition, not on every scan while it persists.
    if (current.reason == RejectionReason::WAITING_FOR_YAW_COVERAGE) {
      if (last_logged_reason_ != RejectionReason::WAITING_FOR_YAW_COVERAGE) {
        RCLCPP_WARN(get_logger(),
                    "waiting for yaw coverage to complete initial localization: %s",
                    current.detail.c_str());
      }
    }
    last_logged_reason_ = current.reason;
    msg::LocalizationStatus message;
    message.stamp = stamp;
    message.state = static_cast<uint8_t>(current.state);
    message.reason = static_cast<uint16_t>(current.reason);
    message.consecutive_successes = current.consecutive_successes;
    message.consecutive_failures = current.consecutive_failures;
    message.has_trusted_correction = current.has_trusted_correction;
    message.has_provisional_candidate = current.has_provisional_candidate;
    message.map_verified = current.map_verified;
    message.database_file_hash_changed = database_file_hash_changed_;
    const auto& assembly = initial_assembler_->status();
    message.accumulated_frames =
        static_cast<std::uint32_t>(assembly.accumulated_frames);
    message.accumulated_points =
        static_cast<std::uint64_t>(assembly.accumulated_points);
    message.yaw_coverage_deg = assembly.yaw_coverage_rad * 180.0 / M_PI;
    message.provisional_age_sec =
        current.has_provisional_candidate && provisional_started_stamp_
        ? std::max(0.0, stampSeconds(stamp) - *provisional_started_stamp_)
        : 0.0;
    message.waiting_for_new_view = current.waiting_for_new_view;
    message.bbs_retry_cooldown_remaining_sec =
        bbs_retry_gate_.remaining(now().seconds());
    message.bbs_score = bbs_score_.value_or(0);
    message.bbs_hit_rate = bbs_hit_rate_.value_or(0.0);
    if (has_registration_result_) {
      message.fitness = last_registration_result_.fitness;
      message.inlier_ratio = last_registration_result_.inlier_ratio;
      message.correction_xy = last_registration_result_.correction_xy_m;
      message.correction_yaw_deg =
          last_registration_result_.correction_yaw_rad * 180.0 / M_PI;
      message.correspondences =
          static_cast<std::uint64_t>(last_registration_result_.correspondences);
      message.full6_condition_score =
          last_registration_result_.full6_condition_score;
      message.planar_condition_score =
          last_registration_result_.planar_condition_score;
      message.planar_lambda_min = last_registration_result_.planar_lambda_min;
      std::copy(last_registration_result_.full6_eigenvalues.begin(),
                last_registration_result_.full6_eigenvalues.end(),
                message.full6_eigenvalues.begin());
      std::copy(last_registration_result_.planar_eigenvalues.begin(),
                last_registration_result_.planar_eigenvalues.end(),
                message.planar_eigenvalues.begin());
    }
    message.low_confidence = current.low_confidence;
    message.validating_candidate = current.validating_candidate;
    message.detail = current.detail;
    status_pub_->publish(message);
  }

  std::string map_frame_, odom_frame_, body_frame_;
  std::string base_footprint_frame_, imu_topic_;
  // One FAST-LIO period plus margin. Extrapolation now runs from FAST-LIO's
  // latest sample, not from the ICP anchor, so this bounds how far past a 10 Hz
  // sample we are willing to guess -- not how long the anchor may be stale.
  static constexpr double kMaxExtrapolationSec = 0.2;
  // Two consecutive samples further apart than this are not a usable velocity
  // estimate; skip rather than divide by a gap that spans dropped frames.
  static constexpr double kMaxSampleGapSec = 0.3;
  // ...and no closer than this, or the divisor turns noise into a huge rate.
  static constexpr double kMinSampleGapSec = 0.02;
  static constexpr double kMaxPlausibleSpeed = 3.0;      // m/s
  static constexpr double kMaxPlausibleYawRate = 2.0;    // rad/s (~115 deg/s)
  // Well above one FAST-LIO period, well below any downstream TF buffer
  // ageing the edge out.
  static constexpr double kKeepAliveQuietSec = 0.5;
  // Grep this out of the built binary to prove which version is deployed.
  static constexpr const char* kBuildTag = "20260908-settle-convergence-and-single-tf-authority";
  std::string pcd_path_, manifest_path_, database_path_, bbs_service_;
  bool allow_unverified_map_{false};
  bool database_file_hash_changed_{false};
  bool publish_tf_{false};
  double tf_timeout_sec_{0.1};
  double max_scan_age_sec_{10.0};
  double scan_match_tolerance_sec_{0.02};
  double local_map_radius_{10.0};
  double local_map_z_min_{-3.0};
  double local_map_z_max_{3.2};
  double registration_rate_hz_{2.0};
  bool assembly_enabled_{true};
  bool imu_extrapolation_enabled_{false};
  // Touched only by onImu (its own executor thread).
  double last_published_sample_sec_{0.0};
  // Touched only by onImu (its own executor thread), so no lock needed.
  Pose prev_odom_pose_{Pose::Identity()};
  double prev_odom_sec_{0.0};
  bool prev_odom_valid_{false};
  Eigen::Vector3d odom_velocity_map_{Eigen::Vector3d::Zero()};
  double odom_yaw_rate_{0.0};
  bool odom_velocity_valid_{false};
  std::atomic<std::uint64_t> tf_extrapolated_{0};
  std::atomic<double> max_extrapolation_dt_{0.0};
  std::atomic<std::uint64_t> implausible_velocity_{0};
  bool icp_iteration_trace_{false};  // TEMP-ICP-TRACE
  bool profile_logging_enabled_{true};
  bool temporal_logging_enabled_{true};
  double max_interframe_translation_m_{0.3};
  double max_interframe_yaw_rad_{2.0 * M_PI / 180.0};
  double provisional_timeout_sec_{30.0};
  double bbs_candidate_validation_timeout_sec_{30.0};
  struct RefineProfile {
    double query_ms{0.0}, copy_ms{0.0}, publish_ms{0.0}, align_ms{0.0};
    double source_prep_ms{0.0}, target_prep_ms{0.0}, normals_ms{0.0};
    double kdtree_ms{0.0}, icp_ms{0.0}, total_ms{0.0}, max_total_ms{0.0};
    std::size_t source_points{0}, target_points{0};
    int iterations{0};
    unsigned samples{0};
    double first_sample_sec{0.0};
  } refine_profile_;
  static constexpr unsigned kRefineProfileSamples = 10;
  static constexpr double kRefineProfileMaxWaitSec = 5.0;
  double tf_publish_rate_hz_{100.0};
  double tf_keepalive_rate_hz_{10.0};
  double bbs_retry_cooldown_sec_{5.0};
  double min_bbs_hit_rate_{0.55};
  double bbs_metric_max_age_sec_{2.0};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::thread tf_keepalive_thread_;
  std::atomic<bool> tf_keepalive_stop_{false};
  // Dead-reckoning fast path (IMU + /Odometry twist), kept off the node's
  // default executor so onScan's ICP cannot starve it.
  rclcpp::CallbackGroup::SharedPtr fast_path_group_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> fast_path_executor_;
  std::thread fast_path_thread_;
  std::unique_ptr<LocalizationStateMachine> state_machine_;
  std::unique_ptr<TrackingMapCorrectionPolicy> tracking_policy_;
  std::unique_ptr<RegistrationBackend> registration_backend_;
  std::unique_ptr<MapManager> map_manager_;
  std::unique_ptr<InitialScanAssembler> initial_assembler_;
  BbsRetryGate bbs_retry_gate_;
  std::optional<Pose> bbs_map_to_body_;
  std::optional<Pose> bbs_camera_init_to_body_;
  std::optional<std::int64_t> bbs_stamp_ns_;
  std::optional<std::int64_t> last_bbs_candidate_stale_stamp_ns_;
  // Background validation of a new BBS candidate while a trusted anchor
  // already exists (see LocalizationStateMachine::bbsCandidateReceived()).
  // Kept fully separate from provisional_map_to_camera_init_/
  // trusted_map_to_camera_init_ so the main TRACKING pipeline and its TF are
  // never affected while this validates.
  std::optional<Pose> bbs_candidate_map_to_camera_init_;
  std::optional<Pose> bbs_candidate_latest_correction_;
  std::optional<double> bbs_candidate_started_sec_;
  std::optional<double> last_candidate_registration_stamp_;
  std::optional<Pose> provisional_map_to_camera_init_;
  std::optional<Pose> trusted_map_to_camera_init_;
  // Guards trusted_map_to_camera_init_ against the data race between the
  // scan-processing thread (rclcpp::spin, writes it) and tf_keepalive_thread_
  // (plain std::thread, reads it independently at its own cadence).
  mutable std::mutex trusted_pose_mutex_;
  // The single published edge, map->base_footprint, plus the inputs used to
  // dead-reckon it forward between ICP results. Written by the spin thread
  // (updateBaseFootprintAnchor / the /Odometry callback) and read by onImu and
  // the keepalive thread, all under anchor_mutex_.
  std::optional<Eigen::Isometry3d> trusted_map_to_base_footprint_;
  rclcpp::Time trusted_stamp_{0, 0, RCL_ROS_TIME};
  std::mutex anchor_mutex_;
  Pose trusted_map_to_camera_init_snapshot_{Pose::Identity()};
  std::atomic<std::uint64_t> tf_from_live_odometry_{0};
  geometry_msgs::msg::Twist last_twist_;
  // Stamp (seconds) of the most recent TF broadcast, used only to let the
  // keepalive thread stay out of onImu's way. Atomic so neither path needs a
  // lock for it.
  std::atomic<double> last_tf_broadcast_sec_{0.0};
  // 2026-08-12: separate monotonic-timestamp tracker for the new
  // map->camera_init edge (see publishCameraInitTransform()).
  std::atomic<double> last_camera_init_broadcast_sec_{0.0};
  std::atomic<double> last_imu_tf_stamp_sec_{0.0};
  // Diagnostic counters only; never read by control flow. Relaxed is enough:
  // they are monotonic tallies printed by the keepalive thread, not a happens-
  // before edge for anything.
  std::atomic<std::uint64_t> imu_messages_seen_{0};
  std::atomic<std::uint64_t> tf_from_imu_{0};
  std::atomic<std::uint64_t> tf_from_keepalive_{0};
  std::atomic<bool> anchor_present_{false};
  // False until the first accepted TRACKING frame establishes (or a
  // re-localization re-establishes) the trusted correction directly. While
  // false, the next TRACKING acceptance sets the anchor outright; afterwards the
  // conservative TrackingMapCorrectionPolicy governs every update.
  bool tracking_anchor_established_{false};
  // Phase-1 (2026-08-12): true once the cold-start confirmation has handed
  // continuous tracking to RTAB-Map via initialpose. Checked at the top of
  // onScan/onImu/onBbsCandidate/publishTfKeepAlive so the node goes dormant
  // instead of exiting -- the process and its state machine are kept alive
  // on purpose in case a future phase adds an automatic re-init trigger.
  // Written once from the onScan/refine call chain (main spin thread); read
  // from the fast_path executor thread (onImu) and the plain keepalive
  // thread, same relaxed-atomic discipline as anchor_present_.
  std::atomic<bool> handed_off_{false};
  // Expected-yaw gate (2026-08-18): operator-supplied believed heading in
  // degrees (NaN = gate disabled) and the tolerance in degrees.
  double expected_yaw_deg_{std::numeric_limits<double>::quiet_NaN()};
  double expected_yaw_tolerance_deg_{15.0};
  // TF_DIAG keepalive diagnostics are noisy (2 s cadence) and were drowning
  // out the INFO initial-pose / handoff messages during cold-start tuning,
  // so they are gated off by default behind pcd_tf_diag_enabled.
  bool tf_diag_enabled_{false};
  // 2026-08-18 settle-before-handoff: hold the handoff until the body_zup yaw
  // rate stays below kHandoffSettleMaxYawRate for kHandoffSettleMinFrames scans.
  static constexpr double kHandoffSettleMaxYawRate = 0.035;  // rad/s (~2 deg/s)
  static constexpr int kHandoffSettleMinFrames = 5;  // ~0.5 s at 10 Hz
  // P1-7: cap how long the settle gate may withhold the handoff. The body_zup
  // yaw on a legged robot never really sits still long enough to stay under
  // kHandoffSettleMaxYawRate, so without this the gate blocks /initialpose
  // forever even though the ICP-confirmed correction is already reliable and
  // RTAB-Map re-corrects after receiving the initialpose anyway.
  static constexpr double kHandoffSettleTimeoutSec = 15.0;
  // The ICP correction must be this close to the trusted anchor (residual
  // delta_xy) before the settle gate hands off. Without it the first cold-start
  // confirmation (observed ~0.24 m biased on the robot) is passed straight to
  // RTAB-Map as the initialpose, and base_footprint/body_zup then diverge by
  // that bias even though RTAB-Map keeps re-correcting map->camera_init.
  static constexpr double kHandoffSettleMaxResidualM = 0.05;
  bool handoff_waiting_for_settle_{false};
  std::optional<Pose> handoff_settle_map_to_camera_init_;
  double handoff_settle_last_yaw_{0.0};
  double handoff_settle_last_stamp_{0.0};
  double handoff_settle_start_stamp_{0.0};
  double handoff_settle_last_delta_xy_{1e9};
  int handoff_settle_stable_{0};
  std::optional<double> last_registration_stamp_;
  std::optional<double> provisional_started_stamp_;
  std::optional<double> provisional_progress_stamp_;
  std::optional<std::uint64_t> latest_scan_id_;
  std::optional<std::int32_t> bbs_score_;
  std::optional<double> bbs_hit_rate_;
  std::optional<double> bbs_metric_received_sec_;
  RegistrationResult last_registration_result_;
  bool has_registration_result_{false};
  RejectionReason last_logged_reason_{RejectionReason::NONE};
  bool bbs_request_in_flight_{false};
  std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> scans_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr bbs_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr bbs_score_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr bbs_hit_rate_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr bbs_client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<msg::LocalizationStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr fitness_pub_, inlier_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_map_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr request_bbs_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initialpose_pub_;
  // 2026-09-10 waist scan: C++ side only sends correlated String requests and
  // consumes the String status. All aimdk_msgs/motion control lives in the
  // Python helper node (waist_scan_helper.py).
  bool waist_scan_enabled_{false};
  double waist_scan_result_timeout_sec_{60.0};
  WaistScanGate waist_scan_gate_{false};
  std::optional<double> waist_scan_request_sent_sec_;
  bool waist_scan_retry_pending_{false};
  std::atomic<bool> localization_aborted_{false};
  std::atomic<bool> abort_watcher_stop_{false};
  std::thread abort_watcher_thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr waist_scan_request_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr waist_scan_status_sub_;
};

}  // namespace fastlio_pcd_localization

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<fastlio_pcd_localization::FastlioPcdLocalizer>();
  rclcpp::spin(node);
  const bool waist_failure = node->waistFailureExit();
  node.reset();
  rclcpp::shutdown();
  // A terminal waist-scan failure must stop the localization chain, so it is
  // reported as a non-zero exit; a normal handoff/shutdown stays 0.
  return waist_failure ? 2 : 0;
}
