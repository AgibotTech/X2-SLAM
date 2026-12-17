#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace fastlio_pcd_localization {

// T_A_B transforms coordinates expressed in B into A.
using Pose = Eigen::Isometry3d;

enum class RejectionReason : uint16_t {
  NONE = 0,
  MAP_NOT_LOADED = 1,
  SCAN_NOT_RECEIVED = 2,
  BBS_CANDIDATE_REQUIRED = 3,
  TF_MISSING = 4,
  STAMP_EXPIRED = 5,
  BACKEND_UNAVAILABLE = 6,
  REGISTRATION_REJECTED = 7,
  FITNESS_REJECTED = 8,
  INLIER_RATIO_REJECTED = 9,
  DEGENERATE = 10,
  TRANSLATION_JUMP = 11,
  YAW_JUMP = 12,
  TEMPORAL_INCONSISTENCY = 13,
  MAP_OUTSIDE_COVERAGE = 14,
  LOCAL_MAP_TOO_SPARSE = 15,
  MAP_MANIFEST_INVALID = 16,
  DEGRADED_FROZEN = 17,
  WAITING_FOR_YAW_COVERAGE = 18,
  INSUFFICIENT_POINTS = 19,
  EXCESSIVE_TRANSLATION = 20,
  PLANAR_DEGENERACY = 21,
  REGISTRATION_RESIDUAL_REJECTED = 22,
  PROVISIONAL_TIMEOUT = 23,
  BBS_CANDIDATE_REJECTED = 24,
  // Residuals are bad but ICP still agrees with the FAST-LIO prediction to
  // within the tracking tolerance: the scan cannot be matched to the map, yet
  // the pose is not being disputed. That is what a stale map looks like (props
  // moved, furniture rearranged), and relocalizing against the same stale map
  // cannot fix it.
  MAP_MISMATCH_SUSPECTED = 25
};

// Why the SE(2) point-to-plane loop stopped. RegistrationResult::converged only
// records "at least one update was applied", so it cannot distinguish a solver
// that actually settled from one that ran out of iterations -- and the
// too-few-correspondences break reports converged=true as well. Observation
// only: nothing in the state machine or the node's control flow reads it.
//
// PERMANENT. This is not part of the TEMP-ICP-TRACE probe below: it costs one
// enum assignment, and without it "the solver never converges" is invisible to
// everything upstream.
enum class IcpExitReason : uint8_t {
  UNKNOWN = 0,
  CONVERGED = 1,             // increment fell below the convergence thresholds
  ITERATION_LIMIT = 2,       // ran out of maximum_iterations
  TOO_FEW_CORRESPONDENCES = 3,
  SOLVER_FAILED = 4,         // LDLT decomposition reported failure
  NON_FINITE_DELTA = 5,
  COST_PLATEAU = 6,          // point-to-plane cost stopped improving materially
};

// TEMP-ICP-TRACE: one-shot convergence investigation, delete the whole probe
// once the cause is pinned down. Grep TEMP-ICP-TRACE for every site.
//
// One row per ICP iteration, recorded only when
// RegistrationConfig::collect_iteration_trace is set. Raw values are the solver
// output before the per-iteration step clamp; applied values are after it.
struct IcpIterationTrace {
  int iteration{0};
  double raw_dx{0.0};
  double raw_dy{0.0};
  double raw_dyaw{0.0};
  double clamp_scale{1.0};
  double applied_dx{0.0};
  double applied_dy{0.0};
  double applied_dyaw{0.0};
  std::size_t correspondences{0};
  // Mean squared point-to-plane residual at the pose this iteration started
  // from, i.e. the cost the increment below was computed to reduce.
  double mean_squared_error{0.0};
  // Smallest eigenvalue of the per-correspondence-averaged 3x3 Gauss-Newton
  // Hessian used for this solve. Not directly comparable to
  // RegistrationResult::planar_lambda_min, which scales its yaw column by
  // rotation_scale_m; this one is unscaled.
  double hessian_lambda_min{0.0};
};

struct RegistrationResult {
  bool converged{false};
  bool accepted{false};
  Pose pose_map_body{Pose::Identity()};
  double fitness{0.0};
  double inlier_ratio{0.0};
  // Compatibility alias for planar_condition_score.
  double degeneracy_score{0.0};
  double full6_condition_score{0.0};
  double planar_condition_score{0.0};
  double planar_lambda_min{0.0};
  std::array<double, 6> full6_eigenvalues{};
  std::array<double, 3> planar_eigenvalues{};
  double elapsed_ms{0.0};
  // Per-stage timings, filled by the backend. Diagnostics only: nothing in the
  // state machine or the node's control flow reads these.
  double source_prep_ms{0.0};
  double target_prep_ms{0.0};
  double normals_ms{0.0};
  double kdtree_ms{0.0};
  double icp_ms{0.0};
  int iterations_run{0};
  // Observation only, same contract as the timings above. PERMANENT.
  IcpExitReason exit_reason{IcpExitReason::UNKNOWN};
  // TEMP-ICP-TRACE
  std::vector<IcpIterationTrace> iteration_trace;
  double correction_xy_m{0.0};
  double correction_yaw_rad{0.0};
  std::size_t source_points{0};
  // Source points removed because they fall outside the local target volume,
  // i.e. beyond anything the map was asked to supply. Excluded from
  // source_points, so inlier_ratio measures alignment rather than sightline
  // length. Diagnostics/observation only.
  std::size_t source_points_outside_local_map{0};
  double local_map_radius_m{0.0};
  std::size_t target_points{0};
  std::size_t inliers{0};
  std::size_t correspondences{0};
  // Temporal-consistency gate inputs, filled whenever the gate actually ran
  // (interframe_dt_sec > 0). Recorded on PASS as well as on trip, because the
  // passing distribution is what says whether the fixed budget is the right
  // size. Diagnostics/observation only.
  double interframe_dt_sec{0.0};
  double interframe_translation_m{0.0};
  double interframe_yaw_rad{0.0};
  RejectionReason rejection_reason{RejectionReason::NONE};
  std::string detail;
};

class RegistrationBackend {
 public:
  virtual ~RegistrationBackend() = default;
  virtual RegistrationResult align(const sensor_msgs::msg::PointCloud2& source_body_zup,
                                   const sensor_msgs::msg::PointCloud2& target_map,
                                   const Pose& initial_map_body) const = 0;
};

struct MapBounds {
  Eigen::Vector3d min{Eigen::Vector3d::Zero()};
  Eigen::Vector3d max{Eigen::Vector3d::Zero()};
};

struct MapLoadStatus {
  bool loaded{false};
  bool verified{false};
  // Audit-only: the current RTAB-Map DB file differs from the optional
  // manifest record. It does not invalidate a PCD localization map.
  bool database_file_hash_changed{false};
  std::string version;
  std::string detail;
};

struct LocalMapResult {
  std::shared_ptr<const sensor_msgs::msg::PointCloud2> cloud;
  bool center_inside_bounds{false};
  bool center_inside_coverage{false};
  bool touches_map_edge{false};
  bool enough_points{false};
  std::size_t candidate_points{0};
  std::size_t retained_points{0};
  std::string map_version;
};

class MapManager {
 public:
  virtual ~MapManager() = default;
  virtual MapLoadStatus load(const std::string& pcd_path,
                             const std::string& manifest_path,
                             const std::string& database_path,
                             bool allow_unverified) = 0;
  virtual LocalMapResult getLocalMap(const Eigen::Vector3d& center_map,
                                    double xy_radius,
                                    double z_min_map,
                                    double z_max_map) const = 0;
  virtual MapBounds getMapBounds() const = 0;
  virtual std::string getVersionOrHash() const = 0;
  virtual std::size_t pointCount() const = 0;
};

inline Pose mapCameraInitCorrection(const Pose& pose_map_body,
                                    const Pose& pose_camera_init_body_at_scan_stamp) {
  return pose_map_body * pose_camera_init_body_at_scan_stamp.inverse();
}

}  // namespace fastlio_pcd_localization
