#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_set>
#include <Eigen/Geometry>
#include "fastlio_pcd_localization/interfaces.hpp"

namespace fastlio_pcd_localization {

enum class State : uint8_t {
  WAITING_FOR_MAP = 0, WAITING_FOR_SCAN = 1, GLOBAL_RELOCALIZING = 2,
  PROVISIONAL = 3, LOCAL_REFINING = 4, TRACKING = 5, DEGRADED = 6
};

struct StateMachineConfig {
  uint32_t confirmation_count{3};
  uint32_t failure_count_to_degraded{3};
  double max_fitness{0.020};
  double min_inlier_ratio{0.85};
  double max_planar_condition_score{60.0};
  double strong_planar_lambda_min{0.07};
  double hard_planar_lambda_min{0.02};
  // Below this lambda_min the SE(2) normal equations are too weakly constrained
  // for fitness/inlier_ratio to be evidence about the POSE rather than about the
  // GEOMETRY, so those gates are skipped and the frame is classified on geometry
  // instead. Frames in this band never count toward failure_count_to_degraded.
  double weak_geometry_lambda_min{0.07};
  double max_correction_xy_m{0.75};
  double max_correction_yaw_rad{0.4363323129985824};
  double max_interframe_translation_m{0.15};
  double max_interframe_yaw_rad{0.03490658503988659};
  double tracking_degraded_max_correction_xy_m{0.3};
  double tracking_degraded_max_correction_yaw_rad{0.08726646259971647};
};

struct StatusSnapshot {
  State state{State::WAITING_FOR_MAP};
  RejectionReason reason{RejectionReason::MAP_NOT_LOADED};
  uint32_t consecutive_successes{0};
  uint32_t consecutive_failures{0};
  bool has_trusted_correction{false};
  bool has_provisional_candidate{false};
  bool waiting_for_new_view{false};
  bool map_verified{false};
  bool low_confidence{false};
  // True while a freshly-received BBS candidate is being validated against a
  // trusted anchor that already exists. TRACKING and the trusted anchor are
  // never disturbed while this is true; see bbsCandidateReceived().
  bool validating_candidate{false};
  // True for exactly one processRegistration() call: the candidate has
  // reached `confirmation_count` independent confirmations and the node
  // should promote it, then call candidateValidationConfirmed().
  bool candidate_ready_to_promote{false};
  std::string detail;
};

Eigen::Isometry3d predictMapToBody(const Eigen::Isometry3d& map_to_camera_init,
                                   const Eigen::Isometry3d& camera_init_to_body);
Eigen::Isometry3d measureMapToCameraInit(const Eigen::Isometry3d& map_to_body_measurement,
                                        const Eigen::Isometry3d& camera_init_to_body_at_scan);
double yawOf(const Eigen::Isometry3d& transform);
double normalizedAngle(double angle);

// Planar (SE(2)) difference between two map->camera_init corrections. The
// tracking policy compares corrections, never robot body poses: while the robot
// drives, camera_init->body and map->body both move, but a correct global
// correction map->camera_init stays roughly constant.
double se2TranslationDeltaXy(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b);
double se2YawDelta(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b);

// Conservative pose blend: translation is linearly interpolated, rotation is a
// quaternion slerp. Never averages raw matrix elements.
Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d& from,
                                  const Eigen::Isometry3d& to, double alpha);

class LocalizationStateMachine {
 public:
  explicit LocalizationStateMachine(StateMachineConfig config = {});
  void mapLoaded(bool verified = true, const std::string& detail = "manifest verified");
  void waitForScan(RejectionReason reason, const std::string& detail);
  void scanSeen();
  // If no trusted anchor exists yet, starts the original strict
  // PROVISIONAL/LOCAL_REFINING re-localization flow (unchanged). If a
  // trusted anchor already exists, the candidate is instead validated in the
  // background via processRegistration()/candidateValidationRejected()/
  // candidateValidationTimedOut(): TRACKING, the trusted anchor, and the
  // published TF are never disturbed while validating.
  void bbsCandidateReceived();
  void holdProvisional(RejectionReason reason, const std::string& detail);
  void waitForYawCoverage(const std::string& detail);
  void provisionalTimedOut(const std::string& detail);
  void rejectInput(RejectionReason reason, const std::string& detail);
  bool processRegistration(RegistrationResult& result,
                           const Eigen::Isometry3d& initial_guess,
                           const Eigen::Isometry3d& map_to_camera_init_measurement,
                           std::uint64_t observation_id,
                           std::uint64_t source_id = 0);
  // The candidate-validation path. Unlike processRegistration (which is the
  // main TRACKING gate and must never be routed here), this is called
  // explicitly by the node when it wants to validate a BBS candidate against
  // the local map. It shares no entry point with the main pipeline so that a
  // validating candidate can never short-circuit the safety gates.
  bool processCandidateValidation(RegistrationResult& result,
                                  const Eigen::Isometry3d& initial_guess,
                                  std::uint64_t observation_id);
  // A single frame of an in-progress candidate validation failed its quality
  // gates: drop the candidate. TRACKING and the trusted anchor are untouched.
  void candidateValidationRejected(RejectionReason reason, const std::string& detail);
  // The node's own timeout elapsed before the candidate reached
  // confirmation_count confirmations: drop it the same way.
  void candidateValidationTimedOut(const std::string& detail);
  // The node has read candidate_ready_to_promote, swapped in the new trusted
  // anchor itself, and is done: reset internal validation bookkeeping.
  void candidateValidationConfirmed();
  const StatusSnapshot& status() const { return status_; }

 private:
  void fail(RejectionReason reason, const std::string& detail);
  // force_degrade=true drops straight to DEGRADED (terminal cases such as a
  // provisional timeout). false spends one unit of the failure_count_to_degraded
  // budget instead, so a candidate whose first attempts ran against a sparse
  // single scan gets to retry once the assembly window has more yaw coverage.
  void rejectProvisional(RejectionReason reason, const std::string& detail,
                         bool force_degrade = true);
  StateMachineConfig config_;
  StatusSnapshot status_;
  std::optional<Eigen::Isometry3d> last_accepted_pose_;
  std::optional<std::uint64_t> last_accepted_observation_id_;
  std::unordered_set<std::uint64_t> accepted_observation_ids_;
  std::unordered_set<std::uint64_t> accepted_source_ids_;
  bool validating_candidate_{false};
  uint32_t candidate_confirmations_{0};
  std::unordered_set<std::uint64_t> candidate_observation_ids_;
};

// Tunables for the TRACKING-phase conservative map->camera_init correction.
struct TrackingUpdateConfig {
  bool enabled{true};
  double alpha{0.08};
  double deadband_xy_m{0.02};
  double deadband_yaw_rad{0.0087};
  uint32_t confirm_frames{3};
  double consistency_xy_m{0.03};
  double consistency_yaw_rad{0.01745};
  double max_fitness{0.012};
  double min_inlier_ratio{0.90};
  double min_lambda{0.07};
};

// One accepted ICP registration expressed as a global correction candidate.
// The correction is T_map_camera_init, not the robot body pose.
struct TrackingMeasurement {
  Eigen::Isometry3d correction{Eigen::Isometry3d::Identity()};
  double fitness{0.0};
  double inlier_ratio{0.0};
  double planar_lambda_min{0.0};
  bool low_confidence{false};
  std::uint64_t scan_stamp{0};
};

enum class TrackingUpdateDecision : uint8_t {
  DISABLED = 0,        // feature off: keep the initialization-time trusted TF
  NO_TRUSTED_YET = 1,  // no trusted correction exists to refine against
  DEADBAND = 2,        // within deadband: treated as noise, pending cleared
  QUALITY_REJECTED = 3,// not eligible as a candidate (quality/degeneracy/low-conf)
  PENDING = 4,         // eligible candidate accumulating toward confirmation
  INCONSISTENT = 5,    // candidate disagreed with pending; pending restarted
  CONFIRMED_UPDATED = 6// confirmed by N consistent frames; C_trusted slerp-updated
};

// Decides whether, during TRACKING, an accepted ICP correction should slowly
// nudge the trusted map->camera_init anchor. It never bypasses the state
// machine's safety gates: only registrations already accepted (and not low
// confidence / degraded) are ever offered here. Pure and unit-testable; owns no
// ROS state and no copy of the trusted correction (the node holds that).
class TrackingMapCorrectionPolicy {
 public:
  struct Outcome {
    TrackingUpdateDecision decision{TrackingUpdateDecision::PENDING};
    Eigen::Isometry3d updated_trusted{Eigen::Isometry3d::Identity()};
    double delta_xy_m{0.0};
    double delta_yaw_rad{0.0};
    std::uint32_t pending_count{0};
    std::string detail;
  };

  explicit TrackingMapCorrectionPolicy(TrackingUpdateConfig config = {});
  void setConfig(const TrackingUpdateConfig& config) { config_ = config; }
  const TrackingUpdateConfig& config() const { return config_; }

  // Drop any partially accumulated candidate. Call on registration failure,
  // DEGRADED, a new BBS candidate, provisional timeout, or fresh establishment.
  void clearPending();
  bool hasPending() const { return pending_.has_value(); }
  std::uint32_t pendingCount() const {
    return pending_ ? static_cast<std::uint32_t>(pending_->stamps.size()) : 0U;
  }

  // Given the currently trusted correction and a fresh accepted measurement,
  // decide whether to fuse. On CONFIRMED_UPDATED, Outcome.updated_trusted holds
  // the new trusted correction; otherwise it echoes `trusted` unchanged.
  Outcome evaluate(const Eigen::Isometry3d& trusted,
                   const TrackingMeasurement& measurement);

 private:
  struct Pending {
    Eigen::Isometry3d reference{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d latest{Eigen::Isometry3d::Identity()};
    std::unordered_set<std::uint64_t> stamps;
  };
  void startPending(const TrackingMeasurement& measurement);
  TrackingUpdateConfig config_;
  std::optional<Pending> pending_;
};

class BbsRetryGate {
 public:
  explicit BbsRetryGate(double cooldown_sec) : cooldown_sec_(cooldown_sec) {}
  bool canRequest(double now_sec, std::uint64_t scan_id) const;
  void markRequested(double now_sec, std::uint64_t scan_id);
  double remaining(double now_sec) const;

 private:
  double cooldown_sec_{0.0};
  std::optional<double> last_request_sec_;
  std::optional<std::uint64_t> last_request_scan_id_;
};

}  // namespace fastlio_pcd_localization
