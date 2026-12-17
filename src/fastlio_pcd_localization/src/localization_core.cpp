#include "fastlio_pcd_localization/localization_core.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace fastlio_pcd_localization {

Eigen::Isometry3d predictMapToBody(const Eigen::Isometry3d& map_to_camera_init,
                                   const Eigen::Isometry3d& camera_init_to_body) {
  return map_to_camera_init * camera_init_to_body;
}

Eigen::Isometry3d measureMapToCameraInit(
    const Eigen::Isometry3d& map_to_body_measurement,
    const Eigen::Isometry3d& camera_init_to_body_at_scan) {
  return mapCameraInitCorrection(map_to_body_measurement,
                                 camera_init_to_body_at_scan);
}

double yawOf(const Eigen::Isometry3d& transform) {
  return std::atan2(transform.linear()(1, 0), transform.linear()(0, 0));
}

double normalizedAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

double se2TranslationDeltaXy(const Eigen::Isometry3d& a,
                             const Eigen::Isometry3d& b) {
  return std::hypot(a.translation().x() - b.translation().x(),
                    a.translation().y() - b.translation().y());
}

double se2YawDelta(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return std::abs(normalizedAngle(yawOf(a) - yawOf(b)));
}

Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d& from,
                                  const Eigen::Isometry3d& to, double alpha) {
  const double t = std::clamp(alpha, 0.0, 1.0);
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() =
      (1.0 - t) * from.translation() + t * to.translation();
  Eigen::Quaterniond q_from(from.linear());
  Eigen::Quaterniond q_to(to.linear());
  q_from.normalize();
  q_to.normalize();
  result.linear() = q_from.slerp(t, q_to).normalized().toRotationMatrix();
  return result;
}

TrackingMapCorrectionPolicy::TrackingMapCorrectionPolicy(
    TrackingUpdateConfig config)
    : config_(std::move(config)) {}

void TrackingMapCorrectionPolicy::clearPending() { pending_.reset(); }

void TrackingMapCorrectionPolicy::startPending(
    const TrackingMeasurement& measurement) {
  Pending pending;
  pending.reference = measurement.correction;
  pending.latest = measurement.correction;
  pending.stamps.insert(measurement.scan_stamp);
  pending_ = std::move(pending);
}

TrackingMapCorrectionPolicy::Outcome TrackingMapCorrectionPolicy::evaluate(
    const Eigen::Isometry3d& trusted, const TrackingMeasurement& measurement) {
  Outcome outcome;
  outcome.updated_trusted = trusted;

  if (!config_.enabled) {
    outcome.decision = TrackingUpdateDecision::DISABLED;
    outcome.detail = "tracking map correction disabled; trusted TF frozen";
    return outcome;
  }

  outcome.delta_xy_m = se2TranslationDeltaXy(measurement.correction, trusted);
  outcome.delta_yaw_rad = se2YawDelta(measurement.correction, trusted);

  // A correction within the deadband is indistinguishable from ICP noise. It
  // must never accumulate a candidate; drop any pending progress and hold.
  if (outcome.delta_xy_m < config_.deadband_xy_m &&
      outcome.delta_yaw_rad < config_.deadband_yaw_rad) {
    clearPending();
    outcome.decision = TrackingUpdateDecision::DEADBAND;
    outcome.detail = "correction within deadband; treated as noise";
    return outcome;
  }

  // Only high-confidence, well-conditioned registrations may seed a candidate.
  const bool eligible =
      std::isfinite(measurement.fitness) &&
      measurement.fitness <= config_.max_fitness &&
      std::isfinite(measurement.inlier_ratio) &&
      measurement.inlier_ratio >= config_.min_inlier_ratio &&
      std::isfinite(measurement.planar_lambda_min) &&
      measurement.planar_lambda_min >= config_.min_lambda &&
      !measurement.low_confidence;
  if (!eligible) {
    clearPending();
    outcome.decision = TrackingUpdateDecision::QUALITY_REJECTED;
    outcome.detail =
        "correction exceeds deadband but is not a trustworthy update candidate";
    return outcome;
  }

  if (!pending_) {
    startPending(measurement);
    outcome.pending_count = pendingCount();
    // Fall through to the confirmation check instead of returning: with
    // confirm_frames == 1 the very first measurement is already enough, and
    // returning here would silently make the effective requirement two frames.
    if (outcome.pending_count >= config_.confirm_frames) {
      outcome.updated_trusted =
          interpolatePose(trusted, pending_->latest, config_.alpha);
      clearPending();
      outcome.decision = TrackingUpdateDecision::CONFIRMED_UPDATED;
      outcome.detail = "confirmed on first candidate; slerp-updated trusted";
      return outcome;
    }
    outcome.decision = TrackingUpdateDecision::PENDING;
    outcome.detail = "started map correction candidate";
    return outcome;
  }

  // Candidates must agree with each other (relative map->camera_init), else the
  // apparent shift is not yet a coherent global correction.
  const double consistency_xy =
      se2TranslationDeltaXy(measurement.correction, pending_->reference);
  const double consistency_yaw =
      se2YawDelta(measurement.correction, pending_->reference);
  if (consistency_xy > config_.consistency_xy_m ||
      consistency_yaw > config_.consistency_yaw_rad) {
    startPending(measurement);
    outcome.decision = TrackingUpdateDecision::INCONSISTENT;
    outcome.pending_count = pendingCount();
    outcome.detail = "candidate inconsistent with pending; restarted candidate";
    return outcome;
  }

  // Consistent: count only distinct scan timestamps toward confirmation so a
  // single frame replayed cannot forge agreement.
  if (pending_->stamps.insert(measurement.scan_stamp).second) {
    pending_->latest = measurement.correction;
  }
  outcome.pending_count = pendingCount();

  if (outcome.pending_count >= config_.confirm_frames) {
    outcome.updated_trusted =
        interpolatePose(trusted, pending_->latest, config_.alpha);
    clearPending();
    outcome.decision = TrackingUpdateDecision::CONFIRMED_UPDATED;
    outcome.detail = "confirmed by consistent candidates; slerp-updated trusted";
    return outcome;
  }

  outcome.decision = TrackingUpdateDecision::PENDING;
  outcome.detail = "accumulating consistent map correction candidate";
  return outcome;
}

LocalizationStateMachine::LocalizationStateMachine(StateMachineConfig config)
    : config_(std::move(config)) {}

void LocalizationStateMachine::mapLoaded(bool verified, const std::string& detail) {
  status_.state = State::WAITING_FOR_SCAN;
  status_.reason = RejectionReason::SCAN_NOT_RECEIVED;
  status_.map_verified = verified;
  status_.detail = detail + "; waiting for timestamped scan";
}

void LocalizationStateMachine::waitForScan(RejectionReason reason,
                                           const std::string& detail) {
  if (status_.state != State::WAITING_FOR_SCAN) return;
  status_.reason = reason;
  status_.detail = detail;
}

void LocalizationStateMachine::scanSeen() {
  if (status_.state == State::WAITING_FOR_SCAN) {
    status_.state = State::GLOBAL_RELOCALIZING;
    status_.reason = RejectionReason::BBS_CANDIDATE_REQUIRED;
    status_.detail = "scan and timestamped TF available; waiting for BBS candidate";
  }
}

void LocalizationStateMachine::bbsCandidateReceived() {
  if (status_.state == State::WAITING_FOR_MAP) return;
  if (status_.has_trusted_correction) {
    // A trusted anchor already exists: this candidate can only be a
    // background validation. TRACKING and the trusted map->camera_init (and
    // therefore its TF) are never disturbed while validating; only
    // confirmation_count independent, consistent confirmations promote it.
    validating_candidate_ = true;
    candidate_confirmations_ = 0;
    candidate_observation_ids_.clear();
    status_.validating_candidate = true;
    status_.candidate_ready_to_promote = false;
    status_.reason = RejectionReason::NONE;
    status_.detail =
        "validating new BBS candidate against trusted anchor; TRACKING unaffected";
    return;
  }
  status_.state = State::PROVISIONAL;
  status_.reason = RejectionReason::NONE;
  status_.consecutive_successes = 0;
  status_.consecutive_failures = 0;
  status_.has_provisional_candidate = true;
  status_.waiting_for_new_view = false;
  status_.detail = "BBS candidate retained provisionally; starting SE(2) refinement";
  last_accepted_pose_.reset();
  last_accepted_observation_id_.reset();
  accepted_observation_ids_.clear();
  accepted_source_ids_.clear();
}

void LocalizationStateMachine::holdProvisional(
    RejectionReason reason, const std::string& detail) {
  if (!status_.has_provisional_candidate || status_.state == State::TRACKING) return;
  status_.state = State::PROVISIONAL;
  status_.reason = reason;
  status_.waiting_for_new_view = true;
  status_.detail = detail;
}

void LocalizationStateMachine::waitForYawCoverage(const std::string& detail) {
  holdProvisional(RejectionReason::WAITING_FOR_YAW_COVERAGE, detail);
}

void LocalizationStateMachine::provisionalTimedOut(const std::string& detail) {
  if (!status_.has_provisional_candidate) return;
  rejectProvisional(RejectionReason::PROVISIONAL_TIMEOUT, detail);
}

void LocalizationStateMachine::rejectInput(RejectionReason reason,
                                           const std::string& detail) {
  fail(reason, detail);
}

void LocalizationStateMachine::fail(RejectionReason reason,
                                    const std::string& detail) {
  status_.reason = reason;
  status_.detail = detail;
  status_.consecutive_successes = 0;

  // Once a trusted map->camera_init anchor exists, transient/environmental
  // rejections must only drop this one frame: geometric degeneracy (weak
  // planar constraint, repeated/stationary yaw), and TF that briefly went
  // missing or aged out of the buffer, do not mean the anchor is wrong. They
  // must never demote TRACKING, clear the anchor, stop publishing its TF, or
  // request a BBS recovery.
  //
  // TEMPORAL_INCONSISTENCY joined this list on 2026-08-10 after measuring what
  // it actually fires on. Across 37 gate evaluations the passing deltas ran to
  // 0.1442 m and the tripping ones started at 0.1378 m -- one continuous
  // distribution with no gap, so the 0.15 m budget is clipping the tail of
  // normal measurement noise in weakly constrained geometry, not detecting a
  // distinct failure. Re-scaling the budget by elapsed time was tested against
  // the same data and does not separate them either (pass rates 0.000-0.191
  // m/s vs trip rates 0.032-0.249 m/s, fully overlapping). Treating a
  // tail-clip as a hard failure is what produced a 23 s cycle of
  // DEGRADED -> 3D-BBS -> anchor rebuilt, over and over.
  //
  // A pose that is genuinely wrong still fails earlier, at max_correction_xy_m
  // against the anchored prediction; this gate only ever compared one
  // measurement to the previous one.
  const bool is_soft_while_trusted =
      status_.has_trusted_correction &&
      (reason == RejectionReason::PLANAR_DEGENERACY ||
       reason == RejectionReason::TEMPORAL_INCONSISTENCY ||
       reason == RejectionReason::STAMP_EXPIRED ||
       reason == RejectionReason::TF_MISSING ||
       reason == RejectionReason::WAITING_FOR_YAW_COVERAGE);
  if (is_soft_while_trusted) {
    status_.state = State::TRACKING;
    status_.low_confidence = true;
    status_.waiting_for_new_view = false;
    status_.detail =
        detail + "; frame rejected, trusted map->camera_init anchor retained";
    return;
  }

  ++status_.consecutive_failures;
  if (!status_.has_trusted_correction) last_accepted_pose_.reset();
  if (status_.consecutive_failures >= config_.failure_count_to_degraded) {
    status_.state = State::DEGRADED;
    status_.has_provisional_candidate = false;
    status_.waiting_for_new_view = false;
    status_.detail += "; last trusted map->camera_init frozen; requesting BBS";
  }
}

void LocalizationStateMachine::rejectProvisional(
    RejectionReason reason, const std::string& detail, bool force_degrade) {
  status_.reason = reason;
  status_.consecutive_successes = 0;
  ++status_.consecutive_failures;
  last_accepted_pose_.reset();
  last_accepted_observation_id_.reset();
  // A provisional candidate that misses once is not necessarily wrong: on the
  // BBS recovery path the first attempts run against whatever the initial
  // assembly window holds, which starts at a single sparse scan. Dropping to
  // DEGRADED immediately made the node reset the provisional correction, which
  // stopped the window from growing and cleared it -- so the configured
  // multi-view yaw coverage was never reachable and every candidate got exactly
  // one attempt. Spend the same failure_count_to_degraded budget fail() uses.
  if (!force_degrade &&
      status_.consecutive_failures < config_.failure_count_to_degraded) {
    status_.state = State::PROVISIONAL;
    // Makes the node hold off refining until the assembly window reports
    // ready(), so the retries land on an assembled multi-view cloud rather than
    // burning the budget on more single sparse scans.
    status_.waiting_for_new_view = true;
    status_.detail = detail + "; provisional candidate retained for another attempt";
    return;
  }
  status_.detail = detail + "; provisional BBS candidate cleared";
  status_.has_provisional_candidate = false;
  status_.waiting_for_new_view = false;
  status_.state = State::DEGRADED;
}

bool LocalizationStateMachine::processRegistration(
    RegistrationResult& result, const Eigen::Isometry3d& initial_guess,
    const Eigen::Isometry3d& map_to_camera_init_measurement,
    std::uint64_t observation_id, std::uint64_t source_id) {
  result.accepted = false;
  // This is the main TRACKING pipeline. Candidate validation is a separate,
  // explicitly-called path (processCandidateValidation) and must never be
  // entered from here: while a candidate is being background-validated the
  // main pipeline still has to run through its full set of safety gates, not
  // get short-circuited into counting tracking frames as candidate
  // confirmations or bypassing the dedup / interframe / correction gates.
  if (status_.state == State::DEGRADED) {
    result.rejection_reason = RejectionReason::DEGRADED_FROZEN;
    result.detail = "degraded state accepts only a new BBS candidate";
    return false;
  }
  auto reject = [&](RejectionReason reason, const std::string& detail,
                    bool candidate_is_wrong) {
    result.rejection_reason = reason;
    result.detail = detail;
    if (candidate_is_wrong && status_.has_provisional_candidate &&
        status_.state != State::TRACKING) {
      rejectProvisional(reason, detail, /*force_degrade=*/false);
    } else {
      fail(reason, detail);
    }
    return false;
  };
  if (!result.converged) {
    return reject(result.rejection_reason == RejectionReason::NONE
                      ? RejectionReason::REGISTRATION_REJECTED
                      : result.rejection_reason,
                  result.detail.empty() ? "SE(2) backend did not converge" : result.detail,
                  false);
  }
  // Computed before the geometry gate below, which needs them: pure arithmetic
  // on initial_guess and the ICP result, no side effects.
  const Eigen::Isometry3d correction = initial_guess.inverse() * result.pose_map_body;
  result.correction_xy_m = std::hypot(correction.translation().x(),
                                      correction.translation().y());
  result.correction_yaw_rad =
      std::abs(normalizedAngle(yawOf(result.pose_map_body) - yawOf(initial_guess)));

  // Residual gates, but with what the correction ITSELF says taken into account
  // when they fail. Bad residuals answer "how much of the scan did I match",
  // which is not the same question as "is the pose wrong". The correction
  // magnitude answers the second one directly: a solver that wanted to move the
  // robot somewhere else would produce a large correction.
  //
  // So the order is: prediction consistency first, geometry second.
  //   small correction  -> ICP agrees with FAST-LIO; the scan simply cannot be
  //                        matched. Stale map (props moved) or weak geometry.
  //                        Never a failure, never a relocalization trigger --
  //                        3D-BBS searches the SAME stale map and cannot help.
  //   large correction  -> the solver is actively disputing the pose. With
  //                        well-conditioned geometry that is a real loss of
  //                        localization, and BBS is the right answer.
  //
  // Robot evidence for the ordering (2026-08-10, 13:38 run): three frames with
  // inlier 0.750-0.766 drove the node to DEGRADED and then to 13 consecutive
  // BBS runs over 68 s, while their corrections were only 0.117 / 0.206 /
  // 0.232 m and under 1 deg -- all well inside the tracking tolerance. Two of
  // them were spared/condemned purely by lambda_min drifting across
  // weak_geometry_lambda_min (0.0641 -> 0.0823) in the same spot with the same
  // obstruction, which is a cliff edge on a continuous quantity, not a decision.
  const bool weak_geometry = std::isfinite(result.planar_lambda_min) &&
                             result.planar_lambda_min < config_.weak_geometry_lambda_min;
  // Split, because the two halves answer different questions. fitness is the
  // mean squared distance of the points that DID find a partner: it measures
  // alignment. inlier_ratio is how many points found a partner at all: it
  // measures coverage. A stale map or an out-of-range scan costs coverage while
  // leaving alignment intact, and only that combination may be waived --
  // if the matched points themselves do not line up, the pose really is wrong
  // no matter how small the correction is.
  //
  // Robot evidence (2026-08-10, 13:38 run): across all 136 refines fitness never
  // once exceeded max_fitness (peak 0.0166 against a 0.020 limit) while
  // inlier_ratio failed 80 times. The three frames that drove the node to
  // DEGRADED and then to 13 BBS runs were fitness 0.0164 / 0.0160 / 0.0166 with
  // inlier 0.766 / 0.751 / 0.750.
  const bool fitness_ok =
      std::isfinite(result.fitness) && result.fitness <= config_.max_fitness;
  const bool coverage_ok = std::isfinite(result.inlier_ratio) &&
                           result.inlier_ratio >= config_.min_inlier_ratio;
  const bool residuals_ok = fitness_ok && coverage_ok;
  const bool have_anchor =
      status_.state == State::TRACKING || status_.has_trusted_correction;
  const bool prediction_consistent =
      result.correction_xy_m <= config_.tracking_degraded_max_correction_xy_m &&
      result.correction_yaw_rad <= config_.tracking_degraded_max_correction_yaw_rad;
  bool residuals_waived_low_confidence = false;
  if (!residuals_ok) {
    if (fitness_ok && have_anchor && prediction_consistent) {
      // Apply the nudge so dead reckoning does not drift unchecked, but flag it
      // low_confidence so TrackingMapCorrectionPolicy refuses to fold it into
      // the trusted anchor. Reported reason distinguishes the two causes: with
      // well-conditioned geometry a persistent residual miss means the map no
      // longer describes this place.
      residuals_waived_low_confidence = true;
      status_.low_confidence = true;
      result.rejection_reason = weak_geometry
                                    ? RejectionReason::PLANAR_DEGENERACY
                                    : RejectionReason::MAP_MISMATCH_SUSPECTED;
      result.detail =
          weak_geometry
              ? "weak planar geometry; residuals not treated as pose evidence, "
                "small prediction-consistent correction accepted with low confidence"
              : "residuals miss but the correction agrees with the prediction; "
                "local map likely stale, accepted with low confidence "
                "(relocalization would search the same stale map)";
    } else if (!weak_geometry) {
      // Either the matched points do not line up (fitness), or there is no
      // anchor to compare against, or the correction is large enough to be a
      // real dispute. With well-conditioned geometry that means the pose really
      // is wrong. Original behaviour, including the path to DEGRADED and BBS.
      return reject(RejectionReason::REGISTRATION_RESIDUAL_REJECTED,
                    !fitness_ok
                        ? "fitness exceeds configured acceptance threshold"
                        : "inlier ratio is below configured acceptance threshold",
                    true);
    } else {
      // HOLD. Deliberately does NOT touch status_.state or consecutive_failures,
      // so this can never reach DEGRADED and can never trigger relocalization.
      // waiting_for_new_view names what is actually missing: a viewpoint that
      // constrains the solution.
      result.rejection_reason = RejectionReason::PLANAR_DEGENERACY;
      status_.reason = RejectionReason::PLANAR_DEGENERACY;
      status_.waiting_for_new_view = true;
      status_.detail =
          "weak planar geometry; correction withheld, waiting for a better view "
          "(not counted as a failure)";
      result.detail = status_.detail;
      return false;
    }
  }
  if (result.correction_xy_m > config_.max_correction_xy_m) {
    return reject(RejectionReason::BBS_CANDIDATE_REJECTED,
                  "XY correction exceeds configured BBS trust region", true);
  }
  if (result.correction_yaw_rad > config_.max_correction_yaw_rad) {
    return reject(RejectionReason::BBS_CANDIDATE_REJECTED,
                  "yaw correction exceeds configured BBS trust region", true);
  }
  // Skipped for a frame already classified as weak-geometry-but-accepted: these
  // two gates measure the same conditioning that classification was based on, and
  // letting them run would route it back into fail() -> DEGRADED -> BBS.
  if (!residuals_waived_low_confidence &&
      (!std::isfinite(result.planar_condition_score) ||
       result.planar_condition_score > config_.max_planar_condition_score)) {
    result.rejection_reason = RejectionReason::PLANAR_DEGENERACY;
    result.detail = "SE(2) planar condition is degenerate; waiting for a new yaw view";
    if (status_.has_provisional_candidate && status_.state != State::TRACKING) {
      status_.state = State::PROVISIONAL;
      status_.reason = RejectionReason::PLANAR_DEGENERACY;
      status_.detail = result.detail + "; waiting for a new yaw view";
      status_.waiting_for_new_view = true;
      return false;
    }
    fail(RejectionReason::PLANAR_DEGENERACY, result.detail);
    return false;
  }
  const bool lambda_degraded =
      !residuals_waived_low_confidence &&
      (!std::isfinite(result.planar_lambda_min) ||
       result.planar_lambda_min < config_.hard_planar_lambda_min);
  if (lambda_degraded) {
    result.rejection_reason = RejectionReason::PLANAR_DEGENERACY;
    result.detail = "SE(2) lambda_min < 0.02 is strongly degenerate";
    if (status_.has_provisional_candidate && status_.state != State::TRACKING &&
        !status_.has_trusted_correction) {
      status_.state = State::PROVISIONAL;
      status_.reason = RejectionReason::PLANAR_DEGENERACY;
      status_.detail = result.detail + "; waiting for a new yaw view";
      status_.waiting_for_new_view = true;
      return false;
    }
    if ((status_.state == State::TRACKING || status_.has_trusted_correction) &&
        result.correction_xy_m <= config_.tracking_degraded_max_correction_xy_m &&
        result.correction_yaw_rad <= config_.tracking_degraded_max_correction_yaw_rad) {
      result.detail += "; accepts with low confidence (prediction-consistent)";
      status_.low_confidence = true;
    } else {
      fail(RejectionReason::PLANAR_DEGENERACY, result.detail + "; waiting for a new yaw view");
      return false;
    }
  }
  if (accepted_observation_ids_.count(observation_id) != 0 ||
      (source_id != 0 && accepted_source_ids_.count(source_id) != 0)) {
    result.rejection_reason = RejectionReason::TEMPORAL_INCONSISTENCY;
    result.detail = "duplicate observation timestamp cannot increase confirmation count";
    status_.reason = result.rejection_reason;
    status_.detail = result.detail;
    status_.waiting_for_new_view = true;
    return false;
  }
  if (last_accepted_pose_) {
    const Eigen::Isometry3d between =
        last_accepted_pose_->inverse() * map_to_camera_init_measurement;
    const double translation = std::hypot(between.translation().x(), between.translation().y());
    const double yaw = std::abs(normalizedAngle(
        yawOf(map_to_camera_init_measurement) - yawOf(*last_accepted_pose_)));
    // Recorded before the branch so a PASS is observable too: the budget is a
    // fixed 0.15 m / 2 deg regardless of how long ago the last acceptance was,
    // and only the passing distribution shows whether that is generous or tight.
    result.interframe_translation_m = translation;
    result.interframe_yaw_rad = yaw;
    if (last_accepted_observation_id_ && observation_id > *last_accepted_observation_id_) {
      result.interframe_dt_sec =
          static_cast<double>(observation_id - *last_accepted_observation_id_) * 1e-9;
    }
    if (translation > config_.max_interframe_translation_m ||
        yaw > config_.max_interframe_yaw_rad) {
      // Advance the reference even though the frame is refused. Without this
      // the comparison point stays pinned at the last ACCEPTED frame, so every
      // refusal widens the interval the next frame has to fit inside, which
      // widens its delta, which refuses it too: one marginal overshoot rolls
      // itself into the three consecutive failures that reach DEGRADED.
      //
      // Measured on the robot (2026-08-10, 37 gate evaluations). Every run of
      // consecutive trips had a strictly growing dt, which is the signature of
      // that feedback rather than of anything happening in the world:
      //   dt=1.2s/0.298m -> 2.8s/0.186m -> 3.3s/0.175m
      //   dt=1.3s/0.223m -> 4.1s/0.199m
      //   dt=1.6s/0.218m -> 3.1s/0.159m -> 4.3s/0.138m
      // Only the first trip of each run was independent; pass frames sat at a
      // 0.90 s median dt against those 2.8-4.3 s.
      //
      // Safe because this measurement passed the residual, correction-magnitude
      // and geometry gates -- it is a usable reference, it just moved further
      // than the budget allows in one step. A genuinely wrong pose is caught
      // earlier by max_correction_xy_m against the anchored prediction.
      last_accepted_pose_ = map_to_camera_init_measurement;
      last_accepted_observation_id_ = observation_id;
      return reject(
          RejectionReason::TEMPORAL_INCONSISTENCY,
          "map-to-camera_init measurements violate FAST-LIO temporal consistency",
          status_.state != State::TRACKING);
    }
  }

  result.accepted = true;
  result.rejection_reason = RejectionReason::NONE;
  result.detail = result.planar_lambda_min >= config_.strong_planar_lambda_min
                      ? "registration accepted with strong planar geometry"
                      : "registration accepted provisionally in lambda_min mid-band";
  status_.low_confidence = lambda_degraded;
  last_accepted_pose_ = map_to_camera_init_measurement;
  last_accepted_observation_id_ = observation_id;
  accepted_observation_ids_.insert(observation_id);
  if (source_id != 0) accepted_source_ids_.insert(source_id);
  status_.reason = RejectionReason::NONE;
  status_.detail = result.detail;
  status_.consecutive_failures = 0;
  status_.waiting_for_new_view = false;
  ++status_.consecutive_successes;
  if (status_.has_trusted_correction ||
      status_.consecutive_successes >= config_.confirmation_count) {
    status_.state = State::TRACKING;
    status_.has_trusted_correction = true;
    status_.has_provisional_candidate = false;
  } else {
    status_.state = State::LOCAL_REFINING;
    status_.has_provisional_candidate = true;
  }
  return true;
}

void LocalizationStateMachine::candidateValidationRejected(
    RejectionReason reason, const std::string& detail) {
  if (!validating_candidate_) return;
  validating_candidate_ = false;
  candidate_confirmations_ = 0;
  candidate_observation_ids_.clear();
  status_.validating_candidate = false;
  status_.candidate_ready_to_promote = false;
  status_.reason = reason;
  status_.detail =
      detail + "; candidate validation dropped, TRACKING and trusted anchor retained";
}

void LocalizationStateMachine::candidateValidationTimedOut(
    const std::string& detail) {
  candidateValidationRejected(RejectionReason::PROVISIONAL_TIMEOUT, detail);
}

void LocalizationStateMachine::candidateValidationConfirmed() {
  validating_candidate_ = false;
  candidate_confirmations_ = 0;
  candidate_observation_ids_.clear();
  status_.validating_candidate = false;
  status_.candidate_ready_to_promote = false;
  // A freshly validated, independently confirmed anchor supersedes whatever
  // hard-failure streak (possibly DEGRADED) led to requesting it: resume
  // TRACKING clean rather than staying frozen in DEGRADED with a stale
  // failure count.
  status_.state = State::TRACKING;
  status_.reason = RejectionReason::NONE;
  status_.consecutive_failures = 0;
  status_.consecutive_successes = 0;
  status_.waiting_for_new_view = false;
  status_.low_confidence = false;
  status_.detail = "candidate confirmed and promoted to trusted map->camera_init";
  // The main TRACKING pipeline's interframe-consistency history refers to
  // the old anchor; discard it so the next accepted frame doesn't get
  // rejected as a spurious jump relative to the just-replaced anchor.
  last_accepted_pose_.reset();
  last_accepted_observation_id_.reset();
  accepted_observation_ids_.clear();
  accepted_source_ids_.clear();
}

bool LocalizationStateMachine::processCandidateValidation(
    RegistrationResult& result, const Eigen::Isometry3d& initial_guess,
    std::uint64_t observation_id) {
  result.accepted = false;
  const auto rejectCandidate = [&](RejectionReason reason,
                                   const std::string& detail) {
    result.rejection_reason = reason;
    result.detail = detail;
    candidateValidationRejected(reason, detail);
    return false;
  };
  if (!result.converged) {
    return rejectCandidate(RejectionReason::REGISTRATION_REJECTED,
                           "candidate SE(2) backend did not converge");
  }
  if (!std::isfinite(result.fitness) || result.fitness > config_.max_fitness) {
    return rejectCandidate(RejectionReason::REGISTRATION_RESIDUAL_REJECTED,
                           "candidate fitness exceeds acceptance threshold");
  }
  if (!std::isfinite(result.inlier_ratio) ||
      result.inlier_ratio < config_.min_inlier_ratio) {
    return rejectCandidate(RejectionReason::REGISTRATION_RESIDUAL_REJECTED,
                           "candidate inlier ratio is below acceptance threshold");
  }
  const Eigen::Isometry3d correction = initial_guess.inverse() * result.pose_map_body;
  result.correction_xy_m = std::hypot(correction.translation().x(),
                                      correction.translation().y());
  result.correction_yaw_rad = std::abs(normalizedAngle(
      yawOf(result.pose_map_body) - yawOf(initial_guess)));
  if (result.correction_xy_m > config_.max_correction_xy_m ||
      result.correction_yaw_rad > config_.max_correction_yaw_rad) {
    return rejectCandidate(RejectionReason::BBS_CANDIDATE_REJECTED,
                           "candidate correction exceeds configured trust region");
  }
  if (!std::isfinite(result.planar_condition_score) ||
      result.planar_condition_score > config_.max_planar_condition_score ||
      !std::isfinite(result.planar_lambda_min) ||
      result.planar_lambda_min < config_.hard_planar_lambda_min) {
    return rejectCandidate(RejectionReason::PLANAR_DEGENERACY,
                           "candidate SE(2) geometry is degenerate");
  }
  if (candidate_observation_ids_.insert(observation_id).second) {
    ++candidate_confirmations_;
  }
  result.accepted = true;
  result.rejection_reason = RejectionReason::NONE;
  result.detail = "candidate confirmation " +
                  std::to_string(candidate_confirmations_) + "/" +
                  std::to_string(config_.confirmation_count);
  status_.reason = RejectionReason::NONE;
  status_.detail = result.detail;
  if (candidate_confirmations_ >= config_.confirmation_count) {
    status_.candidate_ready_to_promote = true;
  }
  return true;
}

bool BbsRetryGate::canRequest(double now_sec, std::uint64_t scan_id) const {
  if (last_request_scan_id_ && *last_request_scan_id_ == scan_id) return false;
  return !last_request_sec_ || now_sec - *last_request_sec_ >= cooldown_sec_;
}

void BbsRetryGate::markRequested(double now_sec, std::uint64_t scan_id) {
  last_request_sec_ = now_sec;
  last_request_scan_id_ = scan_id;
}

double BbsRetryGate::remaining(double now_sec) const {
  if (!last_request_sec_) return 0.0;
  return std::max(0.0, cooldown_sec_ - (now_sec - *last_request_sec_));
}

}  // namespace fastlio_pcd_localization
