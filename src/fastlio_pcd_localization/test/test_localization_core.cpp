#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "fastlio_pcd_localization/localization_core.hpp"

namespace fl = fastlio_pcd_localization;

static Eigen::Isometry3d pose(double x, double yaw) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation().x() = x;
  transform.linear() = Eigen::AngleAxisd(
      yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return transform;
}

static fl::RegistrationResult good(const Eigen::Isometry3d& value) {
  fl::RegistrationResult result;
  result.converged = true;
  result.pose_map_body = value;
  result.fitness = 0.010;
  result.inlier_ratio = 0.90;
  result.planar_condition_score = 10.0;
  result.planar_lambda_min = 0.10;
  result.degeneracy_score = result.planar_condition_score;
  return result;
}

TEST(TransformMath, ContractFormulae) {
  const auto map_camera = pose(4.0, 0.3);
  const auto camera_body = pose(1.2, -0.1);
  const auto map_body = fl::predictMapToBody(map_camera, camera_body);
  EXPECT_TRUE(fl::measureMapToCameraInit(map_body, camera_body)
                  .matrix().isApprox(map_camera.matrix()));
}

TEST(StateMachine, BbsCandidateEntersProvisional) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  EXPECT_EQ(machine.status().state, fl::State::PROVISIONAL);
  EXPECT_TRUE(machine.status().has_provisional_candidate);
  EXPECT_FALSE(machine.status().has_trusted_correction);
}

TEST(StateMachine, FirstDegenerateFrameKeepsProvisionalCandidate) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  auto result = good(Eigen::Isometry3d::Identity());
  result.planar_condition_score = 61.0;
  EXPECT_FALSE(machine.processRegistration(
      result, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(), 1));
  EXPECT_EQ(machine.status().state, fl::State::PROVISIONAL);
  EXPECT_TRUE(machine.status().has_provisional_candidate);
  EXPECT_TRUE(machine.status().waiting_for_new_view);
  EXPECT_EQ(machine.status().consecutive_failures, 0U);
}

TEST(StateMachine, NormalInitializationRequiresThreeConsistentFrames) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded(true);
  machine.scanSeen();
  machine.bbsCandidateReceived();
  for (int index = 0; index < 3; ++index) {
    auto result = good(pose(0.02 * index, 0.005 * index));
    EXPECT_TRUE(machine.processRegistration(
        result, result.pose_map_body, Eigen::Isometry3d::Identity(), index + 1));
  }
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  EXPECT_TRUE(machine.status().map_verified);
}

TEST(StateMachine, SingleFailureFreezesOnlyAfterConfiguredConsecutiveFailures) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  for (int index = 0; index < 3; ++index) {
    auto result = good(Eigen::Isometry3d::Identity());
    machine.processRegistration(
        result, result.pose_map_body, Eigen::Isometry3d::Identity(), index + 1);
  }
  auto rejected = good(Eigen::Isometry3d::Identity());
  rejected.fitness = 1.0;
  EXPECT_FALSE(machine.processRegistration(
      rejected, rejected.pose_map_body, Eigen::Isometry3d::Identity(), 4));
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  for (int index = 0; index < 2; ++index) {
    fl::RegistrationResult failed;
    machine.processRegistration(
        failed, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
        5 + index);
  }
  EXPECT_EQ(machine.status().state, fl::State::DEGRADED);
  EXPECT_TRUE(machine.status().has_trusted_correction);
}

TEST(StateMachine, CorrectionTrustRegionIsXyAndYaw) {
  fl::LocalizationStateMachine translation_machine;
  translation_machine.mapLoaded();
  translation_machine.scanSeen();
  translation_machine.bbsCandidateReceived();
  auto result = good(pose(0.8, 0.0));
  EXPECT_FALSE(translation_machine.processRegistration(
      result, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(), 1));
  EXPECT_EQ(result.rejection_reason,
            fl::RejectionReason::BBS_CANDIDATE_REJECTED);

  fl::LocalizationStateMachine yaw_machine;
  yaw_machine.mapLoaded();
  yaw_machine.scanSeen();
  yaw_machine.bbsCandidateReceived();
  result = good(pose(0.0, 0.5));
  EXPECT_FALSE(yaw_machine.processRegistration(
      result, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(), 1));
  EXPECT_EQ(result.rejection_reason,
            fl::RejectionReason::BBS_CANDIDATE_REJECTED);
}

TEST(StateMachine, MidBandLambdaIsProvisionalButCanBeConfirmed) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  auto result = good(Eigen::Isometry3d::Identity());
  result.planar_lambda_min = 0.069;
  EXPECT_TRUE(machine.processRegistration(
      result, result.pose_map_body, Eigen::Isometry3d::Identity(), 1));
  EXPECT_TRUE(machine.status().has_provisional_candidate);
}

TEST(StateMachine, StrongDegeneracyWaitsWithoutFailure) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  auto result = good(Eigen::Isometry3d::Identity());
  result.planar_lambda_min = 0.019;
  EXPECT_FALSE(machine.processRegistration(
      result, result.pose_map_body, Eigen::Isometry3d::Identity(), 1));
  EXPECT_EQ(machine.status().reason, fl::RejectionReason::PLANAR_DEGENERACY);
  EXPECT_EQ(machine.status().consecutive_failures, 0U);
  EXPECT_TRUE(machine.status().has_provisional_candidate);
}

TEST(StateMachine, PairwiseTemporalInconsistencyIsRejected) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  auto first = good(Eigen::Isometry3d::Identity());
  ASSERT_TRUE(machine.processRegistration(
      first, first.pose_map_body, Eigen::Isometry3d::Identity(), 1));
  auto inconsistent = good(pose(0.16, 0.0));
  EXPECT_FALSE(machine.processRegistration(
      inconsistent, inconsistent.pose_map_body, pose(0.16, 0.0), 2));
  EXPECT_EQ(inconsistent.rejection_reason,
            fl::RejectionReason::TEMPORAL_INCONSISTENCY);
}

TEST(StateMachine, DegradedAcceptsOnlyNewBbsSession) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  for (int index = 0; index < 3; ++index) {
    fl::RegistrationResult failed;
    machine.processRegistration(
        failed, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
        index + 1);
  }
  auto result = good(Eigen::Isometry3d::Identity());
  EXPECT_FALSE(machine.processRegistration(
      result, result.pose_map_body, Eigen::Isometry3d::Identity(), 4));
  EXPECT_EQ(result.rejection_reason, fl::RejectionReason::DEGRADED_FROZEN);
  machine.bbsCandidateReceived();
  EXPECT_EQ(machine.status().state, fl::State::PROVISIONAL);
}

TEST(StateMachine, DuplicateObservationCannotForgeConfirmation) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  auto first = good(Eigen::Isometry3d::Identity());
  ASSERT_TRUE(machine.processRegistration(
      first, first.pose_map_body, Eigen::Isometry3d::Identity(), 42));
  auto duplicate = good(Eigen::Isometry3d::Identity());
  EXPECT_FALSE(machine.processRegistration(
      duplicate, duplicate.pose_map_body, Eigen::Isometry3d::Identity(), 42));
  EXPECT_EQ(machine.status().consecutive_successes, 1U);
  EXPECT_EQ(duplicate.rejection_reason,
            fl::RejectionReason::TEMPORAL_INCONSISTENCY);
}

TEST(StateMachine, SameSourceWindowCannotForgeConfirmation) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  auto first = good(Eigen::Isometry3d::Identity());
  ASSERT_TRUE(machine.processRegistration(
      first, first.pose_map_body, Eigen::Isometry3d::Identity(), 1, 7));
  auto duplicate = good(Eigen::Isometry3d::Identity());
  EXPECT_FALSE(machine.processRegistration(
      duplicate, duplicate.pose_map_body, Eigen::Isometry3d::Identity(), 2, 7));
  EXPECT_EQ(machine.status().consecutive_successes, 1U);
}

TEST(StateMachine, MultiframeConfirmationsReachTracking) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  for (std::uint64_t stamp = 10; stamp < 13; ++stamp) {
    auto result = good(Eigen::Isometry3d::Identity());
    ASSERT_TRUE(machine.processRegistration(
        result, result.pose_map_body, Eigen::Isometry3d::Identity(), stamp));
  }
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  EXPECT_FALSE(machine.status().has_provisional_candidate);
}

TEST(StateMachine, ProvisionalTimeoutNeverCreatesTrustedCorrection) {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  machine.provisionalTimedOut("timed out waiting for geometry");
  EXPECT_EQ(machine.status().state, fl::State::DEGRADED);
  EXPECT_EQ(machine.status().reason, fl::RejectionReason::PROVISIONAL_TIMEOUT);
  EXPECT_FALSE(machine.status().has_provisional_candidate);
  EXPECT_FALSE(machine.status().has_trusted_correction);
}

TEST(BbsRetryGate, RequiresCooldownAndNewScan) {
  fl::BbsRetryGate gate(5.0);
  EXPECT_TRUE(gate.canRequest(10.0, 1));
  gate.markRequested(10.0, 1);
  EXPECT_FALSE(gate.canRequest(20.0, 1));
  EXPECT_FALSE(gate.canRequest(12.0, 2));
  EXPECT_TRUE(gate.canRequest(15.0, 2));
  EXPECT_DOUBLE_EQ(gate.remaining(12.0), 3.0);
}

// ---------------------------------------------------------------------------
// Trusted-anchor preservation: once TRACKING has a trusted map->camera_init,
// geometric degeneracy, stale TF, and repeated BBS-candidate validation
// failures must never demote TRACKING, clear the anchor, or request BBS.
// ---------------------------------------------------------------------------

static fl::LocalizationStateMachine reachTracking() {
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  for (int index = 0; index < 3; ++index) {
    auto result = good(Eigen::Isometry3d::Identity());
    EXPECT_TRUE(machine.processRegistration(
        result, result.pose_map_body, Eigen::Isometry3d::Identity(), index + 1));
  }
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  return machine;
}

TEST(StateMachine, TrustedAnchorSurvivesRepeatedPlanarDegeneracy) {
  fl::LocalizationStateMachine machine = reachTracking();
  // Under degeneracy the recovered correction can be unstable (large jump)
  // even while the robot is physically stationary -- that must still only
  // reject the frame, never demote TRACKING or clear the anchor.
  for (int index = 0; index < 50; ++index) {
    // 0.5 m stays within the BBS trust region (0.75 m) but exceeds
    // tracking_degraded_max_correction_xy_m (0.3 m), so it cannot be
    // accepted as a low-confidence continuation either.
    auto result = good(pose(0.5, 0.0));
    result.planar_lambda_min = 0.005;    // < hard_planar_lambda_min
    EXPECT_FALSE(machine.processRegistration(
        result, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
        100 + index));
    ASSERT_EQ(machine.status().state, fl::State::TRACKING)
        << "iteration " << index;
    ASSERT_TRUE(machine.status().has_trusted_correction) << "iteration " << index;
  }
}

TEST(StateMachine, TrustedAnchorSurvivesStaleTfAndYawCoverageRejections) {
  fl::LocalizationStateMachine machine = reachTracking();
  machine.rejectInput(fl::RejectionReason::STAMP_EXPIRED,
                      "scan timestamp is older than configured TF history");
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  machine.rejectInput(fl::RejectionReason::TF_MISSING, "TF not available yet");
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  machine.waitForYawCoverage("repeated orientation was skipped");
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
}

TEST(StateMachine, TrustedAnchorStillDegradesOnHardFailures) {
  // The softening must not become a blanket "never DEGRADE": unambiguous,
  // consistent registration failures still degrade a trusted anchor so BBS
  // recovery can be requested when it is genuinely needed.
  fl::LocalizationStateMachine machine = reachTracking();
  for (int index = 0; index < 3; ++index) {
    fl::RegistrationResult failed;  // converged == false -> REGISTRATION_REJECTED
    machine.processRegistration(
        failed, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
        200 + index);
  }
  EXPECT_EQ(machine.status().state, fl::State::DEGRADED);
  EXPECT_TRUE(machine.status().has_trusted_correction);
}

TEST(StateMachine, TrustedCandidateValidationDoesNotDisturbTracking) {
  fl::LocalizationStateMachine machine = reachTracking();
  machine.bbsCandidateReceived();
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  EXPECT_TRUE(machine.status().validating_candidate);
}

TEST(StateMachine, TrustedCandidateValidationFailureKeepsTrackingAndAnchor) {
  fl::LocalizationStateMachine machine = reachTracking();
  machine.bbsCandidateReceived();
  ASSERT_TRUE(machine.status().validating_candidate);

  fl::RegistrationResult failed;  // converged == false
  EXPECT_FALSE(machine.processCandidateValidation(
      failed, Eigen::Isometry3d::Identity(), 99));
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  EXPECT_FALSE(machine.status().validating_candidate);
}

TEST(StateMachine, TrustedCandidateValidationTimeoutKeepsTrackingAndAnchor) {
  fl::LocalizationStateMachine machine = reachTracking();
  machine.bbsCandidateReceived();
  ASSERT_TRUE(machine.status().validating_candidate);

  machine.candidateValidationTimedOut("candidate did not reach confirmation");
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);
  EXPECT_TRUE(machine.status().has_trusted_correction);
  EXPECT_FALSE(machine.status().validating_candidate);
  EXPECT_EQ(machine.status().reason, fl::RejectionReason::PROVISIONAL_TIMEOUT);
}

TEST(StateMachine, TrustedCandidateValidationConfirmsAfterThreeFrames) {
  fl::LocalizationStateMachine machine = reachTracking();
  machine.bbsCandidateReceived();
  ASSERT_TRUE(machine.status().validating_candidate);

  for (std::uint64_t stamp = 1; stamp < 3; ++stamp) {
    auto result = good(Eigen::Isometry3d::Identity());
    EXPECT_TRUE(machine.processCandidateValidation(
        result, result.pose_map_body, stamp));
    // TRACKING/anchor stay put while confirmations accumulate.
    EXPECT_EQ(machine.status().state, fl::State::TRACKING);
    EXPECT_TRUE(machine.status().has_trusted_correction);
    EXPECT_FALSE(machine.status().candidate_ready_to_promote);
  }
  auto result = good(Eigen::Isometry3d::Identity());
  EXPECT_TRUE(machine.processCandidateValidation(
      result, result.pose_map_body, 3));
  EXPECT_TRUE(machine.status().candidate_ready_to_promote);
  EXPECT_EQ(machine.status().state, fl::State::TRACKING);

  machine.candidateValidationConfirmed();
  EXPECT_FALSE(machine.status().validating_candidate);
  EXPECT_FALSE(machine.status().candidate_ready_to_promote);
}

TEST(StateMachine, NoTrustedAnchorProvisionalTimeoutStillReachesDegraded) {
  // First-time initialization keeps the original strict policy: with no
  // trusted anchor yet, a provisional timeout is a real safety event.
  fl::LocalizationStateMachine machine;
  machine.mapLoaded();
  machine.scanSeen();
  machine.bbsCandidateReceived();
  EXPECT_FALSE(machine.status().has_trusted_correction);
  machine.provisionalTimedOut("timed out waiting for geometry");
  EXPECT_EQ(machine.status().state, fl::State::DEGRADED);
  EXPECT_EQ(machine.status().reason, fl::RejectionReason::PROVISIONAL_TIMEOUT);
  EXPECT_FALSE(machine.status().has_trusted_correction);
}

// ---------------------------------------------------------------------------
// TRACKING-phase conservative map->camera_init correction policy.
// ---------------------------------------------------------------------------

static Eigen::Isometry3d corr(double x, double y, double yaw) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = Eigen::Vector3d(x, y, 0.0);
  transform.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return transform;
}

static fl::TrackingMeasurement meas(const Eigen::Isometry3d& correction,
                                    std::uint64_t stamp) {
  fl::TrackingMeasurement measurement;
  measurement.correction = correction;
  measurement.fitness = 0.010;        // <= default max_fitness 0.012
  measurement.inlier_ratio = 0.95;    // >= default min_inlier_ratio 0.90
  measurement.planar_lambda_min = 0.10;  // >= default min_lambda 0.07
  measurement.low_confidence = false;
  measurement.scan_stamp = stamp;
  return measurement;
}

TEST(InterpolatePose, LerpTranslationAndSlerpRotation) {
  const auto from = corr(0.0, 0.0, 0.0);
  const auto to = corr(1.0, 0.0, M_PI / 2.0);
  const auto mid = fl::interpolatePose(from, to, 0.25);
  EXPECT_NEAR(mid.translation().x(), 0.25, 1e-9);
  EXPECT_NEAR(fl::yawOf(mid), 0.25 * (M_PI / 2.0), 1e-9);
}

TEST(TrackingPolicy, SmallJitterInsideDeadbandLeavesTrustedUnchanged) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  auto outcome = policy.evaluate(trusted, meas(corr(0.005, 0.0, 0.001), 1));
  EXPECT_EQ(outcome.decision, fl::TrackingUpdateDecision::DEADBAND);
  EXPECT_TRUE(outcome.updated_trusted.matrix().isApprox(trusted.matrix()));
  EXPECT_FALSE(policy.hasPending());
}

TEST(TrackingPolicy, SingleLargeGoodCorrectionDoesNotUpdate) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  auto outcome = policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 1));
  EXPECT_EQ(outcome.decision, fl::TrackingUpdateDecision::PENDING);
  EXPECT_TRUE(outcome.updated_trusted.matrix().isApprox(trusted.matrix()));
  EXPECT_TRUE(policy.hasPending());
  EXPECT_EQ(policy.pendingCount(), 1U);
}

TEST(TrackingPolicy, ThreeConsistentDistinctFramesSlerpUpdate) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  EXPECT_EQ(policy.evaluate(trusted, meas(corr(0.100, 0.0, 0.0), 1)).decision,
            fl::TrackingUpdateDecision::PENDING);
  EXPECT_EQ(policy.evaluate(trusted, meas(corr(0.110, 0.0, 0.0), 2)).decision,
            fl::TrackingUpdateDecision::PENDING);
  auto outcome = policy.evaluate(trusted, meas(corr(0.115, 0.0, 0.0), 3));
  EXPECT_EQ(outcome.decision, fl::TrackingUpdateDecision::CONFIRMED_UPDATED);
  // Moved only alpha (0.08) toward the latest candidate (0.115), not all the way.
  EXPECT_NEAR(outcome.updated_trusted.translation().x(), 0.08 * 0.115, 1e-9);
  EXPECT_FALSE(policy.hasPending());
}

TEST(TrackingPolicy, ThreeInconsistentFramesNeverUpdate) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  auto o1 = policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 1));
  auto o2 = policy.evaluate(trusted, meas(corr(0.20, 0.0, 0.0), 2));
  auto o3 = policy.evaluate(trusted, meas(corr(0.30, 0.0, 0.0), 3));
  EXPECT_EQ(o1.decision, fl::TrackingUpdateDecision::PENDING);
  EXPECT_EQ(o2.decision, fl::TrackingUpdateDecision::INCONSISTENT);
  EXPECT_EQ(o3.decision, fl::TrackingUpdateDecision::INCONSISTENT);
  EXPECT_EQ(policy.pendingCount(), 1U);
}

TEST(TrackingPolicy, LowQualityCorrectionsAreRejectedAndClearPending) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  // Seed a pending candidate first.
  ASSERT_TRUE(policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 1)).decision ==
              fl::TrackingUpdateDecision::PENDING);

  auto bad_fitness = meas(corr(0.10, 0.0, 0.0), 2);
  bad_fitness.fitness = 0.05;  // > max_fitness
  auto out = policy.evaluate(trusted, bad_fitness);
  EXPECT_EQ(out.decision, fl::TrackingUpdateDecision::QUALITY_REJECTED);
  EXPECT_FALSE(policy.hasPending());  // pending was cleared

  auto bad_inlier = meas(corr(0.10, 0.0, 0.0), 3);
  bad_inlier.inlier_ratio = 0.50;  // < min_inlier_ratio
  EXPECT_EQ(policy.evaluate(trusted, bad_inlier).decision,
            fl::TrackingUpdateDecision::QUALITY_REJECTED);

  auto bad_lambda = meas(corr(0.10, 0.0, 0.0), 4);
  bad_lambda.planar_lambda_min = 0.05;  // < min_lambda
  EXPECT_EQ(policy.evaluate(trusted, bad_lambda).decision,
            fl::TrackingUpdateDecision::QUALITY_REJECTED);

  auto low_conf = meas(corr(0.10, 0.0, 0.0), 5);
  low_conf.low_confidence = true;  // degraded/low-confidence accept
  EXPECT_EQ(policy.evaluate(trusted, low_conf).decision,
            fl::TrackingUpdateDecision::QUALITY_REJECTED);
}

TEST(TrackingPolicy, MovingRobotWithConsistentCorrectionStillConfirms) {
  // The robot drives, so camera_init->body and map->body both change every
  // frame, yet the recovered map->camera_init correction stays consistent.
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  const std::array<Eigen::Isometry3d, 3> corrections = {
      corr(0.100, 0.0, 0.001), corr(0.105, 0.0, 0.002),
      corr(0.108, 0.0, 0.0015)};
  fl::TrackingUpdateDecision last = fl::TrackingUpdateDecision::PENDING;
  for (std::uint64_t i = 0; i < 3; ++i) {
    const auto camera_body = pose(1.0 * (i + 1), 0.2 * (i + 1));  // robot moved
    const auto map_body =
        fl::predictMapToBody(corrections[i], camera_body);
    const auto recovered = fl::measureMapToCameraInit(map_body, camera_body);
    EXPECT_TRUE(recovered.matrix().isApprox(corrections[i].matrix(), 1e-9));
    last = policy.evaluate(trusted, meas(recovered, i + 1)).decision;
  }
  EXPECT_EQ(last, fl::TrackingUpdateDecision::CONFIRMED_UPDATED);
}

TEST(TrackingPolicy, DuplicateTimestampsCannotForgeConfirmation) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  for (int i = 0; i < 5; ++i) {
    auto outcome = policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 7));
    EXPECT_EQ(outcome.decision, fl::TrackingUpdateDecision::PENDING);
  }
  EXPECT_EQ(policy.pendingCount(), 1U);
}

TEST(TrackingPolicy, ClearPendingResetsAccumulation) {
  fl::TrackingMapCorrectionPolicy policy;
  const auto trusted = corr(0.0, 0.0, 0.0);
  policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 1));
  EXPECT_TRUE(policy.hasPending());
  policy.clearPending();
  EXPECT_FALSE(policy.hasPending());
  // Only two fresh frames after the reset must not be enough to confirm.
  policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 2));
  auto outcome = policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), 3));
  EXPECT_EQ(outcome.decision, fl::TrackingUpdateDecision::PENDING);
}

TEST(TrackingPolicy, DisabledNeverUpdatesTrusted) {
  fl::TrackingUpdateConfig config;
  config.enabled = false;
  fl::TrackingMapCorrectionPolicy policy(config);
  const auto trusted = corr(0.0, 0.0, 0.0);
  for (std::uint64_t i = 1; i <= 5; ++i) {
    auto outcome = policy.evaluate(trusted, meas(corr(0.10, 0.0, 0.0), i));
    EXPECT_EQ(outcome.decision, fl::TrackingUpdateDecision::DISABLED);
    EXPECT_TRUE(outcome.updated_trusted.matrix().isApprox(trusted.matrix()));
  }
  EXPECT_FALSE(policy.hasPending());
}

TEST(TrackingPolicy, Se2DeltaHelpersCompareCorrections) {
  const auto a = corr(1.0, 0.0, 0.10);
  const auto b = corr(1.03, 0.04, 0.12);
  EXPECT_NEAR(fl::se2TranslationDeltaXy(a, b), std::hypot(0.03, 0.04), 1e-9);
  EXPECT_NEAR(fl::se2YawDelta(a, b), 0.02, 1e-9);
}
