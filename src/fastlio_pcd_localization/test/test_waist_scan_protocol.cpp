#include <gtest/gtest.h>

#include <string>

#include "fastlio_pcd_localization/waist_scan_protocol.hpp"

namespace fl = fastlio_pcd_localization;

namespace {

std::string statusPayload(std::uint64_t session, std::uint64_t request,
                          unsigned round, const std::string& phase,
                          bool ok, const std::string& reason) {
  return "session=" + std::to_string(session) +
         ";request=" + std::to_string(request) +
         ";round=" + std::to_string(round) + ";phase=" + phase +
         ";ok=" + (ok ? "1" : "0") + ";reason=" + reason;
}

std::optional<fl::WaistStatus> parse(const std::string& payload) {
  return fl::parseWaistStatus(payload);
}

}  // namespace

TEST(WaistProtocol, ParsesCenteredAndFailureStatuses) {
  const auto centered =
      parse(statusPayload(2, 7, 1, "CENTERED", true, "centered"));
  ASSERT_TRUE(centered.has_value());
  EXPECT_EQ(centered->session, 2u);
  EXPECT_EQ(centered->request, 7u);
  EXPECT_EQ(centered->round, 1u);
  EXPECT_EQ(centered->phase, fl::WaistPhase::kCentered);
  EXPECT_TRUE(centered->ok);
  EXPECT_FALSE(fl::legacyBoolAuthorizesHandoff());

  const auto failed = parse(statusPayload(2, 7, 1, "FAILED", false,
                                          "center_timeout"));
  ASSERT_TRUE(failed.has_value());
  EXPECT_EQ(failed->phase, fl::WaistPhase::kFailed);
  EXPECT_FALSE(failed->ok);
}

TEST(WaistProtocol, RejectsMalformedPayloads) {
  EXPECT_FALSE(parse("").has_value());
  EXPECT_FALSE(parse("session=1;request=1;round=1;phase=CENTERED;ok=1")
                   .has_value());
  EXPECT_FALSE(parse("session=1;request=1;round=1;phase=NOPE;ok=0;reason=x")
                   .has_value());
  EXPECT_FALSE(parse("session=-1;request=1;round=1;phase=READY;ok=0;reason=x")
                   .has_value());
  EXPECT_FALSE(parse("session=1;request=1;round=1;phase=READY;ok=2;reason=x")
                   .has_value());
  // ok=1 only ever accompanies CENTERED.
  EXPECT_FALSE(parse("session=1;request=1;round=1;phase=FAILED;ok=1;reason=x")
                   .has_value());
  EXPECT_FALSE(parse("session=1;request=1;round=1;phase=READY;ok=0;reason=a;b")
                   .has_value());
  EXPECT_FALSE(parse("session=1;session=1;request=1;round=1;phase=READY;"
                     "ok=0;reason=x")
                   .has_value());
  EXPECT_FALSE(parse("session=1; request=1;round=1;phase=READY;ok=0;reason=x")
                   .has_value());
}

TEST(WaistProtocol, EmptyReasonIsValidButSanitisationStillHolds) {
  EXPECT_TRUE(parse(statusPayload(1, 1, 1, "READY", false, "")).has_value());
  EXPECT_FALSE(parse(statusPayload(1, 1, 1, "FAILED", false, "bad reason"))
                   .has_value());
}

TEST(WaistGate, DisabledGateAlwaysAllowsHandoffAndNeverArms) {
  fl::WaistScanGate gate(false, 3, 5.0);
  EXPECT_TRUE(gate.handoffDecision().handoff_allowed);
  EXPECT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kDisabled);
  EXPECT_FALSE(gate.armed());
}

TEST(WaistGate, OnlyMatchingCenteredStatusConfirms) {
  fl::WaistScanGate gate(true, 3, 5.0);
  ASSERT_EQ(gate.beginRoundAt(10.0), fl::WaistScanGate::BeginResult::kStarted);
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);

  // Wrong session, wrong request, and non-ok CENTERED must all be ignored.
  auto wrong_session = parse(statusPayload(99, 1, 1, "CENTERED", true, "c"));
  auto wrong_request = parse(statusPayload(1, 99, 1, "CENTERED", true, "c"));
  auto not_ok = parse(statusPayload(1, 1, 1, "CENTERED", false, "c"));
  ASSERT_TRUE(wrong_session && wrong_request && not_ok);
  EXPECT_FALSE(gate.onStatus(*wrong_session, 11.0));
  EXPECT_FALSE(gate.onStatus(*wrong_request, 11.0));
  EXPECT_TRUE(gate.onStatus(*not_ok, 11.0));
  EXPECT_FALSE(gate.confirmed());
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);

  auto centered = parse(statusPayload(1, 1, 1, "CENTERED", true, "c"));
  ASSERT_TRUE(centered);
  EXPECT_TRUE(gate.onStatus(*centered, 12.0));
  EXPECT_TRUE(gate.confirmed());
  EXPECT_TRUE(gate.handoffDecision().handoff_allowed);
  EXPECT_DOUBLE_EQ(gate.cooldownRemaining(12.0), 5.0);
}

TEST(WaistGate, LegacyBoolCannotSubstituteForStatus) {
  // The gate exposes no Bool entry point at all; a compile-time false documents
  // that the old signal is never an authorization.
  EXPECT_FALSE(fl::legacyBoolAuthorizesHandoff());
  fl::WaistScanGate gate(true, 3, 5.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
  EXPECT_EQ(gate.onSettleTimeout().handoff_allowed, false);
}

TEST(WaistGate, SettleTimeoutWithoutConfirmationFailsClosed) {
  fl::WaistScanGate gate(true, 3, 5.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  const auto decision = gate.onSettleTimeout();
  EXPECT_FALSE(decision.handoff_allowed);
  EXPECT_TRUE(decision.abort_scan);
  EXPECT_TRUE(gate.failed());
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
  // After failure, no new round is issued and no handoff can happen.
  EXPECT_EQ(gate.beginRoundAt(100.0), fl::WaistScanGate::BeginResult::kFailed);
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
}

TEST(WaistGate, ResultTimeoutMarksUnconfirmedRoundFailed) {
  fl::WaistScanGate gate(true, 3, 5.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  EXPECT_TRUE(gate.markResultTimeout());
  EXPECT_TRUE(gate.failed());
  EXPECT_FALSE(gate.markResultTimeout());
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
}

TEST(WaistGate, DisabledSettleTimeoutStillHandsOff) {
  fl::WaistScanGate gate(false);
  EXPECT_TRUE(gate.onSettleTimeout().handoff_allowed);
  EXPECT_FALSE(gate.failed());
}

TEST(WaistGate, CooldownIsMeasuredFromConfirmedSettleAndBlocksNextRound) {
  fl::WaistScanGate gate(true, 3, 5.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  auto centered = parse(statusPayload(1, 1, 1, "CENTERED", true, "c"));
  ASSERT_TRUE(centered);
  ASSERT_TRUE(gate.onStatus(*centered, 20.0));
  EXPECT_EQ(gate.beginRoundAt(20.1), fl::WaistScanGate::BeginResult::kCooldown);
  EXPECT_EQ(gate.beginRoundAt(24.9), fl::WaistScanGate::BeginResult::kCooldown);
  EXPECT_EQ(gate.beginRoundAt(25.0), fl::WaistScanGate::BeginResult::kStarted);
  EXPECT_EQ(gate.round(), 2u);
}

TEST(WaistGate, ThirdSuccessStaysValidUntilAnotherRequest) {
  fl::WaistScanGate gate(true, 3, 0.0);
  for (unsigned round = 1; round <= 3; ++round) {
    ASSERT_EQ(gate.beginRoundAt(static_cast<double>(round)),
              fl::WaistScanGate::BeginResult::kStarted);
    auto centered =
        parse(statusPayload(1, gate.request(), round, "CENTERED", true, "c"));
    ASSERT_TRUE(centered);
    ASSERT_TRUE(gate.onStatus(*centered, static_cast<double>(round)));
    EXPECT_TRUE(gate.handoffDecision().handoff_allowed)
        << "round " << round << " success must remain handoff-eligible";
  }
  // Only a *further* request reports exhaustion; the localizer may still be in
  // its confirmation window after round 3.
  EXPECT_EQ(gate.beginRoundAt(100.0), fl::WaistScanGate::BeginResult::kExhausted);
  EXPECT_TRUE(gate.exhausted());
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
}

TEST(WaistGate, FailureLatchesAcrossRounds) {
  fl::WaistScanGate gate(true, 3, 0.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  auto failed = parse(statusPayload(1, 1, 1, "FAILED", false, "center_timeout"));
  ASSERT_TRUE(failed);
  ASSERT_TRUE(gate.onStatus(*failed, 1.0));
  EXPECT_TRUE(gate.failed());
  EXPECT_EQ(gate.beginRoundAt(100.0), fl::WaistScanGate::BeginResult::kFailed);
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
  // A late CENTERED from the failed round must not resurrect the gate.
  auto late = parse(statusPayload(1, 1, 1, "CENTERED", true, "c"));
  ASSERT_TRUE(late);
  EXPECT_FALSE(gate.onStatus(*late, 101.0));
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
}

TEST(WaistGate, StoppedStatusIsNotSuccessButDoesNotLatchFailure) {
  fl::WaistScanGate gate(true, 3, 0.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  auto stopped = parse(statusPayload(1, 1, 1, "STOPPED", false, "legacy_stop"));
  ASSERT_TRUE(stopped);
  ASSERT_TRUE(gate.onStatus(*stopped, 1.0));
  EXPECT_FALSE(gate.armed());
  EXPECT_FALSE(gate.failed());
  EXPECT_FALSE(gate.handoffDecision().handoff_allowed);
}

TEST(WaistGate, OneOutstandingRequestAtATime) {
  fl::WaistScanGate gate(true, 3, 0.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  EXPECT_EQ(gate.beginRoundAt(0.1), fl::WaistScanGate::BeginResult::kPending);
  EXPECT_EQ(gate.round(), 1u);
}

TEST(WaistProtocol, RequestPayloadRoundTripsThroughStatusFormat) {
  fl::WaistScanGate gate(true, 3, 0.0);
  ASSERT_EQ(gate.beginRoundAt(0.0), fl::WaistScanGate::BeginResult::kStarted);
  EXPECT_EQ(gate.requestPayload(), "session=1;request=1;round=1;command=SCAN");
  auto centered = parse(statusPayload(gate.session(), gate.request(),
                                      gate.round(), "CENTERED", true, "c"));
  EXPECT_TRUE(centered.has_value());
}
