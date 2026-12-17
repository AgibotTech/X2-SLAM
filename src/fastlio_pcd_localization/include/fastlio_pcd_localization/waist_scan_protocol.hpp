#pragma once

// Waist-scan request/status protocol and handoff gate.
//
// The helper previously signalled completion with std_msgs/Bool.  A Bool cannot
// be correlated with a request, so a stale or unrelated ``true`` could be read
// as "this sweep succeeded".  The replacement is a strictly parsed
// ``std_msgs/String`` payload:
//
//   request: session=<id>;request=<id>;round=<n>;command=SCAN|STOP|ABORT
//   status:  session=<id>;request=<id>;round=<n>;phase=<P>;ok=<0|1>;reason=<r>
//
// The legacy Bool is accepted only for compatibility logging and never
// authorizes a handoff (``legacyBoolAuthorizesHandoff()`` is a compile-time
// false).  This header has no ROS dependencies so the gate can be exercised by
// a plain gtest binary.

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fastlio_pcd_localization {

enum class WaistPhase : std::uint8_t {
  kUnknown = 0,
  kHello,
  kReady,
  kBusy,
  kCooldown,
  kRunning,
  kCentered,
  kFailed,
  kExhausted,
  kStopped,
};

inline const char* waistPhaseName(WaistPhase phase) {
  switch (phase) {
    case WaistPhase::kHello: return "HELLO";
    case WaistPhase::kReady: return "READY";
    case WaistPhase::kBusy: return "BUSY";
    case WaistPhase::kCooldown: return "COOLDOWN";
    case WaistPhase::kRunning: return "RUNNING";
    case WaistPhase::kCentered: return "CENTERED";
    case WaistPhase::kFailed: return "FAILED";
    case WaistPhase::kExhausted: return "EXHAUSTED";
    case WaistPhase::kStopped: return "STOPPED";
    case WaistPhase::kUnknown: break;
  }
  return "UNKNOWN";
}

inline std::optional<WaistPhase> parseWaistPhase(const std::string& text) {
  if (text == "HELLO") return WaistPhase::kHello;
  if (text == "READY") return WaistPhase::kReady;
  if (text == "BUSY") return WaistPhase::kBusy;
  if (text == "COOLDOWN") return WaistPhase::kCooldown;
  if (text == "RUNNING") return WaistPhase::kRunning;
  if (text == "CENTERED") return WaistPhase::kCentered;
  if (text == "FAILED") return WaistPhase::kFailed;
  if (text == "EXHAUSTED") return WaistPhase::kExhausted;
  if (text == "STOPPED") return WaistPhase::kStopped;
  return std::nullopt;
}

struct WaistStatus {
  std::uint64_t session{0};
  std::uint64_t request{0};
  unsigned round{0};
  WaistPhase phase{WaistPhase::kUnknown};
  bool ok{false};
  std::string reason;
};

namespace waist_detail {

inline bool parseUnsigned(const std::string& text, std::uint64_t* out,
                          std::uint64_t maximum) {
  if (text.empty() || text.size() > 20) return false;
  std::uint64_t value = 0;
  for (char character : text) {
    if (!std::isdigit(static_cast<unsigned char>(character))) return false;
    const std::uint64_t digit = static_cast<std::uint64_t>(character - '0');
    if (value > (maximum - digit) / 10) return false;
    value = value * 10 + digit;
  }
  *out = value;
  return true;
}

inline bool parsePairs(const std::string& payload,
                       const std::vector<std::string>& expected,
                       std::vector<std::pair<std::string, std::string>>* out) {
  if (payload.empty() || payload.size() > 512) return false;
  out->clear();
  std::size_t start = 0;
  while (start <= payload.size()) {
    std::size_t end = payload.find(';', start);
    if (end == std::string::npos) end = payload.size();
    const std::string item = payload.substr(start, end - start);
    if (item.empty()) return false;
    const std::size_t equals = item.find('=');
    if (equals == std::string::npos ||
        item.find('=', equals + 1) != std::string::npos) {
      return false;
    }
    std::string key = item.substr(0, equals);
    std::string value = item.substr(equals + 1);
    for (std::size_t index = 0; index < key.size(); ++index) {
      key[index] = static_cast<char>(
          std::tolower(static_cast<unsigned char>(key[index])));
    }
    out->emplace_back(key, value);
    if (end == payload.size()) break;
    start = end + 1;
  }
  if (out->size() != expected.size()) return false;
  for (const auto& entry : *out) {
    bool found = false;
    for (const auto& key : expected) {
      if (entry.first == key) {
        found = true;
        break;
      }
    }
    if (!found) return false;
  }
  for (const auto& key : expected) {
    std::size_t count = 0;
    for (const auto& entry : *out) {
      if (entry.first == key) ++count;
    }
    if (count != 1) return false;
  }
  return true;
}

inline bool reasonValid(const std::string& reason) {
  if (reason.size() > 160) return false;
  for (char character : reason) {
    const bool allowed =
        std::isalnum(static_cast<unsigned char>(character)) ||
        character == '_' || character == '.' || character == ':' ||
        character == '-';
    if (!allowed) return false;
  }
  return true;
}

}  // namespace waist_detail

inline std::optional<WaistStatus> parseWaistStatus(const std::string& payload) {
  std::vector<std::pair<std::string, std::string>> pairs;
  if (!waist_detail::parsePairs(
          payload, {"session", "request", "round", "phase", "ok", "reason"},
          &pairs)) {
    return std::nullopt;
  }
  WaistStatus status;
  std::string phase;
  std::string ok;
  std::uint64_t round = 0;
  for (const auto& entry : pairs) {
    if (entry.first == "session" &&
        !waist_detail::parseUnsigned(entry.second, &status.session,
                                     UINT64_MAX)) {
      return std::nullopt;
    }
    if (entry.first == "request" &&
        !waist_detail::parseUnsigned(entry.second, &status.request,
                                     UINT64_MAX)) {
      return std::nullopt;
    }
    if (entry.first == "round" &&
        (!waist_detail::parseUnsigned(entry.second, &round, 99))) {
      return std::nullopt;
    }
    if (entry.first == "phase") phase = entry.second;
    if (entry.first == "ok") ok = entry.second;
    if (entry.first == "reason") status.reason = entry.second;
  }
  const auto parsed_phase = parseWaistPhase(phase);
  if (!parsed_phase) return std::nullopt;
  status.phase = *parsed_phase;
  status.round = static_cast<unsigned>(round);
  if (ok != "0" && ok != "1") return std::nullopt;
  status.ok = ok == "1";
  if (status.ok && status.phase != WaistPhase::kCentered) return std::nullopt;
  if (!waist_detail::reasonValid(status.reason)) return std::nullopt;
  return status;
}

inline std::string formatWaistRequest(std::uint64_t session,
                                      std::uint64_t request, unsigned round,
                                      const std::string& command) {
  return "session=" + std::to_string(session) +
         ";request=" + std::to_string(request) +
         ";round=" + std::to_string(round) + ";command=" + command;
}

inline bool legacyBoolAuthorizesHandoff() { return false; }

// Gate used by the localizer.  It remembers exactly one outstanding scan
// request; only a CENTERED/ok status carrying that session and request author-
// izes the cold-start handoff.  Failures latch, and a late success from a
// different request is ignored.
class WaistScanGate {
 public:
  enum class BeginResult {
    kStarted,
    kDisabled,
    kCooldown,
    kExhausted,
    kFailed,
    kPending,
  };

  struct Decision {
    bool handoff_allowed{true};
    bool abort_scan{false};
    std::string detail;
  };

  explicit WaistScanGate(bool enabled = false) : enabled_(enabled) {}
  WaistScanGate(bool enabled, unsigned max_rounds, double cooldown_sec)
      : enabled_(enabled),
        max_rounds_(max_rounds == 0 ? 1 : max_rounds),
        cooldown_sec_(cooldown_sec < 0.0 ? 0.0 : cooldown_sec) {}

  bool enabled() const { return enabled_; }
  void setEnabled(bool enabled) { enabled_ = enabled; }
  bool armed() const { return armed_; }
  bool confirmed() const { return confirmed_; }
  bool failed() const { return failed_; }
  bool exhausted() const { return exhausted_; }
  unsigned round() const { return round_; }
  std::uint64_t session() const { return session_; }
  std::uint64_t request() const { return request_; }

  // Starts the next round if the budget allows and (when a previous round has
  // centered) the cooldown measured from that confirmed settle has elapsed.
  // ``now_sec`` must be a monotonic clock reading.
  BeginResult beginRoundAt(double now_sec) {
    if (!enabled_) return BeginResult::kDisabled;
    if (failed_ || exhausted_) return BeginResult::kFailed;
    if (armed_ && !confirmed_) return BeginResult::kPending;
    if (round_ >= max_rounds_) {
      exhausted_ = true;
      failed_ = true;
      return BeginResult::kExhausted;
    }
    if (last_centered_sec_ && round_ > 0 &&
        now_sec - *last_centered_sec_ < cooldown_sec_) {
      return BeginResult::kCooldown;
    }
    ++round_;
    ++request_;
    armed_ = true;
    confirmed_ = false;
    failed_ = false;
    exhausted_ = false;
    return BeginResult::kStarted;
  }

  // No status at all within the localizer's result budget: fail closed.
  bool markResultTimeout() {
    if (!enabled_ || confirmed_ || failed_) return false;
    failed_ = true;
    armed_ = false;
    return true;
  }

  double cooldownRemaining(double now_sec) const {
    if (!last_centered_sec_) return 0.0;
    return std::max(0.0, cooldown_sec_ - (now_sec - *last_centered_sec_));
  }

  std::string requestPayload() const {
    return formatWaistRequest(session_, request_, round_, "SCAN");
  }
  std::string stopPayload() const {
    return formatWaistRequest(session_, request_, round_, "STOP");
  }

  // Feed a parsed status.  Returns true when it affected the gate (matching
  // session/request); stale/foreign statuses are ignored.
  bool onStatus(const WaistStatus& status, double now_sec = 0.0) {
    if (!enabled_ || !armed_) return false;
    if (status.session != session_ || status.request != request_) return false;
    switch (status.phase) {
      case WaistPhase::kCentered:
        if (status.ok && !failed_) {
          confirmed_ = true;
          armed_ = false;
          last_centered_sec_ = now_sec;
        }
        return true;
      case WaistPhase::kFailed:
      case WaistPhase::kExhausted:
        failed_ = true;
        if (status.phase == WaistPhase::kExhausted) exhausted_ = true;
        armed_ = false;
        return true;
      case WaistPhase::kStopped:
        // Cancelled before a completed sweep: never a handoff success.
        armed_ = false;
        return true;
      default:
        return true;
    }
  }

  // Called when the localizer's settle gate times out.  With waist scanning
  // enabled, an unconfirmed or failed waist must fail closed: no handoff and no
  // silent retry.
  Decision onSettleTimeout() {
    Decision decision;
    if (!enabled_) {
      decision.handoff_allowed = true;
      decision.detail = "waist_scan_disabled";
      return decision;
    }
    if (failed_ || exhausted_ || !confirmed_) {
      failed_ = true;
      decision.handoff_allowed = false;
      decision.abort_scan = armed_;
      decision.detail = exhausted_ ? "waist_scan_exhausted"
                                   : "waist_scan_unconfirmed";
      armed_ = false;
      return decision;
    }
    decision.handoff_allowed = true;
    decision.detail = "waist_scan_confirmed";
    return decision;
  }

  // Gate consulted by the settle path before publishing initialpose.
  Decision handoffDecision() {
    Decision decision;
    if (!enabled_) {
      decision.handoff_allowed = true;
      decision.detail = "waist_scan_disabled";
      return decision;
    }
    if (failed_ || exhausted_) {
      decision.handoff_allowed = false;
      decision.detail = "waist_scan_failed";
      return decision;
    }
    if (!confirmed_) {
      decision.handoff_allowed = false;
      decision.detail = "waist_scan_pending";
      return decision;
    }
    decision.handoff_allowed = true;
    decision.detail = "waist_scan_confirmed";
    return decision;
  }

 private:
  bool enabled_{false};
  bool armed_{false};
  bool confirmed_{false};
  bool failed_{false};
  bool exhausted_{false};
  unsigned round_{0};
  unsigned max_rounds_{3};
  std::uint64_t session_{1};
  std::uint64_t request_{0};
  double cooldown_sec_{5.0};
  std::optional<double> last_centered_sec_;
};

}  // namespace fastlio_pcd_localization
