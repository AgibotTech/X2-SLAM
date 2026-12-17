#!/usr/bin/env python3
"""ROS-independent waist-scan logic.

This module is deliberately free of rclpy/aimdk_msgs imports so the safety and
protocol rules can be unit-tested offline.  ``waist_scan_helper.py`` is a thin
adapter around it.

Design rules encoded here (see the waist-scan plan):

* Absolute, configurable neutral: the three targets are always
  ``zero + pi/4 -> zero - pi/4 -> zero``; the starting angle is never used as a
  baseline, so repeated rounds cannot accumulate drift.
* A segment only counts as settled when the angle error and the measured speed
  stay inside their limits for ``settle_hold_sec`` over at least
  ``settle_min_samples`` distinct, strictly newer feedback samples.  Duplicate
  or old samples never extend the settle window.
* A failed scan segment never short-circuits the return to neutral.  The return
  is attempted independently and, if that fails, the round is latched as a
  terminal failure (callers must not retry automatically).
* Rounds are bounded, the cooldown is measured from the confirmed neutral
  settle, and a successful final round is allowed to finish its localization
  window instead of being reported as exhausted.
* Robot posture is only preserved when its command mapping has been explicitly
  verified.  With an unverified mapping, a nonzero pitch/roll posture is
  refused instead of being guessed at or silently zeroed.
* The legacy ``std_msgs/Bool`` trigger/done pair can never authorize a handoff.
"""

import math
import re
from dataclasses import dataclass
from typing import Tuple


# ---------------------------------------------------------------------------
# Limits and enums shared with the helper adapter.
# ---------------------------------------------------------------------------

BODY_POSE_UNKNOWN = 0
BODY_POSE_STAND = 1
BODY_POSE_LIE_FACE_UP = 2
BODY_POSE_LIE_FACE_DOWN = 3
BODY_POSE_SIT = 4
BODY_POSE_SQUAT = 5
BODY_POSE_FALLING = 6
FSM_STABLE = 4
PLAYER_IDLE = 0
CONTROL_AREA_WAIST = 8
JOINT_ERROR_NONE = 0

PROTOCOL_VERSION = '1'
REQUEST_COMMANDS = ('SCAN', 'STOP', 'ABORT')
STATUS_PHASES = (
    'HELLO', 'READY', 'BUSY', 'COOLDOWN', 'RUNNING',
    'CENTERED', 'FAILED', 'EXHAUSTED', 'STOPPED',
)
PHASE_CENTERED = 'CENTERED'
PHASE_FAILED = 'FAILED'
PHASE_EXHAUSTED = 'EXHAUSTED'
PHASE_STOPPED = 'STOPPED'
PHASE_RUNNING = 'RUNNING'
PHASE_COOLDOWN = 'COOLDOWN'
PHASE_READY = 'READY'

# The old Bool "done" signal is informational only.  Kept as a named constant
# so callers and tests can state explicitly that it authorizes nothing.
LEGACY_BOOL_AUTHORIZES_HANDOFF = False


class ConfigError(ValueError):
    """Raised when a parameter is missing, non-finite, or out of bounds."""


def _number(name, value, low, high, allow_equal=True):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError('%s must be a number' % name)
    number = float(value)
    if not math.isfinite(number):
        raise ConfigError('%s must be finite' % name)
    if allow_equal:
        ok = low <= number <= high
    else:
        ok = low < number < high
    if not ok:
        raise ConfigError('%s=%r outside [%r, %r]' % (name, value, low, high))
    return number


def _integer(name, value, low, high):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigError('%s must be an integer' % name)
    if not low <= value <= high:
        raise ConfigError('%s=%r outside [%r, %r]' % (name, value, low, high))
    return int(value)


@dataclass(frozen=True)
class ScanConfig:
    """Validated numeric parameters.

    Defaults use the measured robot deadband: 0.035 rad settle tolerance, 0.035 rad/s velocity
    limit, 0.5 s / 5 fresh samples, 5 s round cooldown, 3 rounds.
    """

    zero_rad: float = 0.0
    settle_tolerance_rad: float = 0.035
    sweep_tolerance_rad: float = 0.04
    settle_velocity_rad_s: float = 0.035
    settle_hold_sec: float = 0.5
    settle_min_samples: int = 5
    segment_timeout_sec: float = 10.0
    center_timeout_sec: float = 10.0
    max_initial_yaw_rad: float = 0.6
    max_return_yaw_rad: float = 1.35
    round_cooldown_sec: float = 5.0
    max_rounds: int = 3
    feedback_timeout_sec: float = 0.5
    state_timeout_sec: float = 1.0
    posture_zero_tolerance_rad: float = math.radians(2.0)
    feedback_wait_sec: float = 15.0
    input_priority: int = 80
    publish_rate_hz: float = 50.0

    def validated(self):
        zero = _number('zero_rad', self.zero_rad, -math.pi, math.pi)
        tolerance = _number('settle_tolerance_rad', self.settle_tolerance_rad,
                            0.001, 0.35)
        sweep_tolerance = _number('sweep_tolerance_rad', self.sweep_tolerance_rad,
                                  0.001, 0.1)
        velocity = _number('settle_velocity_rad_s', self.settle_velocity_rad_s,
                           0.001, 2.0)
        hold = _number('settle_hold_sec', self.settle_hold_sec, 0.1, 10.0)
        min_samples = _integer('settle_min_samples', self.settle_min_samples,
                               2, 100)
        segment = _number('segment_timeout_sec', self.segment_timeout_sec,
                          0.5, 60.0)
        center = _number('center_timeout_sec', self.center_timeout_sec,
                         0.5, 60.0)
        max_initial = _number('max_initial_yaw_rad', self.max_initial_yaw_rad,
                              0.05, 2.0)
        if max_initial < tolerance:
            raise ConfigError('max_initial_yaw_rad must be >= settle tolerance')
        max_return = _number('max_return_yaw_rad', self.max_return_yaw_rad,
                             math.pi / 4.0, math.pi)
        if max_return < max_initial:
            raise ConfigError('max_return_yaw_rad must be >= max_initial_yaw_rad')
        cooldown = _number('round_cooldown_sec', self.round_cooldown_sec,
                           0.0, 60.0)
        max_rounds = _integer('max_rounds', self.max_rounds, 1, 10)
        feedback_timeout = _number('feedback_timeout_sec',
                                   self.feedback_timeout_sec, 0.05, 5.0)
        state_timeout = _number('state_timeout_sec', self.state_timeout_sec,
                                0.05, 10.0)
        posture_tolerance = _number('posture_zero_tolerance_rad',
                                    self.posture_zero_tolerance_rad, 0.0, 0.2)
        feedback_wait = _number('feedback_wait_sec', self.feedback_wait_sec,
                                0.1, 60.0)
        priority = _integer('input_priority', self.input_priority, 0, 100)
        rate = _number('publish_rate_hz', self.publish_rate_hz, 5.0, 100.0)
        return ScanConfig(
            zero_rad=zero,
            settle_tolerance_rad=tolerance,
            sweep_tolerance_rad=sweep_tolerance,
            settle_velocity_rad_s=velocity,
            settle_hold_sec=hold,
            settle_min_samples=min_samples,
            segment_timeout_sec=segment,
            center_timeout_sec=center,
            max_initial_yaw_rad=max_initial,
            max_return_yaw_rad=max_return,
            round_cooldown_sec=cooldown,
            max_rounds=max_rounds,
            feedback_timeout_sec=feedback_timeout,
            state_timeout_sec=state_timeout,
            posture_zero_tolerance_rad=posture_tolerance,
            feedback_wait_sec=feedback_wait,
            input_priority=priority,
            publish_rate_hz=rate,
        )


# ---------------------------------------------------------------------------
# Feedback freshness / settle gate.
# ---------------------------------------------------------------------------

class SettleTracker:
    """Multi-sample settle gate.

    ``observe`` is fed one feedback sample per control tick.  A sample only
    counts when its key is strictly newer than the last one and the angle error
    and measured speed are both inside the configured limits.  The hold timer
    starts at the first compliant sample, so a single point (or a burst of
    duplicate samples) can never satisfy the gate.
    """

    def __init__(self, tolerance_rad, velocity_limit_rad_s, hold_sec,
                 min_samples):
        self.tolerance_rad = float(tolerance_rad)
        self.velocity_limit_rad_s = float(velocity_limit_rad_s)
        self.hold_sec = float(hold_sec)
        self.min_samples = int(min_samples)
        self.reset()

    def reset(self):
        self._last_key = None
        self._window_start = None
        self._count = 0
        self.settled = False

    def observe(self, target_rad, now_sec, sample_key, position_rad,
                velocity_rad_s):
        if self.settled:
            return True
        if sample_key is not None and self._last_key is not None:
            if sample_key <= self._last_key:
                # Duplicate or out-of-order sample: it must not extend the
                # hold window or count towards the sample minimum.
                return False
        if sample_key is not None:
            self._last_key = sample_key
        if not (math.isfinite(position_rad) and math.isfinite(now_sec) and
                math.isfinite(velocity_rad_s) and math.isfinite(target_rad)):
            self._window_start = None
            self._count = 0
            return False
        if abs(position_rad - target_rad) > self.tolerance_rad:
            self._window_start = None
            self._count = 0
            return False
        if abs(velocity_rad_s) > self.velocity_limit_rad_s:
            self._window_start = None
            self._count = 0
            return False
        if self._window_start is None:
            self._window_start = now_sec
            self._count = 1
        else:
            self._count += 1
        if (self._count >= self.min_samples and
                now_sec - self._window_start >= self.hold_sec):
            self.settled = True
        return self.settled


def estimate_velocity(previous_key, previous_sec, previous_yaw, sample_key,
                      now_sec, yaw):
    """Return |dyaw/dt| for a distinct sample pair, else ``None``.

    ``None`` means "no new information" (duplicate key or non-positive dt);
    callers must not treat it as a zero-velocity sample.
    """
    if previous_key is None or previous_sec is None:
        return None
    if sample_key is None or sample_key == previous_key:
        return None
    dt = now_sec - previous_sec
    if not math.isfinite(dt) or dt <= 0.0:
        return None
    dyaw = yaw - previous_yaw
    if not math.isfinite(dyaw):
        return None
    return abs(dyaw) / dt


# ---------------------------------------------------------------------------
# Absolute scan sequence.
# ---------------------------------------------------------------------------

class ScanCycle:
    """Ordered absolute targets for one round.

    Targets never depend on the measured start angle.  ``advance(False)`` skips
    straight to the neutral target (never skips the return), and the neutral
    target is always the last step.
    """

    def __init__(self, zero_rad):
        self.zero_rad = float(zero_rad)
        self.targets = (self.zero_rad + math.pi / 4.0,
                        self.zero_rad - math.pi / 4.0,
                        self.zero_rad)
        self.index = 0
        self.scan_ok = True
        self._done = False

    @property
    def current(self):
        return self.targets[self.index]

    @property
    def at_neutral(self):
        return self.index == len(self.targets) - 1

    @property
    def done(self):
        return self._done

    def advance(self, segment_ok):
        if self._done:
            return
        if not segment_ok:
            self.scan_ok = False
            # Skip any remaining sweep segments, but never the return.
            self.index = len(self.targets) - 1
            return
        if self.index >= len(self.targets) - 1:
            self._done = True
            return
        self.index += 1


# ---------------------------------------------------------------------------
# Robot sample + safety evaluation.
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class RobotSample:
    key: int
    now_sec: float
    yaw: float
    pitch: float
    roll: float
    joint_errors: Tuple[int, ...]
    state_age_sec: float
    feedback_age_sec: float
    body_pose: int
    fsm_state: int
    squat_enable: bool
    squat_offset: float
    player_state: int
    control_area: int

    def finite(self):
        return math.isfinite(self.yaw) and math.isfinite(self.now_sec)


@dataclass(frozen=True)
class SafetyResult:
    allowed: bool
    reason: str


def _posture_nonzero(sample, tolerance):
    return (abs(sample.pitch) > tolerance or abs(sample.roll) > tolerance)


def _check_common(sample, config):
    if sample is None:
        return SafetyResult(False, 'no_feedback')
    if not sample.finite():
        return SafetyResult(False, 'non_finite_feedback')
    if not (math.isfinite(sample.state_age_sec) and
            math.isfinite(sample.feedback_age_sec)):
        return SafetyResult(False, 'non_finite_freshness')
    if sample.state_age_sec > config.state_timeout_sec:
        return SafetyResult(False, 'stale_mc_state')
    if sample.feedback_age_sec > config.feedback_timeout_sec:
        return SafetyResult(False, 'stale_joint_feedback')
    if sample.body_pose != BODY_POSE_STAND:
        return SafetyResult(False, 'posture_not_standing')
    if sample.fsm_state != FSM_STABLE:
        return SafetyResult(False, 'fsm_not_stable')
    if sample.squat_enable or abs(sample.squat_offset) > 0.01:
        return SafetyResult(False, 'crouched')
    if sample.player_state != PLAYER_IDLE:
        return SafetyResult(False, 'upper_body_motion')
    if int(sample.control_area) & CONTROL_AREA_WAIST:
        return SafetyResult(False, 'waist_control_busy')
    for code in sample.joint_errors:
        if int(code) != JOINT_ERROR_NONE:
            return SafetyResult(False, 'joint_error')
    return SafetyResult(True, '')


def check_start(sample, config, axis_map_verified=False):
    """Full precondition check before any motion."""
    result = _check_common(sample, config)
    if not result.allowed:
        return result
    if abs(sample.yaw - config.zero_rad) > config.max_initial_yaw_rad:
        return SafetyResult(False, 'initial_yaw_out_of_range')
    # The pitch/roll joint feedback is read to preserve the operator's stance.
    # Unknown posture is refused (never guessed, never zeroed); a verified
    # mapping is required to command a nonzero one.
    if not (math.isfinite(sample.pitch) and math.isfinite(sample.roll)):
        return SafetyResult(False, 'posture_unknown')
    if (_posture_nonzero(sample, config.posture_zero_tolerance_rad) and
            not axis_map_verified):
        return SafetyResult(False, 'unverified_pitch_roll_mapping')
    return SafetyResult(True, '')


def check_runtime(sample, config):
    """Per-tick check while a command stream is being published."""
    return _check_common(sample, config)


def validate_sign(name, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError('%s must be -1 or 1' % name)
    number = float(value)
    if not math.isfinite(number) or abs(abs(number) - 1.0) > 1e-9:
        raise ConfigError('%s must be exactly -1 or 1' % name)
    return number


@dataclass(frozen=True)
class PoseCommand:
    """Normalized body-pose command; defaults keep every other axis put."""

    source: str
    twist_waist: float
    bend_forward: float = 0.0
    bend_sideways: float = 0.0
    raise_head: float = 0.0
    turn_head: float = 0.0
    tilt_head: float = 0.0
    stand_height: float = 0.0
    waist_absolute: bool = True
    head_absolute: bool = False


def posture_command_values(pitch_rad, roll_rad, config, axis_map_verified,
                           pitch_sign=1.0, roll_sign=1.0):
    """Map the captured waist pitch/roll snapshot onto the body-pose fields.

    The mapping is only applied when it was explicitly verified.  Otherwise a
    nonzero posture is rejected and an exactly-neutral posture maps to zeros;
    the feedback is never used to silently zero the physical posture.
    """
    pitch = float(pitch_rad)
    roll = float(roll_rad)
    if not (math.isfinite(pitch) and math.isfinite(roll)):
        raise ConfigError('posture must be finite')
    nonzero = _posture_nonzero(
        RobotSample(0, 0.0, 0.0, pitch, roll, (), 0.0, 0.0, BODY_POSE_STAND,
                    FSM_STABLE, False, 0.0, PLAYER_IDLE, 0),
        config.posture_zero_tolerance_rad)
    if nonzero and not axis_map_verified:
        raise ConfigError('pitch/roll command mapping is not verified')
    if not axis_map_verified:
        return 0.0, 0.0
    pitch_sign = validate_sign('pitch_sign', pitch_sign)
    roll_sign = validate_sign('roll_sign', roll_sign)
    return pitch_sign * pitch, roll_sign * roll


def compose_command(target_rad, snapshot_pitch, snapshot_roll, config,
                    axis_map_verified, source, pitch_sign=1.0,
                    roll_sign=1.0):
    bend_forward, bend_sideways = posture_command_values(
        snapshot_pitch, snapshot_roll, config, axis_map_verified, pitch_sign,
        roll_sign)
    return PoseCommand(
        source=source,
        twist_waist=float(target_rad),
        bend_forward=bend_forward,
        bend_sideways=bend_sideways,
        raise_head=0.0,
        turn_head=0.0,
        tilt_head=0.0,
        stand_height=0.0,
        waist_absolute=True,
        head_absolute=False,
    )


# ---------------------------------------------------------------------------
# Standard-message protocol (std_msgs/String payload, key=value;...).
# ---------------------------------------------------------------------------

_MAX_PAYLOAD = 512
_MAX_REASON = 160
_REASON_RE = re.compile(r'^[A-Za-z0-9_.:-]*$')
_UINT_RE = re.compile(r'^[0-9]{1,20}$')


class ProtocolError(ValueError):
    pass


def _sanitize_reason(reason):
    text = '' if reason is None else str(reason)
    text = text.replace(';', '_').replace('=', '_')
    text = ''.join(ch if ch.isprintable() and not ch.isspace() else '_'
                   for ch in text)
    if not _REASON_RE.match(text):
        text = re.sub(r'[^A-Za-z0-9_.:-]', '_', text)
    return text[:_MAX_REASON]


def _parse_pairs(payload, expected_keys):
    if not isinstance(payload, str):
        raise ProtocolError('payload must be text')
    if not payload or len(payload) > _MAX_PAYLOAD:
        raise ProtocolError('payload length')
    pairs = {}
    for item in payload.split(';'):
        if not item:
            raise ProtocolError('empty field')
        if item.count('=') != 1:
            raise ProtocolError('malformed field')
        key, value = item.split('=', 1)
        if not key or key != key.strip() or value != value.strip():
            raise ProtocolError('whitespace in field')
        key = key.lower()
        if key in pairs:
            raise ProtocolError('duplicate key')
        pairs[key] = value
    if set(pairs.keys()) != set(expected_keys):
        raise ProtocolError('unexpected key set')
    return pairs


def _parse_uint(pairs, key, maximum):
    value = pairs[key]
    if not _UINT_RE.match(value):
        raise ProtocolError('bad %s' % key)
    number = int(value)
    if number > maximum:
        raise ProtocolError('bad %s' % key)
    return number


@dataclass(frozen=True)
class ScanRequest:
    session: int
    request: int
    round: int
    command: str


@dataclass(frozen=True)
class ScanStatus:
    session: int
    request: int
    round: int
    phase: str
    ok: bool
    reason: str


def format_request(request):
    command = str(request.command).upper()
    if command not in REQUEST_COMMANDS:
        raise ProtocolError('bad command')
    return ('session=%d;request=%d;round=%d;command=%s' %
            (int(request.session), int(request.request), int(request.round),
             command))


def parse_request(payload):
    pairs = _parse_pairs(payload, ('session', 'request', 'round', 'command'))
    command = pairs['command'].upper()
    if command not in REQUEST_COMMANDS:
        raise ProtocolError('bad command')
    return ScanRequest(
        session=_parse_uint(pairs, 'session', 2 ** 64 - 1),
        request=_parse_uint(pairs, 'request', 2 ** 64 - 1),
        round=_parse_uint(pairs, 'round', 99),
        command=command,
    )


def format_status(status):
    phase = str(status.phase).upper()
    if phase not in STATUS_PHASES:
        raise ProtocolError('bad phase')
    return ('session=%d;request=%d;round=%d;phase=%s;ok=%d;reason=%s' %
            (int(status.session), int(status.request), int(status.round),
             phase, 1 if status.ok else 0, _sanitize_reason(status.reason)))


def parse_status(payload):
    pairs = _parse_pairs(
        payload, ('session', 'request', 'round', 'phase', 'ok', 'reason'))
    phase = pairs['phase'].upper()
    if phase not in STATUS_PHASES:
        raise ProtocolError('bad phase')
    ok_text = pairs['ok']
    if ok_text not in ('0', '1'):
        raise ProtocolError('bad ok')
    reason = pairs['reason']
    if len(reason) > _MAX_REASON or not _REASON_RE.match(reason):
        raise ProtocolError('bad reason')
    if ok_text == '1' and phase != PHASE_CENTERED:
        raise ProtocolError('ok=1 is only valid for CENTERED')
    return ScanStatus(
        session=_parse_uint(pairs, 'session', 2 ** 64 - 1),
        request=_parse_uint(pairs, 'request', 2 ** 64 - 1),
        round=_parse_uint(pairs, 'round', 99),
        phase=phase,
        ok=(ok_text == '1'),
        reason=reason,
    )


def legacy_bool_authorizes_handoff():
    """The old Bool ``done=true`` path is compatibility noise, not success."""
    return LEGACY_BOOL_AUTHORIZES_HANDOFF


# ---------------------------------------------------------------------------
# Round budget / cooldown.
# ---------------------------------------------------------------------------

class RoundTracker:
    """Per-session round budget.

    Duplicate or coalesced triggers never reset the count.  The cooldown starts
    only after a round has both scanned successfully and confirmed the neutral
    settle.  A third successful round stays usable; ``exhausted`` is reported
    only when another round is actually requested.
    """

    def __init__(self, config):
        self.config = config
        self.session = None
        self.rounds_started = 0
        self.rounds_completed = 0
        self.rounds_succeeded = 0
        self.failed = False
        self.exhausted = False
        self.cooldown_until = 0.0
        self._recent_requests = []

    def reset(self, session):
        self.session = int(session)
        self.rounds_started = 0
        self.rounds_completed = 0
        self.rounds_succeeded = 0
        self.failed = False
        self.exhausted = False
        self.cooldown_until = 0.0
        self._recent_requests = []

    def _seen(self, session, request_id):
        return (session, request_id) in self._recent_requests

    def _remember(self, session, request_id):
        self._recent_requests.append((session, request_id))
        if len(self._recent_requests) > 32:
            self._recent_requests = self._recent_requests[-32:]

    def cooldown_remaining(self, now_sec):
        return max(0.0, self.cooldown_until - now_sec)

    def accept(self, session, request_id, now_sec):
        """Return one of: start, duplicate, cooldown, failed, exhausted.

        ``duplicate`` means this request id was already handled (or is the
        active one); callers must not start a second motion path.
        """
        if self.session is None or int(session) != self.session:
            self.reset(session)
        if self._seen(session, request_id):
            return 'duplicate'
        if self.failed:
            return 'failed'
        if now_sec < self.cooldown_until:
            return 'cooldown'
        if self.rounds_started >= self.config.max_rounds:
            self.failed = True
            self.exhausted = True
            return 'exhausted'
        self._remember(session, request_id)
        self.rounds_started += 1
        return 'start'

    def note_round_done(self, scan_ok, centered, now_sec):
        self.rounds_completed += 1
        if not scan_ok:
            # A failed sweep is terminal even if the independent return worked.
            self.failed = True
            return
        if not centered:
            self.failed = True
            return
        self.rounds_succeeded += 1
        # Cooldown is measured from the confirmed neutral settle.
        self.cooldown_until = now_sec + self.config.round_cooldown_sec

    def can_handoff(self):
        return (not self.failed and self.rounds_completed > 0 and
                self.rounds_succeeded == self.rounds_completed)


# ---------------------------------------------------------------------------
# Pure round runner (adapter protocol consumed by waist_scan_helper.py).
# ---------------------------------------------------------------------------

SEGMENT_SETTLED = 'settled'
SEGMENT_TIMEOUT = 'timeout'
SEGMENT_UNSAFE = 'unsafe'
SEGMENT_CANCELED = 'canceled'

# Upper bound for the stop/signal return. launch grants 15 s SIGTERM grace;
# this 10 s return plus the 2 s service cleanup fits inside it.
MAX_STOP_RETURN_SEC = 10.0
SERVICE_CLEANUP_SEC = 2.0


@dataclass(frozen=True)
class RoundResult:
    scan_ok: bool
    centered: bool
    safe: bool
    canceled: bool
    reason: str


class RoundRunner:
    """Execute one round through an injected RobotIO.

    ``RobotIO`` must provide: ``now()``, ``sleep(sec)``, ``read_sample()``
    (latest cached ``RobotSample`` or None), ``publish(PoseCommand)``,
    ``emit(phase, reason)``, ``stop_requested()`` and ``ownership_ok()``.
    Keeping the motion in this class makes the whole loop testable with a fake
    clock and robot.
    """

    def __init__(self, config, axis_map_verified=False, pitch_sign=1.0,
                 roll_sign=1.0, source='pcd_waist_scan'):
        self.config = config
        self.axis_map_verified = bool(axis_map_verified)
        self.pitch_sign = validate_sign('pitch_sign', pitch_sign)
        self.roll_sign = validate_sign('roll_sign', roll_sign)
        self.source = source

    # -- helpers ---------------------------------------------------------
    def _wait_for_sample(self, io):
        deadline = io.now() + self.config.feedback_wait_sec
        while io.now() < deadline:
            if io.stop_requested():
                return None
            sample = io.read_sample()
            if sample is not None:
                return sample
            io.sleep(0.05)
        return None

    def _snapshot(self, sample):
        return sample.pitch, sample.roll

    # -- public ----------------------------------------------------------
    def run_round(self, io, cancel_requested=None):
        """Run one full round; never raises for expected safety outcomes.

        Terminal FAILED/CENTERED status is published by the caller (which owns
        the request ids); this only emits RUNNING progress.
        """
        stop = cancel_requested or io.stop_requested
        sample = self._wait_for_sample(io)
        if sample is None:
            if stop():
                return RoundResult(False, False, True, True,
                                   'canceled_before_start')
            return RoundResult(False, False, False, False, 'no_fresh_feedback')

        if not io.ownership_ok():
            return RoundResult(False, False, False, False, 'not_control_owner')

        start = check_start(sample, self.config, self.axis_map_verified)
        if not start.allowed:
            return RoundResult(False, False, True, False, start.reason)
        snapshot_pitch, snapshot_roll = self._snapshot(sample)

        cycle = ScanCycle(self.config.zero_rad)
        while not cycle.done:
            target = cycle.current
            is_neutral = cycle.at_neutral
            timeout = (self.config.center_timeout_sec if is_neutral
                       else self.config.segment_timeout_sec)
            outcome, reason = self._drive(
                io, target, timeout, snapshot_pitch, snapshot_roll, stop)
            if outcome == SEGMENT_CANCELED:
                # Operator/handoff stop: only a bounded return is allowed, and
                # only while the robot is still in a safe state.
                centered, center_reason = self._center_on_stop(
                    io, snapshot_pitch, snapshot_roll)
                return RoundResult(False, centered, centered, True,
                                   center_reason)
            if outcome == SEGMENT_UNSAFE:
                return RoundResult(False, False, False, False, reason)
            if outcome == SEGMENT_TIMEOUT:
                if is_neutral:
                    return RoundResult(False, False, True, False,
                                       'center_timeout')
                # Failed sweep segment: do not stop here.  The cycle skips to
                # the neutral target and attempts the return independently.
                cycle.advance(False)
                io.emit(PHASE_RUNNING, 'segment_' + reason)
                continue
            # SEGMENT_SETTLED
            if is_neutral:
                cycle.advance(True)
                io.emit(PHASE_RUNNING, 'neutral_settled')
                return RoundResult(cycle.scan_ok, True, True, False,
                                   'centered' if cycle.scan_ok else
                                   'scan_failed_centered')
            cycle.advance(True)

        return RoundResult(False, False, True, False, 'no_neutral_target')

    # -- internals -------------------------------------------------------
    def center_only(self, io):
        """Bounded, safety-gated return used for a stop with no active round.

        Returns ``(centered, reason)``.  Never publishes unless every runtime
        safety check passes; refuses a huge angle error rather than sweeping it
        back blindly.
        """
        sample = io.read_sample()
        if sample is None:
            return False, 'no_feedback'
        runtime = check_runtime(sample, self.config)
        if not runtime.allowed:
            return False, 'unsafe_' + runtime.reason
        if not io.ownership_ok():
            return False, 'no_control'
        if abs(sample.yaw - self.config.zero_rad) <= \
                self.config.settle_tolerance_rad:
            return True, 'already_centered'
        if abs(sample.yaw - self.config.zero_rad) > self.config.max_return_yaw_rad:
            return False, 'return_out_of_range'
        outcome, reason = self._drive(
            io, self.config.zero_rad,
            min(self.config.center_timeout_sec, MAX_STOP_RETURN_SEC),
            sample.pitch, sample.roll, lambda: False)
        if outcome == SEGMENT_SETTLED:
            return True, 'centered_on_stop'
        return False, 'stop_center_' + reason

    def _center_on_stop(self, io, snapshot_pitch, snapshot_roll):
        # A stop never starts a second thread; this is the same call path.
        sample = io.read_sample()
        if sample is None:
            return False, 'stop_no_feedback'
        runtime = check_runtime(sample, self.config)
        if not runtime.allowed:
            return False, 'stop_unsafe_' + runtime.reason
        if not io.ownership_ok():
            return False, 'stop_no_control'
        # The stop-time return is additionally bounded by how far the waist may
        # be from neutral: a huge angle error means the pose is not a normal
        # scan excursion, so do not sweep it back blindly.
        if abs(sample.yaw - self.config.zero_rad) > self.config.max_return_yaw_rad:
            return False, 'stop_return_out_of_range'
        outcome, reason = self._drive(
            io, self.config.zero_rad,
            min(self.config.center_timeout_sec, MAX_STOP_RETURN_SEC),
            snapshot_pitch, snapshot_roll, lambda: False)
        if outcome == SEGMENT_SETTLED:
            return True, 'centered_on_stop'
        return False, 'stop_center_' + reason

    def _drive(self, io, target, timeout_sec, snapshot_pitch, snapshot_roll,
               stop_requested):
        tracker = SettleTracker(
            (self.config.settle_tolerance_rad
             if target == self.config.zero_rad else self.config.sweep_tolerance_rad),
            self.config.settle_velocity_rad_s,
            self.config.settle_hold_sec,
            self.config.settle_min_samples)
        deadline = io.now() + timeout_sec
        previous = None
        period = 1.0 / self.config.publish_rate_hz
        while io.now() < deadline:
            if stop_requested():
                return SEGMENT_CANCELED, 'stop_requested'
            sample = io.read_sample()
            if sample is None:
                io.sleep(period)
                continue
            runtime = check_runtime(sample, self.config)
            if not runtime.allowed:
                return SEGMENT_UNSAFE, runtime.reason
            if not io.ownership_ok():
                return SEGMENT_UNSAFE, 'control_lost'
            command = compose_command(
                target, snapshot_pitch, snapshot_roll, self.config,
                self.axis_map_verified, self.source, self.pitch_sign,
                self.roll_sign)
            io.publish(command)
            velocity = 0.0
            if previous is not None:
                estimate = estimate_velocity(
                    previous[0], previous[1], previous[2], sample.key,
                    sample.now_sec, sample.yaw)
                if estimate is None:
                    # Duplicate/stale feedback: publish the command (the MC
                    # timeout is kept alive) but do not accumulate settle time.
                    io.sleep(period)
                    continue
                velocity = estimate
            previous = (sample.key, sample.now_sec, sample.yaw)
            if tracker.observe(target, sample.now_sec, sample.key, sample.yaw,
                               velocity):
                return SEGMENT_SETTLED, 'settled'
            io.sleep(period)
        return SEGMENT_TIMEOUT, 'timeout'
