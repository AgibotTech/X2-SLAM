#!/usr/bin/env python3
"""Offline unit tests for waist_scan_logic (no ROS, no robot)."""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

import waist_scan_logic as wl  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def sample(yaw=0.0, key=1, now=0.0, pitch=0.0, roll=0.0,
           body_pose=wl.BODY_POSE_STAND, fsm=wl.FSM_STABLE, squat=False,
           squat_offset=0.0, player=wl.PLAYER_IDLE, area=0, errors=(),
           state_age=0.0, feedback_age=0.0):
    return wl.RobotSample(
        key=key, now_sec=now, yaw=yaw, pitch=pitch, roll=roll,
        joint_errors=tuple(errors), state_age_sec=state_age,
        feedback_age_sec=feedback_age, body_pose=body_pose, fsm_state=fsm,
        squat_enable=squat, squat_offset=squat_offset, player_state=player,
        control_area=area)


def config(**overrides):
    values = {
        field: getattr(wl.ScanConfig(), field)
        for field in wl.ScanConfig.__dataclass_fields__
    }
    values.update(overrides)
    return wl.ScanConfig(**values).validated()


class FakeIO:
    """Deterministic fake robot for RoundRunner.

    The simulated joint moves toward each *published absolute target* at a
    fixed rate, so the settle gate sees real samples.  A tick advances the fake
    clock by ``period``.
    """

    def __init__(self, start_yaw=0.0, rate=1.0, period=0.02, pitch=0.0,
                 roll=0.0, unsafe_at=None, stop_at=None, ownership=True,
                 duplicate_every=0):
        self.yaw = start_yaw
        self.rate = rate
        self.period = period
        self.clock = 0.0
        self.key = 0
        self.target = start_yaw
        self.pitch = pitch
        self.roll = roll
        self.unsafe_at = unsafe_at
        self.stop_at = stop_at
        self.ownership = ownership
        self.duplicate_every = duplicate_every
        self.commands = []
        self.phases = []
        self.ticks = 0
        self.freeze_after = None
        self._stop = False

    # RobotIO protocol
    def now(self):
        return self.clock

    def sleep(self, seconds):
        self.clock += max(seconds, self.period)

    def read_sample(self):
        self.key += 1
        if self.duplicate_every and self.ticks % self.duplicate_every == 0:
            # Reuse the previous key: this sample must not count towards settle.
            self.key -= 1
        return sample(yaw=self.yaw, key=self.key, now=self.clock,
                      pitch=self.pitch, roll=self.roll)

    def publish(self, command):
        self.commands.append(command)
        self.target = command.twist_waist
        self.ticks += 1
        if self.freeze_after is not None and self.ticks > self.freeze_after:
            return
        if self.stop_at is not None and self.ticks >= self.stop_at:
            self._stop = True
        step = self.rate * self.period
        delta = self.target - self.yaw
        if abs(delta) <= step:
            self.yaw = self.target
        else:
            self.yaw += math.copysign(step, delta)

    def emit(self, phase, reason):
        self.phases.append((phase, reason))

    def stop_requested(self):
        return self._stop

    def ownership_ok(self):
        return self.ownership


# ---------------------------------------------------------------------------
# Absolute targets / drift
# ---------------------------------------------------------------------------

def test_scan_cycle_uses_absolute_targets_and_never_start_angle():
    cycle = wl.ScanCycle(0.0)
    assert cycle.targets == (pytest.approx(math.pi / 4),
                             pytest.approx(-math.pi / 4), 0.0)
    cycle = wl.ScanCycle(0.2)
    assert cycle.targets == (pytest.approx(0.2 + math.pi / 4),
                             pytest.approx(0.2 - math.pi / 4),
                             pytest.approx(0.2))


def test_rounds_do_not_accumulate_drift():
    # A start offset and a chatter-prone robot must not shift the targets:
    # every round's last target is exactly the configured neutral.
    cfg = config()
    io = FakeIO(start_yaw=-0.25)
    runner = wl.RoundRunner(cfg)
    for _ in range(cfg.max_rounds):
        io.clock += cfg.round_cooldown_sec
        result = runner.run_round(io)
        assert result.scan_ok and result.centered
        assert io.commands[-1].twist_waist == pytest.approx(cfg.zero_rad)
    assert io.yaw == pytest.approx(cfg.zero_rad, abs=cfg.settle_tolerance_rad)
    # No command ever used the starting angle as a baseline.
    assert all(abs(c.twist_waist) <= math.pi / 4 + 1e-9 for c in io.commands)


# ---------------------------------------------------------------------------
# Settle gate
# ---------------------------------------------------------------------------

def test_single_sample_never_settles():
    tracker = wl.SettleTracker(0.02, 0.035, 0.5, 5)
    assert not tracker.observe(0.0, 0.0, 1, 0.0, 0.0)
    assert not tracker.settled


def test_duplicate_or_old_samples_do_not_extend_settle():
    tracker = wl.SettleTracker(0.02, 0.035, 0.5, 3)
    assert not tracker.observe(0.0, 0.0, 5, 0.0, 0.0)
    # Same key repeated for a long time: hold time advances in wall clock but
    # the duplicate samples must be ignored, so it never settles.
    for t in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6):
        assert not tracker.observe(0.0, t, 5, 0.0, 0.0)
    # Older key is also ignored.
    assert not tracker.observe(0.0, 0.7, 4, 0.0, 0.0)
    assert not tracker.settled


def test_settle_requires_fresh_samples_and_hold_time():
    tracker = wl.SettleTracker(0.02, 0.035, 0.5, 4)
    times = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5]
    outcomes = [tracker.observe(0.0, t, 1 + i, 0.0, 0.0)
                for i, t in enumerate(times)]
    # Enough samples but not enough hold time yet.
    assert outcomes[:5] == [False] * 5
    assert outcomes[5] is True


def test_velocity_not_settled_blocks_success():
    tracker = wl.SettleTracker(0.02, 0.035, 0.2, 2)
    assert not tracker.observe(0.0, 0.0, 1, 0.0, 0.2)   # too fast
    assert not tracker.observe(0.0, 1.0, 2, 0.0, 0.2)
    assert not tracker.settled


def test_angle_outside_tolerance_resets_window():
    tracker = wl.SettleTracker(0.02, 0.035, 0.3, 2)
    assert not tracker.observe(0.0, 0.0, 1, 0.0, 0.0)
    assert not tracker.observe(0.0, 0.2, 2, 0.5, 0.0)   # far away -> reset
    assert not tracker.observe(0.0, 0.3, 3, 0.0, 0.0)   # new window
    assert not tracker.observe(0.0, 0.4, 4, 0.0, 0.0)   # 0.1 s < 0.3 hold
    assert tracker.observe(0.0, 0.6, 5, 0.0, 0.0)


def test_non_finite_sample_never_counts():
    tracker = wl.SettleTracker(0.02, 0.035, 0.1, 2)
    assert not tracker.observe(0.0, 0.0, 1, float('nan'), 0.0)
    assert not tracker.observe(0.0, 0.2, 2, 0.0, float('inf'))
    assert not tracker.settled


def test_estimate_velocity_rejects_duplicate_and_bad_dt():
    assert wl.estimate_velocity(None, None, 0.0, 1, 1.0, 0.0) is None
    assert wl.estimate_velocity(1, 0.0, 0.0, 1, 1.0, 0.0) is None
    assert wl.estimate_velocity(1, 1.0, 0.0, 2, 1.0, 0.0) is None
    assert wl.estimate_velocity(1, 0.0, 0.0, 2, 0.1, 0.01) == pytest.approx(0.1)


# ---------------------------------------------------------------------------
# Safety preconditions
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('kwargs,reason', [
    (dict(state_age=5.0), 'stale_mc_state'),
    (dict(feedback_age=5.0), 'stale_joint_feedback'),
    (dict(body_pose=wl.BODY_POSE_SQUAT), 'posture_not_standing'),
    (dict(body_pose=wl.BODY_POSE_UNKNOWN), 'posture_not_standing'),
    (dict(fsm=5), 'fsm_not_stable'),
    (dict(fsm=0), 'fsm_not_stable'),
    (dict(squat=True), 'crouched'),
    (dict(squat_offset=-0.3), 'crouched'),
    (dict(player=1), 'upper_body_motion'),
    (dict(area=wl.CONTROL_AREA_WAIST), 'waist_control_busy'),
    (dict(errors=(0x02,)), 'joint_error'),
])
def test_unknown_or_unsafe_posture_blocks(kwargs, reason):
    cfg = config()
    result = wl.check_start(sample(**kwargs), cfg)
    assert not result.allowed
    assert result.reason == reason


def test_initial_yaw_out_of_range_blocks():
    cfg = config()
    assert not wl.check_start(sample(yaw=0.7), cfg).allowed
    assert wl.check_start(sample(yaw=0.4), cfg).allowed


def test_nonzero_posture_without_verified_mapping_blocks():
    cfg = config()
    result = wl.check_start(sample(pitch=0.1), cfg, axis_map_verified=False)
    assert not result.allowed
    assert result.reason == 'unverified_pitch_roll_mapping'
    result = wl.check_start(sample(roll=-0.1), cfg, axis_map_verified=False)
    assert result.reason == 'unverified_pitch_roll_mapping'


def test_neutral_posture_passes_without_mapping():
    cfg = config()
    result = wl.check_start(sample(pitch=0.0, roll=0.0), cfg,
                            axis_map_verified=False)
    assert result.allowed


def test_unknown_posture_feedback_blocks():
    cfg = config()
    result = wl.check_start(sample(pitch=float('nan')), cfg)
    assert not result.allowed
    assert result.reason == 'posture_unknown'


def test_verified_mapping_preserves_posture_in_commands():
    cfg = config()
    pitch, roll = 0.12, -0.05
    command = wl.compose_command(0.3, pitch, roll, cfg, True, 'src')
    assert command.bend_forward == pytest.approx(pitch)
    assert command.bend_sideways == pytest.approx(roll)
    assert command.twist_waist == pytest.approx(0.3)
    assert command.stand_height == 0.0
    assert command.waist_absolute is True
    assert command.head_absolute is False
    assert command.raise_head == 0.0 and command.turn_head == 0.0
    assert command.tilt_head == 0.0


def test_verified_mapping_sign_override():
    cfg = config()
    forward, sideways = wl.posture_command_values(
        pitch_rad=0.1, roll_rad=0.2, config=cfg, axis_map_verified=True,
        pitch_sign=-1.0, roll_sign=1.0)
    assert forward == pytest.approx(-0.1)
    assert sideways == pytest.approx(0.2)
    with pytest.raises(wl.ConfigError):
        wl.validate_sign('pitch_sign', 0.5)


def test_unverified_mapping_never_emits_nonzero_posture():
    cfg = config()
    with pytest.raises(wl.ConfigError):
        wl.posture_command_values(0.05, 0.0, cfg, False)
    # An exactly-neutral snapshot maps to zero, not to a guessed value.
    assert wl.posture_command_values(0.0, 0.0, cfg, False) == (0.0, 0.0)


def test_unverified_mapping_preserves_nonzero_posture_by_not_moving():
    # The user requirement: preserve posture, never zero it.  With an unverified
    # mapping the only safe action is to refuse; verify via run_round.
    cfg = config()
    io = FakeIO(pitch=0.08)
    runner = wl.RoundRunner(cfg, axis_map_verified=False)
    result = runner.run_round(io)
    assert result.reason == 'unverified_pitch_roll_mapping'
    assert io.commands == []


# ---------------------------------------------------------------------------
# Failure behaviour
# ---------------------------------------------------------------------------

def test_segment_failure_does_not_short_circuit_return():
    cfg = config(segment_timeout_sec=0.5)
    # Moves far too slowly to reach +45 before its segment timeout, but fast
    # enough to return afterwards.
    io = FakeIO(start_yaw=0.0, rate=0.05)
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.scan_ok is False
    assert result.centered is True
    assert result.safe is True
    assert result.reason == 'scan_failed_centered'
    assert io.commands[-1].twist_waist == pytest.approx(cfg.zero_rad)
    # The neutral target was still attempted after the failed sweep segment.
    targets = [c.twist_waist for c in io.commands]
    assert max(targets) > 0.0
    assert min(targets) <= 0.0


def test_return_failure_is_reported_not_successful():
    cfg = config(segment_timeout_sec=0.5, center_timeout_sec=0.5)
    # The waist sweeps out but then stops responding away from neutral.
    io = FakeIO(start_yaw=0.0, rate=1.0)
    io.freeze_after = 40
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.centered is False
    assert result.scan_ok is False
    assert result.reason == 'center_timeout'


def test_unsafe_state_aborts_without_forcing_return():
    cfg = config()
    io = FakeIO(start_yaw=0.0)
    calls = {'n': 0}

    orig = io.read_sample

    def read_sample():
        calls['n'] += 1
        s = orig()
        if calls['n'] > 3:
            return wl.RobotSample(
                key=s.key, now_sec=s.now_sec, yaw=s.yaw, pitch=0.0, roll=0.0,
                joint_errors=(0x04,), state_age_sec=0.0, feedback_age_sec=0.0,
                body_pose=wl.BODY_POSE_STAND, fsm_state=wl.FSM_STABLE,
                squat_enable=False, squat_offset=0.0,
                player_state=wl.PLAYER_IDLE, control_area=0)
        return s
    io.read_sample = read_sample

    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.safe is False
    assert result.centered is False
    assert result.reason == 'joint_error'
    # Commands stopped; no forced-return drive after the unsafe sample.
    published = len(io.commands)
    assert published <= calls['n'] - 1


def test_control_loss_stops_command_stream():
    cfg = config()
    io = FakeIO(start_yaw=0.0)
    io.ownership = False
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.reason == 'not_control_owner'
    assert io.commands == []


def test_stop_requests_bounded_return_only_when_safe():
    cfg = config()
    io = FakeIO(start_yaw=0.4, stop_at=5)
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.canceled is True
    assert result.centered is True
    assert result.reason == 'centered_on_stop'
    assert abs(io.yaw) <= cfg.settle_tolerance_rad + 0.02


def test_stop_without_safe_feedback_does_not_move():
    cfg = config()
    io = FakeIO(start_yaw=0.4)
    io.stop_requested = lambda: True
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.canceled is True
    assert result.centered is False
    assert io.commands == []


def test_stop_return_out_of_range_is_refused():
    cfg = config(max_return_yaw_rad=0.8)
    io = FakeIO(start_yaw=0.0)
    calls = {'n': 0}

    def read_sample():
        calls['n'] += 1
        # Valid start, then the waist is somehow far from neutral when the stop
        # arrives.
        yaw = 0.0 if calls['n'] == 1 else 1.2
        return sample(yaw=yaw, key=calls['n'], now=io.clock)
    io.read_sample = read_sample

    def publish(command):
        io.commands.append(command)
        io._stop = True
    io.publish = publish
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.canceled is True
    assert result.centered is False
    assert result.reason == 'stop_return_out_of_range'


def test_no_fresh_feedback_fails_before_motion():
    cfg = config(feedback_wait_sec=0.1)
    io = FakeIO()
    io.read_sample = lambda: None
    runner = wl.RoundRunner(cfg)
    result = runner.run_round(io)
    assert result.reason == 'no_fresh_feedback'
    assert io.commands == []


# ---------------------------------------------------------------------------
# center_only (bounded stop-time return)
# ---------------------------------------------------------------------------

def test_center_only_returns_when_safe():
    cfg = config()
    io = FakeIO(start_yaw=0.3)
    runner = wl.RoundRunner(cfg)
    centered, reason = runner.center_only(io)
    assert centered is True
    assert reason == 'centered_on_stop'
    assert io.yaw == pytest.approx(0.0, abs=cfg.settle_tolerance_rad)


def test_center_only_refuses_unsafe_or_stale_state():
    cfg = config()
    io = FakeIO(start_yaw=0.3)
    io.read_sample = lambda: wl.RobotSample(
        key=1, now_sec=io.clock, yaw=0.3, pitch=0.0, roll=0.0,
        joint_errors=(), state_age_sec=0.0, feedback_age_sec=9.0,
        body_pose=wl.BODY_POSE_STAND, fsm_state=wl.FSM_STABLE,
        squat_enable=False, squat_offset=0.0, player_state=wl.PLAYER_IDLE,
        control_area=0)
    runner = wl.RoundRunner(cfg)
    centered, reason = runner.center_only(io)
    assert centered is False
    assert reason == 'unsafe_stale_joint_feedback'
    assert io.commands == []


def test_center_only_refuses_out_of_range_angle():
    cfg = config(max_return_yaw_rad=0.8)
    io = FakeIO(start_yaw=0.3)
    io.read_sample = lambda: sample(yaw=1.1, key=1, now=io.clock)
    runner = wl.RoundRunner(cfg)
    centered, reason = runner.center_only(io)
    assert centered is False
    assert reason == 'return_out_of_range'
    assert io.commands == []


def test_center_only_reports_already_centered_without_moving():
    cfg = config()
    io = FakeIO(start_yaw=0.01)
    runner = wl.RoundRunner(cfg)
    centered, reason = runner.center_only(io)
    assert centered is True
    assert reason == 'already_centered'
    assert io.commands == []


def test_center_only_requires_ownership():
    cfg = config()
    io = FakeIO(start_yaw=0.3, ownership=False)
    runner = wl.RoundRunner(cfg)
    centered, reason = runner.center_only(io)
    assert centered is False
    assert reason == 'no_control'
    assert io.commands == []


# ---------------------------------------------------------------------------
# Round budget / cooldown
# ---------------------------------------------------------------------------

def test_cooldown_starts_from_confirmed_settle():
    cfg = config(round_cooldown_sec=5.0)
    tracker = wl.RoundTracker(cfg)
    assert tracker.accept(7, 1, 100.0) == 'start'
    tracker.note_round_done(True, True, 110.0)
    assert tracker.cooldown_remaining(110.0) == pytest.approx(5.0)
    assert tracker.accept(7, 2, 114.9) == 'cooldown'
    assert tracker.accept(7, 2, 115.0) == 'start'
    # Duplicate trigger during cooldown is not a new round.
    assert tracker.accept(7, 2, 116.0) == 'duplicate'


def test_duplicate_and_coalesced_triggers_do_not_reset_budget():
    cfg = config(max_rounds=2, round_cooldown_sec=0.0)
    tracker = wl.RoundTracker(cfg)
    assert tracker.accept(1, 1, 0.0) == 'start'
    assert tracker.accept(1, 1, 0.0) == 'duplicate'
    tracker.note_round_done(True, True, 1.0)
    assert tracker.accept(1, 2, 2.0) == 'start'
    assert tracker.accept(1, 2, 2.0) == 'duplicate'
    tracker.note_round_done(True, True, 3.0)
    assert tracker.rounds_started == 2


def test_successful_third_round_is_not_immediately_exhausted():
    cfg = config(max_rounds=3, round_cooldown_sec=0.0)
    tracker = wl.RoundTracker(cfg)
    for request in (1, 2, 3):
        assert tracker.accept(1, request, float(request)) == 'start'
        tracker.note_round_done(True, True, float(request))
    # The third success must stay usable for the localization window.
    assert tracker.can_handoff() is True
    assert tracker.failed is False
    # Only a further request reports exhaustion.
    assert tracker.accept(1, 4, 10.0) == 'exhausted'
    assert tracker.can_handoff() is False


def test_failed_round_latches_and_blocks_handoff():
    cfg = config(max_rounds=3, round_cooldown_sec=0.0)
    tracker = wl.RoundTracker(cfg)
    assert tracker.accept(1, 1, 0.0) == 'start'
    tracker.note_round_done(False, True, 1.0)
    assert tracker.failed is True
    assert tracker.can_handoff() is False
    assert tracker.accept(1, 2, 2.0) == 'failed'


def test_new_session_resets_budget():
    cfg = config(max_rounds=1, round_cooldown_sec=0.0)
    tracker = wl.RoundTracker(cfg)
    assert tracker.accept(1, 1, 0.0) == 'start'
    tracker.note_round_done(False, True, 1.0)
    assert tracker.accept(2, 1, 2.0) == 'start'


def test_legacy_session_cannot_bypass_budget_by_replaying_request_ids():
    # Legacy Bool triggers reuse a fixed session and only increment the request
    # id; a reset session reusing that id must not be mistaken for a duplicate
    # of the old one (dedupe keys on session+request).
    cfg = config(max_rounds=2, round_cooldown_sec=0.0)
    tracker = wl.RoundTracker(cfg)
    assert tracker.accept(0, 1, 0.0) == 'start'
    tracker.note_round_done(True, True, 1.0)
    assert tracker.accept(0, 2, 2.0) == 'start'
    tracker.note_round_done(True, True, 3.0)
    assert tracker.accept(0, 3, 4.0) == 'exhausted'


# ---------------------------------------------------------------------------
# Parameter validation
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('kwargs', [
    dict(zero_rad=float('nan')),
    dict(zero_rad=float('inf')),
    dict(settle_tolerance_rad=0.0),
    dict(settle_tolerance_rad=-0.1),
    dict(settle_velocity_rad_s=float('nan')),
    dict(settle_velocity_rad_s=0.0),
    dict(settle_hold_sec=0.0),
    dict(settle_min_samples=1),
    dict(settle_min_samples=2.5),
    dict(segment_timeout_sec=float('inf')),
    dict(segment_timeout_sec=0.1),
    dict(center_timeout_sec=-1.0),
    dict(max_initial_yaw_rad=0.0),
    dict(max_initial_yaw_rad=0.01),
    dict(max_return_yaw_rad=0.1),
    dict(round_cooldown_sec=float('nan')),
    dict(max_rounds=0),
    dict(max_rounds=11),
    dict(feedback_timeout_sec=0.0),
    dict(state_timeout_sec=0.0),
    dict(posture_zero_tolerance_rad=-0.1),
    dict(feedback_wait_sec=0.0),
    dict(input_priority=-1),
    dict(input_priority=101),
    dict(publish_rate_hz=1.0),
])
def test_invalid_parameters_are_rejected(kwargs):
    with pytest.raises(wl.ConfigError):
        config(**kwargs)


def test_defaults_match_plan():
    cfg = wl.ScanConfig().validated()
    assert cfg.zero_rad == 0.0
    assert cfg.settle_tolerance_rad == pytest.approx(0.035)
    assert cfg.settle_velocity_rad_s == pytest.approx(0.035)
    assert cfg.settle_hold_sec == pytest.approx(0.5)
    assert cfg.settle_min_samples >= 2
    assert cfg.round_cooldown_sec == pytest.approx(5.0)
    assert cfg.max_rounds == 3


# ---------------------------------------------------------------------------
# Protocol
# ---------------------------------------------------------------------------

def test_request_round_trip_and_strictness():
    payload = wl.format_request(wl.ScanRequest(2, 9, 1, 'SCAN'))
    assert payload == 'session=2;request=9;round=1;command=SCAN'
    parsed = wl.parse_request(payload)
    assert parsed == wl.ScanRequest(2, 9, 1, 'SCAN')
    for bad in ('', 'session=2;request=9;round=1',
                'session=2;request=9;round=1;command=MOVE',
                'session=2;request=9;round=1;command=SCAN;extra=1',
                'session=2;request=9;request=9;round=1;command=SCAN',
                'session=-1;request=9;round=1;command=SCAN',
                'session=2;request=9;round=999;command=SCAN',
                'session=2; request=9;round=1;command=SCAN'):
        with pytest.raises(wl.ProtocolError):
            wl.parse_request(bad)


def test_status_round_trip_and_strictness():
    payload = wl.format_status(wl.ScanStatus(2, 9, 1, 'CENTERED', True, 'ok'))
    assert payload == ('session=2;request=9;round=1;phase=CENTERED;ok=1;'
                       'reason=ok')
    parsed = wl.parse_status(payload)
    assert parsed.phase == 'CENTERED' and parsed.ok is True
    for bad in (payload.replace('CENTERED', 'SUCCESS'),
                payload.replace('ok=1', 'ok=2'),
                payload.replace('session=2', 'session=x'),
                payload.replace('reason=ok', 'reason=bad;reason=x'),
                'session=2;request=9;round=1;phase=FAILED;ok=1;reason=x'):
        with pytest.raises(wl.ProtocolError):
            wl.parse_status(bad)


def test_status_reason_is_sanitized():
    payload = wl.format_status(
        wl.ScanStatus(1, 1, 1, 'FAILED', False, 'bad;reason=evil'))
    parsed = wl.parse_status(payload)
    assert ';' not in parsed.reason
    assert '=' not in parsed.reason


def test_legacy_bool_never_authorizes_handoff():
    assert wl.legacy_bool_authorizes_handoff() is False
    assert wl.LEGACY_BOOL_AUTHORIZES_HANDOFF is False


def test_sweep_endpoint_tracking_error_does_not_relax_neutral_gate():
    class BiasedIO(FakeIO):
        def publish(self, command):
            super().publish(command)
            # Reproduce the robot's ~0.031 rad tracking error at +/-45 deg.
            if command.twist_waist:
                self.yaw = command.twist_waist - math.copysign(.031, command.twist_waist)
    cfg = config(settle_tolerance_rad=.02)
    io = BiasedIO()
    result = wl.RoundRunner(cfg).run_round(io)
    assert result.scan_ok and result.centered
    assert abs(io.yaw - cfg.zero_rad) <= cfg.settle_tolerance_rad
    assert cfg.settle_tolerance_rad < .031 < cfg.sweep_tolerance_rad


def test_neutral_error_beyond_strict_tolerance_still_fails():
    class BiasedIO(FakeIO):
        def publish(self, command):
            super().publish(command)
            self.yaw = command.twist_waist + .031
    result = wl.RoundRunner(config(settle_tolerance_rad=.02)).run_round(BiasedIO())
    assert not result.centered
    assert result.reason == 'center_timeout'
