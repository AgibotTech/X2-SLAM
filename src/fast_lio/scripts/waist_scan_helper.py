#!/usr/bin/env python3
"""Waist-scan helper node for PCD cold-start relocalization.

The safety logic and the request/status protocol live in
``waist_scan_logic.py`` (ROS-free and unit-tested).  This file is only the
rclpy/aimdk_msgs adapter: feedback caching, input-source ownership, the
serialized worker, signal handling and the bounded cleanup sequence.

Topics
  subscribes  /pcd_localizer/waist_scan_request   std_msgs/String
              payload: session=<id>;request=<id>;round=<n>;command=SCAN|STOP
  publishes   /pcd_localizer/waist_scan_status    std_msgs/String
              payload: session=<id>;request=<id>;round=<n>;phase=<P>;ok=<0|1>;reason=<r>
  publishes   /aima/mc/body_pose                  aimdk_msgs/McBodyPose

The legacy ``std_msgs/Bool`` trigger is accepted only as a compatibility
request source, and the legacy Bool done signal is informational.  Neither is
used by the C++ localizer to authorize a handoff.

Signals: SIGINT/SIGTERM only request a stop.  The one worker thread performs a
bounded return to the configured neutral (only while feedback, control and
protection state stay valid), releases this node's input source, and only then
returns from ``main`` so rclpy shuts down.  Hardware is never disabled or
powered down here.
"""

import signal
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from aimdk_msgs.msg import (
    JointStateArray, McBodyPose, McCommonState, McInputAction,
    McServoControlMode,
)
from aimdk_msgs.srv import GetCurrentInputSource, SetMcInputSource

from waist_scan_logic import (
    PHASE_CENTERED, PHASE_COOLDOWN, PHASE_EXHAUSTED, PHASE_FAILED,
    PHASE_READY, PHASE_RUNNING, PHASE_STOPPED, ConfigError, ProtocolError,
    RobotSample, RoundRunner, RoundTracker, ScanConfig, ScanRequest,
    ScanStatus, format_status, parse_request,
)

INPUT_SOURCE_NAME = 'pcd_waist_scan'
BODY_POSE_TOPIC = '/aima/mc/body_pose'
JOINT_STATE_TOPIC = '/aima/hal/joint/waist/state'
COMMON_STATE_TOPIC = '/aima/mc/common/state'
REQUEST_TOPIC = '/pcd_localizer/waist_scan_request'
STATUS_TOPIC = '/pcd_localizer/waist_scan_status'
LEGACY_TRIGGER_TOPIC = '/pcd_localizer/waist_scan_trigger'
LEGACY_DONE_TOPIC = '/pcd_localizer/waist_scan_done'
INPUT_SOURCE_SERVICE = '/aimdk_5Fmsgs/srv/SetMcInputSource'
CURRENT_SOURCE_SERVICE = '/aimdk_5Fmsgs/srv/GetCurrentInputSource'

WAIST_JOINTS = ('waist_yaw_joint', 'waist_pitch_joint', 'waist_roll_joint')
SERVICE_CALL_TIMEOUT_SEC = 3.0
# Release of our own input source is capped at 2 s so a bounded 10 s return
# plus cleanup fits the launch SIGTERM grace (15 s) with margin.
SERVICE_CLEANUP_SEC = 2.0
OWNERSHIP_WINDOW_SEC = 3.0
SHUTDOWN_DEADLINE_SEC = 12.0
RUNNING_REASON = 'round_in_progress'
# Reserved session id for the legacy Bool compatibility path.  The protocol
# session starts at 1 (C++ WaistScanGate), so 0 can never collide.
LEGACY_SESSION = 0


class WaistScanHelper(Node):
    def __init__(self):
        super().__init__('waist_scan_helper')

        defaults = ScanConfig()
        self.declare_parameter('waist_scan_zero_rad', defaults.zero_rad)
        self.declare_parameter('waist_scan_settle_tolerance_rad',
                               defaults.settle_tolerance_rad)
        self.declare_parameter('waist_scan_sweep_tolerance_rad',
                               defaults.sweep_tolerance_rad)
        self.declare_parameter('waist_scan_settle_velocity_rad_s',
                               defaults.settle_velocity_rad_s)
        self.declare_parameter('waist_scan_settle_hold_sec',
                               defaults.settle_hold_sec)
        self.declare_parameter('waist_scan_settle_min_samples',
                               defaults.settle_min_samples)
        self.declare_parameter('waist_scan_segment_timeout_sec',
                               defaults.segment_timeout_sec)
        self.declare_parameter('waist_scan_center_timeout_sec',
                               defaults.center_timeout_sec)
        self.declare_parameter('waist_scan_max_initial_yaw_rad',
                               defaults.max_initial_yaw_rad)
        self.declare_parameter('waist_scan_max_return_yaw_rad',
                               defaults.max_return_yaw_rad)
        self.declare_parameter('waist_scan_round_cooldown_sec',
                               defaults.round_cooldown_sec)
        self.declare_parameter('waist_scan_max_rounds', defaults.max_rounds)
        self.declare_parameter('waist_scan_feedback_timeout_sec',
                               defaults.feedback_timeout_sec)
        self.declare_parameter('waist_scan_state_timeout_sec',
                               defaults.state_timeout_sec)
        self.declare_parameter('waist_scan_posture_zero_tolerance_rad',
                               defaults.posture_zero_tolerance_rad)
        self.declare_parameter('waist_scan_feedback_wait_sec',
                               defaults.feedback_wait_sec)
        self.declare_parameter('waist_scan_input_priority',
                               defaults.input_priority)
        self.declare_parameter('waist_scan_publish_rate_hz',
                               defaults.publish_rate_hz)
        # The McCommonState -> McBodyPose pitch/roll mapping is not verified by
        # any SDK example.  With the default false, a nonzero pitch/roll
        # posture is rejected instead of guessed at or silently zeroed.
        self.declare_parameter('waist_scan_axis_map_verified', False)

        try:
            self._config = ScanConfig(
                zero_rad=self.get_parameter('waist_scan_zero_rad').value,
                settle_tolerance_rad=self.get_parameter(
                    'waist_scan_settle_tolerance_rad').value,
                sweep_tolerance_rad=self.get_parameter(
                    'waist_scan_sweep_tolerance_rad').value,
                settle_velocity_rad_s=self.get_parameter(
                    'waist_scan_settle_velocity_rad_s').value,
                settle_hold_sec=self.get_parameter(
                    'waist_scan_settle_hold_sec').value,
                settle_min_samples=self.get_parameter(
                    'waist_scan_settle_min_samples').value,
                segment_timeout_sec=self.get_parameter(
                    'waist_scan_segment_timeout_sec').value,
                center_timeout_sec=self.get_parameter(
                    'waist_scan_center_timeout_sec').value,
                max_initial_yaw_rad=self.get_parameter(
                    'waist_scan_max_initial_yaw_rad').value,
                max_return_yaw_rad=self.get_parameter(
                    'waist_scan_max_return_yaw_rad').value,
                round_cooldown_sec=self.get_parameter(
                    'waist_scan_round_cooldown_sec').value,
                max_rounds=self.get_parameter(
                    'waist_scan_max_rounds').value,
                feedback_timeout_sec=self.get_parameter(
                    'waist_scan_feedback_timeout_sec').value,
                state_timeout_sec=self.get_parameter(
                    'waist_scan_state_timeout_sec').value,
                posture_zero_tolerance_rad=self.get_parameter(
                    'waist_scan_posture_zero_tolerance_rad').value,
                feedback_wait_sec=self.get_parameter(
                    'waist_scan_feedback_wait_sec').value,
                input_priority=self.get_parameter(
                    'waist_scan_input_priority').value,
                publish_rate_hz=self.get_parameter(
                    'waist_scan_publish_rate_hz').value,
            ).validated()
        except (ConfigError, TypeError) as error:
            raise RuntimeError('invalid waist scan parameters: %s' % error)
        self._axis_map_verified = bool(
            self.get_parameter('waist_scan_axis_map_verified').value)

        self._lock = threading.Lock()
        self._source_lock = threading.Lock()
        self._yaw = float('nan')
        self._pitch = float('nan')
        self._roll = float('nan')
        self._joint_errors = ()
        self._joint_seen_mono = None
        self._body_pose = -1
        self._fsm_state = -1
        self._squat_enable = False
        self._squat_offset = 0.0
        self._player_state = -1
        self._control_area = 0
        self._state_seen_mono = None
        self._sample_key = 0

        self._body_pose_pub = self.create_publisher(
            McBodyPose, BODY_POSE_TOPIC, QoSProfile(
                depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE))
        self._status_pub = self.create_publisher(String, STATUS_TOPIC, 10)
        self._legacy_done_pub = self.create_publisher(Bool, LEGACY_DONE_TOPIC, 10)

        sensor_qos = QoSProfile(depth=1,
                                reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointStateArray, JOINT_STATE_TOPIC,
                                 self._on_joint_state, sensor_qos)
        state_qos = QoSProfile(depth=1,
                               reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(McCommonState, COMMON_STATE_TOPIC,
                                 self._on_common_state, state_qos)

        self.create_subscription(String, REQUEST_TOPIC, self._on_request, 10)
        self.create_subscription(Bool, LEGACY_TRIGGER_TOPIC,
                                 self._on_legacy_trigger, 10)

        self._set_source_client = self.create_client(
            SetMcInputSource, INPUT_SOURCE_SERVICE)
        self._get_source_client = self.create_client(
            GetCurrentInputSource, CURRENT_SOURCE_SERVICE)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)

        self._stop_event = threading.Event()
        self._work_event = threading.Event()
        self._shutdown_requested = threading.Event()
        self._worker_done = threading.Event()
        self._pending = None
        self._active = False
        self._ever_moved = False
        self._return_attempted = False
        self._exit_code = 0
        self._terminal_reported = False
        self._tracker = RoundTracker(self._config)
        self._runner = RoundRunner(
            self._config, axis_map_verified=self._axis_map_verified,
            source=INPUT_SOURCE_NAME)
        self._io = _RobotIO(self)
        self._registered_source = False
        self._ownership_lost = False
        self._first_command_mono = None
        self._legacy_request = 0
        self._last_session = 0
        self._last_request = 0
        self._last_round = 0

        self._worker = threading.Thread(
            target=self._worker_main, name='waist_scan_worker', daemon=True)
        self._worker.start()

        self.publish_status(ScanStatus(0, 0, 0, PHASE_READY, False, 'ready'))
        self.get_logger().info(
            'waist_scan_helper ready: zero=%.3f rad, %d rounds max, '
            'cooldown=%.1fs, axis_map_verified=%s' % (
                self._config.zero_rad, self._config.max_rounds,
                self._config.round_cooldown_sec, self._axis_map_verified))

    # ------------------------------------------------------------------ #
    # Feedback and state
    # ------------------------------------------------------------------ #
    def _on_joint_state(self, msg):
        values = {}
        errors = []
        state_value = getattr(getattr(msg, 'state', None), 'value', 0)
        if state_value:
            errors.append(int(state_value))
        for joint in msg.joints:
            if joint.name in WAIST_JOINTS:
                values[joint.name] = joint.position
                errors.append(int(joint.error_code))
        if 'waist_yaw_joint' not in values:
            return
        with self._lock:
            self._yaw = float(values['waist_yaw_joint'])
            self._joint_errors = tuple(errors)
            self._joint_seen_mono = time.monotonic()
            self._sample_key += 1

    def _on_common_state(self, msg):
        # McServoStatus.waist_{pitch,roll}_offset (rad) is the documented stance
        # feedback used to preserve the operator's posture.  The HAL waist joint
        # topic is not guaranteed to carry the pitch/roll joints.  The mapping
        # from these to bend_forward/bend_sideways is unverified, see
        # waist_scan_axis_map_verified.
        with self._lock:
            self._body_pose = int(msg.body_status.value)
            self._fsm_state = int(msg.fsm_state.current_state)
            servo = msg.servo_status
            self._squat_enable = bool(servo.squat_enable)
            self._squat_offset = float(servo.squat_offset)
            self._pitch = float(servo.waist_pitch_offset)
            self._roll = float(servo.waist_roll_offset)
            self._player_state = int(msg.motion_status.player_state.value)
            self._control_area = int(msg.motion_status.control_area.value)
            self._state_seen_mono = time.monotonic()

    def current_sample(self):
        now = time.monotonic()
        with self._lock:
            if self._joint_seen_mono is None:
                return None
            sample = RobotSample(
                key=self._sample_key,
                now_sec=now,
                yaw=self._yaw,
                pitch=self._pitch,
                roll=self._roll,
                joint_errors=self._joint_errors,
                state_age_sec=(now - self._state_seen_mono
                               if self._state_seen_mono is not None
                               else float('inf')),
                feedback_age_sec=now - self._joint_seen_mono,
                body_pose=self._body_pose,
                fsm_state=self._fsm_state,
                squat_enable=self._squat_enable,
                squat_offset=self._squat_offset,
                player_state=self._player_state,
                control_area=self._control_area,
            )
        if not sample.finite():
            return None
        return sample

    # ------------------------------------------------------------------ #
    # Requests / status
    # ------------------------------------------------------------------ #
    def publish_status(self, status):
        try:
            payload = format_status(status)
        except ProtocolError as error:
            self.get_logger().error('cannot format waist status: %s' % error)
            return
        self._status_pub.publish(String(data=payload))
        legacy = Bool()
        legacy.data = bool(status.ok and status.phase == PHASE_CENTERED)
        self._legacy_done_pub.publish(legacy)

    def _on_request(self, msg):
        try:
            request = parse_request(msg.data)
        except ProtocolError as error:
            self.get_logger().warn(
                'ignoring malformed waist scan request (%s): %r' %
                (error, msg.data[:80]))
            return
        self._last_session = request.session
        self._last_request = request.request
        self._last_round = request.round
        if request.command == 'STOP':
            # Cancel any running round (the worker performs the bounded
            # return); once it is done, exit normally.  This is also the
            # "handoff complete" path from the localizer.  A STOP supersedes a
            # still-pending SCAN so no round starts after it.
            self.request_stop('stop_requested')
            with self._lock:
                self._pending = request
            self._work_event.set()
            return
        with self._lock:
            if self._pending is not None:
                self.get_logger().warn(
                    'waist scan already pending; coalescing request %d' %
                    request.request)
                return
            self._pending = request
        self._work_event.set()

    def _on_legacy_trigger(self, msg):
        # Compatibility only.  Legacy Bool true == a new *request* in the fixed
        # legacy session; legacy false == stop/exit.  The session never changes
        # on repeat triggers, so replaying true cannot reset the round budget.
        # Never a handoff authorization.
        if msg.data:
            with self._lock:
                self._legacy_request += 1
                request = ScanRequest(LEGACY_SESSION, self._legacy_request, 1,
                                      'SCAN')
            self._last_session = request.session
            self._last_request = request.request
            self._last_round = request.round
            with self._lock:
                if self._pending is not None:
                    return
                self._pending = request
            self._work_event.set()
        else:
            # Legacy false == "exit".  Enqueue a STOP so the single worker
            # performs the bounded return (if it ever moved) and releases the
            # source, instead of leaving the node spinning.
            stop = ScanRequest(self._last_session, self._last_request,
                               self._last_round, 'STOP')
            self.request_stop('legacy_stop')
            with self._lock:
                self._pending = stop
            self._work_event.set()

    def request_stop(self, reason):
        self.get_logger().warn('waist scan stop requested (%s)' % reason)
        self._stop_event.set()

    def shutdown_requested(self):
        return self._shutdown_requested.is_set()

    def exit_code(self):
        return self._exit_code

    # ------------------------------------------------------------------ #
    # Worker
    # ------------------------------------------------------------------ #
    def _worker_main(self):
        while True:
            self._work_event.wait(timeout=0.2)
            self._work_event.clear()
            # A shutdown/signal wins over a queued SCAN: never start a new
            # sweep while the process is being asked to exit.
            if self._shutdown_requested.is_set():
                self._shutdown_cleanup()
                break
            with self._lock:
                request = self._pending
                self._pending = None
            if request is not None:
                if request.command != 'SCAN':
                    self._handle_stop(request)
                else:
                    self._handle_request(request)
        self._worker_done.set()

    def _shutdown_cleanup(self):
        """Signal path: one bounded return, then release our own source.

        Runs on the single worker thread, so a repeated signal cannot start a
        second motion path.  A return is only attempted while this node still
        owns its input source and has not already attempted one for this round
        (no retries).  Between rounds the source is released, so a stop must not
        re-acquire control just to move; it only reports.
        """
        if (self._registered_source and not self._return_attempted and
                self._ever_moved):
            centered, reason = self._runner.center_only(self._io)
            if centered:
                self.get_logger().info('waist centered on shutdown (%s)' % reason)
            else:
                self.get_logger().error(
                    'waist return NOT confirmed on shutdown (%s); inspect the '
                    'robot before restarting' % reason)
                self._exit_code = max(self._exit_code, 1)
            self._return_attempted = True
        self._release_input_source('shutdown')

    def _handle_stop(self, request):
        if self._active:
            # The running round already observes _stop_event.
            return
        centered = True
        reason = 'stop_idle'
        if (self._registered_source and not self._return_attempted and
                self._ever_moved):
            centered, reason = self._runner.center_only(self._io)
            self._return_attempted = True
        self.publish_status(ScanStatus(
            request.session, request.request, request.round, PHASE_STOPPED,
            False, reason))
        if not centered:
            self.get_logger().error(
                'waist stop without a confirmed return (%s)' % reason)
            self._finish(1)
        else:
            self._finish(0)

    def _handle_request(self, request):
        # Never start a round that races a pending stop. The stop flag is only
        # ever read here, never cleared, so a STOP that lands at any point
        # after this check is still observed by the round's cancel predicate.
        if self._stop_event.is_set():
            self._handle_stop(request)
            return
        decision = self._tracker.accept(
            request.session, request.request, time.monotonic())
        if decision == 'duplicate':
            self.get_logger().info('duplicate waist request %d ignored' %
                                   request.request)
            return
        if decision == 'failed':
            self._terminate_status(request, PHASE_FAILED, False,
                                   'scan_latched_failed')
            self._finish(1)
            return
        if decision == 'cooldown':
            remaining = self._tracker.cooldown_remaining(time.monotonic())
            self.publish_status(ScanStatus(
                request.session, request.request, request.round, PHASE_COOLDOWN,
                False, 'cooldown'))
            self.get_logger().warn(
                'waist request during cooldown (%.1f s remaining); not moving' %
                remaining)
            return
        if decision == 'exhausted':
            self._terminate_status(request, PHASE_EXHAUSTED, False,
                                   'max_rounds_exhausted')
            self._finish(1)
            return

        self._active = True
        self._first_command_mono = None
        self._ownership_lost = False
        self.publish_status(ScanStatus(
            request.session, request.request, request.round, PHASE_RUNNING,
            False, RUNNING_REASON))
        if not self._ensure_input_source():
            self._active = False
            self._release_input_source('input_source_unavailable')
            if self._stop_event.is_set() and not self._ever_moved:
                # Operator stop while acquiring control: nothing moved, so this
                # is a clean stop, not a failure.
                self.publish_status(ScanStatus(
                    request.session, request.request, request.round,
                    PHASE_STOPPED, False, 'stop_before_motion'))
                self._finish(0)
                return
            self._terminate_status(request, PHASE_FAILED, False,
                                   'input_source_unavailable')
            self._finish(1)
            return
        result = self._runner.run_round(
            self._io, cancel_requested=self._stop_event.is_set)
        self._active = False
        self._return_attempted = True
        # A cancelled round (operator stop / normal handoff) is not a scan
        # round outcome: it must not count towards the budget or latch failure.
        if not result.canceled:
            self._tracker.note_round_done(
                result.scan_ok, result.centered, time.monotonic())
        self._release_input_source('round_finished')

        if result.canceled:
            # Bounded return was attempted; release happened above.  A stop is
            # never a handoff authorization, so the phase stays STOPPED/ok=0
            # even when the return succeeded.  A stop before any command was
            # published has nothing to return and is a normal idle exit.
            if not self._ever_moved:
                self.publish_status(ScanStatus(
                    request.session, request.request, request.round,
                    PHASE_STOPPED, False, 'stop_before_motion'))
                self._finish(0)
            elif result.centered:
                self.publish_status(ScanStatus(
                    request.session, request.request, request.round,
                    PHASE_STOPPED, False, 'centered_on_stop'))
                self.get_logger().info(
                    'waist return confirmed on stop; exiting normally')
                self._finish(0)
            else:
                self._terminate_status(request, PHASE_STOPPED, False,
                                       result.reason or 'stop_without_return')
                self._finish(1)
            return
        if not result.safe:
            self._terminate_status(request, PHASE_FAILED, False,
                                   result.reason or 'unsafe_state')
            self._finish(1)
            return
        if not result.centered:
            self._terminate_status(request, PHASE_FAILED, False,
                                   result.reason or 'center_failed')
            self._finish(1)
            return
        if not result.scan_ok:
            # Sweep failed but the waist was returned safely: still a terminal
            # failure for localization, but the robot is left centered.
            self._terminate_status(request, PHASE_FAILED, False,
                                   'scan_failed_centered')
            self._finish(1)
            return
        self.publish_status(ScanStatus(
            request.session, request.request, request.round, PHASE_CENTERED,
            True, 'centered'))
        self.get_logger().info(
            'waist round %d centered; waiting for localization/handoff' %
            request.round)
        # Deliberately stays alive: a successful (including third) round may
        # still be inside the localizer's confirmation window.  Only another
        # request after the budget reports EXHAUSTED.

    def _terminate_status(self, request, phase, ok, reason):
        if self._terminal_reported:
            return
        self._terminal_reported = True
        self.publish_status(ScanStatus(
            request.session, request.request, request.round, phase, ok, reason))
        self.get_logger().error('waist scan failed: %s' % reason)

    def _finish(self, code):
        self._exit_code = max(self._exit_code, int(code))
        self._shutdown_requested.set()
        self._work_event.set()

    # ------------------------------------------------------------------ #
    # Input source registration and priority arbitration
    # ------------------------------------------------------------------ #
    def _call(self, client, request, timeout):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        # Futures only complete while something spins this executor.  The worker
        # thread must not spin it, so it waits; the main thread (finalize) pumps
        # the executor itself.
        pump = threading.current_thread() is threading.main_thread()
        while not future.done():
            if time.monotonic() >= deadline:
                return None
            if pump:
                self._executor.spin_once(timeout_sec=0.02)
            else:
                time.sleep(0.02)
        try:
            return future.result()
        except Exception as error:  # noqa: BLE001 - service may raise
            self.get_logger().warn('service call failed: %s' % error)
            return None

    def _set_source(self, action_value):
        request = SetMcInputSource.Request()
        request.action.value = int(action_value)
        request.input_source.name = INPUT_SOURCE_NAME
        request.input_source.priority = self._config.input_priority
        request.input_source.timeout = 1000
        response = self._call(self._set_source_client, request,
                              SERVICE_CALL_TIMEOUT_SEC)
        if response is None:
            self.get_logger().warn(
                'SetMcInputSource(%d) timed out' % int(action_value))
            return False
        code = response.response.header.code
        if code != 0:
            self.get_logger().warn(
                'SetMcInputSource(%d) rejected: code=%s' %
                (int(action_value), code))
            return False
        return True

    def _current_source(self, timeout=2.0):
        request = GetCurrentInputSource.Request()
        response = self._call(self._get_source_client, request, timeout)
        if response is None:
            return None
        if response.response.header.code != 0:
            self.get_logger().warn(
                'GetCurrentInputSource rejected: code=%s' %
                response.response.header.code)
            return None
        return response.input_source.name

    def _ensure_input_source(self):
        if self._stop_event.is_set():
            return False
        if not self._set_source_client.wait_for_service(timeout_sec=8.0):
            self.get_logger().error('SetMcInputSource service unavailable')
            return False
        if self._stop_event.is_set():
            return False
        if not self._get_source_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error('GetCurrentInputSource service unavailable')
            return False
        if self._stop_event.is_set():
            return False
        current = self._current_source()
        if current is None:
            return False
        if current and current != INPUT_SOURCE_NAME:
            self.get_logger().info(
                'requesting control from %r with priority %d' %
                (current, self._config.input_priority))
        if not self._set_source(McInputAction.INPUTACTION_ADD):
            if not self._set_source(McInputAction.INPUTACTION_MODIFY):
                return False
        self._registered_source = True
        if not self._set_source(McInputAction.INPUTACTION_ENABLE):
            return False
        # SDK arbitration occurs on the first valid nonzero command, not on
        # registration. Allow a bounded acquisition window for that command.
        return not self._stop_event.is_set()

    def _release_input_source(self, reason):
        with self._source_lock:
            if not self._registered_source:
                return
            # DELETE this node's own source name only.  Never DISABLE, never
            # power down hardware, never touch another source.
            self._send_release(reason, SERVICE_CLEANUP_SEC)
            self._registered_source = False

    def _send_release(self, reason, timeout):
        if not self._set_source_client.service_is_ready():
            self.get_logger().warn(
                'input source release skipped (%s): service not ready; '
                'source %s may remain registered' % (reason, INPUT_SOURCE_NAME))
            return False
        request = SetMcInputSource.Request()
        request.action.value = int(McInputAction.INPUTACTION_DELETE)
        request.input_source.name = INPUT_SOURCE_NAME
        response = self._call(self._set_source_client, request, timeout)
        if response is not None and response.response.header.code == 0:
            self.get_logger().info('input source released (%s)' % reason)
            return True
        self.get_logger().warn(
            'input source release failed (%s); source %s may remain registered'
            % (reason, INPUT_SOURCE_NAME))
        return False

    def note_command_published(self):
        if self._first_command_mono is None:
            self._first_command_mono = time.monotonic()
        self._ever_moved = True

    def poll_ownership(self):
        # Called from the executor thread; registration is not ownership.
        if not self._active or self._ownership_lost:
            return
        if not self._get_source_client.service_is_ready():
            return
        request = GetCurrentInputSource.Request()
        future = self._get_source_client.call_async(request)
        future.add_done_callback(self._owner_poll_done)

    def _owner_poll_done(self, future):
        try:
            response = future.result()
        except Exception:  # noqa: BLE001
            return
        if response is None or response.response.header.code != 0:
            return
        name = response.input_source.name
        if name == INPUT_SOURCE_NAME:
            return
        if (self._first_command_mono is None or
                time.monotonic() - self._first_command_mono <=
                OWNERSHIP_WINDOW_SEC):
            return
        if name:
            self._ownership_lost = True
            self.get_logger().error(
                'control ownership lost to %r; stopping waist command stream' %
                name)
            self._stop_event.set()
            return
        # Empty: accepted briefly (no valid command yet), but not forever once
        # real commands are being published.
        if (self._first_command_mono is not None and
                time.monotonic() - self._first_command_mono >
                OWNERSHIP_WINDOW_SEC):
            self._ownership_lost = True
            self.get_logger().error(
                'control ownership not confirmed within %.1f s of commanding; '
                'stopping waist command stream' % OWNERSHIP_WINDOW_SEC)
            self._stop_event.set()

    # ------------------------------------------------------------------ #
    # Shutdown / cleanup
    # ------------------------------------------------------------------ #
    def finalize(self):
        self._stop_event.set()
        self._work_event.set()
        deadline = time.monotonic() + SHUTDOWN_DEADLINE_SEC
        while not self._worker_done.is_set() and time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.05)
        if self._worker.is_alive():
            self.get_logger().error(
                'waist worker did not stop within %.0f s' % SHUTDOWN_DEADLINE_SEC)
            self._exit_code = max(self._exit_code, 1)
        # Release our own source before ROS shutdown, with its own bounded call
        # window (SERVICE_CLEANUP_SEC).  DELETE only; never hardware
        # disable/powerdown.
        with self._source_lock:
            if self._registered_source:
                if not self._send_release('shutdown', SERVICE_CLEANUP_SEC):
                    self.get_logger().error(
                        'could not confirm input source release before shutdown')
                self._registered_source = False


class _RobotIO:
    """Adapter from RoundRunner to the ROS node."""

    def __init__(self, node):
        self._node = node

    def now(self):
        return time.monotonic()

    def sleep(self, seconds):
        time.sleep(max(0.0, float(seconds)))

    def read_sample(self):
        return self._node.current_sample()

    def publish(self, command):
        msg = McBodyPose()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.source = command.source
        msg.stand_height = command.stand_height
        msg.bend_forward = command.bend_forward
        msg.bend_sideways = command.bend_sideways
        # MC treats an all-zero pose as a stop/keep-target command, even in
        # ABSOLUTE_MODE. A 0.001 rad (0.057 degree) neutral encoding keeps the absolute
        # zero target effective within the feedback settle tolerance.
        msg.twist_waist = (1e-3 if command.twist_waist == 0.0
                           else command.twist_waist)
        msg.raise_head = command.raise_head
        msg.turn_head = command.turn_head
        msg.tilt_head = command.tilt_head
        msg.head_ctrl_mode.value = (
            McServoControlMode.ABSOLUTE_MODE if command.head_absolute
            else McServoControlMode.RELATIVE_MODE)
        msg.waist_ctrl_mode.value = (
            McServoControlMode.ABSOLUTE_MODE if command.waist_absolute
            else McServoControlMode.RELATIVE_MODE)
        self._node._body_pose_pub.publish(msg)
        self._node.note_command_published()

    def emit(self, phase, reason):
        node = self._node
        node.publish_status(ScanStatus(
            node._last_session, node._last_request, node._last_round,
            phase, False, reason))

    def stop_requested(self):
        return self._node._stop_event.is_set()

    def ownership_ok(self):
        return not self._node._ownership_lost


def _install_signal_handlers(node):
    def handler(signum, _frame):
        # Only request a stop; the single worker thread performs the bounded
        # return before rclpy shuts down.  A repeated signal does not start a
        # second path.
        node.request_stop('signal_%d' % signum)
        node._shutdown_requested.set()
    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)


def main():
    rclpy.init()
    try:
        node = WaistScanHelper()
    except Exception as error:  # noqa: BLE001
        print('[WAIST_SCAN] startup failed: %s' % error, file=sys.stderr)
        if rclpy.ok():
            rclpy.shutdown()
        return 1

    _install_signal_handlers(node)
    timer = node.create_timer(0.5, node.poll_ownership)
    try:
        while rclpy.ok() and not node.shutdown_requested():
            node._executor.spin_once(timeout_sec=0.1)
        node.finalize()
    except KeyboardInterrupt:
        node.request_stop('keyboard_interrupt')
        node._shutdown_requested.set()
        node.finalize()
    finally:
        exit_code = node.exit_code()
        try:
            timer.cancel()
        except Exception:  # noqa: BLE001
            pass
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
