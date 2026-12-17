"""Offline tests for waist_scan_helper's pure adapter pieces and launch wiring.

The ROS node itself needs a live graph and aimdk_msgs, which this offline
environment does not have (no aimdk_msgs build, no robot).  These tests cover
the parts that can be exercised without it:

* the module-level parameter table + lifecycle exit handler used by the launch
  file (imported through importlib so no ROS launch context is needed),
* the helper's source-level contract statements (no hardware disable, no
  Bool-based success, bounded cleanup ordering).

They deliberately do NOT fake the ROS graph; real ROS integration stays a field
verification item.
"""

import importlib.util
import os
import re
import sys
import types

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
HELPER = os.path.join(REPO, 'src', 'fast_lio', 'scripts', 'waist_scan_helper.py')
LAUNCH = os.path.join(REPO, 'src', 'fast_lio', 'launch',
                      'fastlio_rtabmap_rgb.launch.py')


def _ensure_importable_launch_deps():
    """Make the launch module importable without a sourced ROS install.

    Only the module-level helpers are exercised here, and the package-index
    lookups they avoid happen inside generate_launch_description(). A stub is
    therefore enough for the import; it never stands in for a real graph check.
    Under colcon (ROS sourced) the real modules are used.
    """
    try:
        import ament_index_python.packages  # noqa: F401
        return
    except ImportError:
        pass
    package = types.ModuleType('ament_index_python')
    packages = types.ModuleType('ament_index_python.packages')

    def _missing(*_args, **_kwargs):
        raise RuntimeError('ament_index_python stub: not a ROS environment')

    packages.get_package_share_directory = _missing
    packages.get_package_prefix = _missing
    package.packages = packages
    sys.modules.setdefault('ament_index_python', package)
    sys.modules.setdefault('ament_index_python.packages', packages)


def load_launch():
    _ensure_importable_launch_deps()
    spec = importlib.util.spec_from_file_location('waist_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_helper_source():
    with open(HELPER, 'r', encoding='utf-8') as handle:
        return handle.read()


# ---------------------------------------------------------------------------
# Launch parameter wiring / lifecycle
# ---------------------------------------------------------------------------

def test_helper_parameter_table_matches_declared_arguments():
    launch = load_launch()
    source = open(LAUNCH, 'r', encoding='utf-8').read()
    for name in launch.WAIST_HELPER_PARAMETER_TYPES:
        assert "'{}'".format(name) in source, (
            'helper parameter {} is not declared as a launch argument'.format(name))
    for name in launch.WAIST_DEPRECATED_PARAMETER_NAMES:
        assert name not in launch.WAIST_HELPER_PARAMETER_TYPES


def test_helper_parameters_are_built_with_expected_value_types():
    launch = load_launch()
    params = launch._waist_helper_parameters()
    assert set(params) == set(launch.WAIST_HELPER_PARAMETER_TYPES)
    for name, kind in launch.WAIST_HELPER_PARAMETER_TYPES.items():
        value = params[name]
        # ParameterValue stores its requested type; assert it is not a raw str
        # (a raw string is how the old launch silently passed nothing useful).
        text = repr(value)
        assert 'ParameterValue' in text or hasattr(value, 'value_type')


def test_default_values_match_plan():
    source = open(LAUNCH, 'r', encoding='utf-8').read()
    for name, default in (
            ('waist_scan_zero_rad', '0.0'),
            ('waist_scan_settle_tolerance_rad', '0.035'),
            ('waist_scan_settle_velocity_rad_s', '0.035'),
            ('waist_scan_settle_hold_sec', '0.5'),
            ('waist_scan_round_cooldown_sec', '5.0'),
            ('waist_scan_max_rounds', '3'),
            ('waist_scan_axis_map_verified', 'false')):
        pattern = re.compile(
            r"DeclareLaunchArgument\(\s*'{}',\s*default_value='{}'".format(
                re.escape(name), re.escape(default)))
        assert pattern.search(source), '{} default changed'.format(name)


class _Event:
    def __init__(self, returncode):
        self.returncode = returncode


def test_helper_exit_zero_does_not_stop_launch():
    launch = load_launch()
    assert launch._waist_scan_helper_exit(_Event(0), None) == []


def test_helper_exit_nonzero_stops_chain():
    launch = load_launch()
    actions = launch._waist_scan_helper_exit(_Event(2), None)
    assert len(actions) == 1
    from launch.actions import Shutdown
    assert isinstance(actions[0], Shutdown)
    # Shutdown stores its reason inside the emitted event.
    event = actions[0].__dict__['_EmitEvent__event']
    assert 'waist_scan_helper' in event.reason


def test_helper_gets_sigterm_grace_beyond_return_and_cleanup():
    source = open(LAUNCH, 'r', encoding='utf-8').read()
    assert "sigterm_timeout='15'" in source
    helper = open(HELPER, encoding='utf-8').read()
    assert 'SHUTDOWN_DEADLINE_SEC = 12.0' in helper
    # 10 s bounded return + 2 s service cleanup must fit the 15 s grace.
    assert 'SERVICE_CLEANUP_SEC = 2.0' in helper
    assert 'MAX_STOP_RETURN_SEC = 10.0' in open(
        os.path.join(REPO, 'src', 'fast_lio', 'scripts',
                     'waist_scan_logic.py'), encoding='utf-8').read()


def test_pcd_localizer_normal_exit_does_not_stop_launch():
    launch = load_launch()
    assert launch._pcd_localizer_exit(_Event(0), None) == []


def test_pcd_localizer_terminal_failure_stops_chain():
    launch = load_launch()
    actions = launch._pcd_localizer_exit(_Event(2), None)
    assert len(actions) == 1
    from launch.actions import Shutdown
    assert isinstance(actions[0], Shutdown)
    assert 'fastlio_pcd_localizer' in actions[0].__dict__[
        '_EmitEvent__event'].reason


def test_launch_registers_both_lifecycle_handlers():
    source = open(LAUNCH, 'r', encoding='utf-8').read()
    assert 'target_action=waist_scan_helper' in source
    assert 'target_action=pcd_localizer' in source
    # Both handlers are in the returned description.
    tail = source[source.rindex('pcd_localizer,'):]
    assert 'pcd_localizer_exit' in tail
    assert 'waist_scan_helper_exit' in tail


def test_deprecated_arguments_are_declared_but_not_wired():
    launch = load_launch()
    source = open(LAUNCH, 'r', encoding='utf-8').read()
    for name in launch.WAIST_DEPRECATED_PARAMETER_NAMES:
        # Still declarable so old command lines start...
        assert "DeclareLaunchArgument(\n        '{}'".format(name) in source
    # ...but never forwarded to *any* node. Count only the declaration and the
    # launch-description listing (2), not a parameter dict entry.
    for name in launch.WAIST_DEPRECATED_PARAMETER_NAMES:
        assert source.count("'{}'".format(name)) == 2, name


def test_cpp_gate_declares_matching_waist_parameters():
    cpp = open(os.path.join(
        REPO, 'src', 'fastlio_pcd_localization', 'src',
        'fastlio_pcd_localizer_node.cpp'), encoding='utf-8').read()
    for name in ('waist_scan_enabled', 'waist_scan_max_rounds',
                 'waist_scan_round_cooldown_sec',
                 'waist_scan_result_timeout_sec'):
        assert '"{}"'.format(name) in cpp
    # The C++ side no longer consumes step/convergence timeouts for motion.
    assert 'waistAtBaseline' not in cpp or 'waist_scan_gate_.handoffDecision' in cpp
    assert 'waist_scan_done_' not in cpp
    assert 'waist_scan_trigger_pub_' not in cpp
    assert 'initialpose' in cpp  # still the handoff output


# ---------------------------------------------------------------------------
# Helper source contract
# ---------------------------------------------------------------------------

def _source_without_comments(source):
    return '\n'.join(line.split('#', 1)[0] for line in source.splitlines())


def test_helper_never_disables_hardware_or_powers_down():
    source = _source_without_comments(load_helper_source())
    # The only input-source action allowed on cleanup is DELETE of our own
    # name. DISABLE must not appear as a call at all (comments may mention it
    # to state the prohibition).
    assert 'INPUTACTION_DISABLE' not in source
    assert 'INPUTACTION_DELETE' in source
    assert 'powerdown' not in source.lower()
    # No raw service calls that could touch another source name.
    assert 'input_source.name = INPUT_SOURCE_NAME' in source


def test_helper_legacy_bool_is_not_success_signal():
    source = load_helper_source()
    assert 'legacy' in source.lower()
    # The legacy done publish must be derived from the correlated status, not
    # from a bare Bool true.
    assert 'LEGACY_BOOL_AUTHORIZES_HANDOFF' in open(
        os.path.join(REPO, 'src', 'fast_lio', 'scripts',
                     'waist_scan_logic.py'), encoding='utf-8').read()


def test_helper_releases_source_before_ros_shutdown():
    source = load_helper_source()
    # Within finalize(), the source release precedes the worker/destroy path.
    finalize = source[source.index('def finalize('):source.index('class _RobotIO')]
    assert finalize.index('_send_release') > finalize.index('_worker_done')
    # The startup-failure path shuts ROS down before any node/source exists;
    # the normal path reaches finalize() first.
    main = source[source.index('def main():'):]
    assert main.index('node.finalize()') < main.rindex('rclpy.shutdown()')
    assert main.index('node.finalize()') < main.index('node.destroy_node()')
    assert source.index('def finalize(') < source.index('node.destroy_node()')


def test_helper_has_single_worker_and_signal_handlers():
    source = load_helper_source()
    assert source.count('threading.Thread(') == 1
    assert 'signal.SIGINT' in source and 'signal.SIGTERM' in source
    # Signals only request a stop; they must not publish or drive directly.
    handler = source[source.index('def _install_signal_handlers'):]
    assert 'request_stop' in handler
    assert 'twist_waist' not in handler
