#!/usr/bin/env bash
# Read-only check inside the configured container; no publishers or MC requests.
# expect_dir is the install root: a merged layout puts the package there directly,
# an isolated layout puts it in a per-package subdirectory.
set -euo pipefail
python3 - "${EXPECT_DIR:-/home/agi/aimdk/install}" \
  "${DIST_DIR:-/home/agi/aimdk/src/aimdk_msgs/interface}" \
  "${AIMDK_MSGS_PREFIX:-}" <<'PY'
import importlib
import inspect
import os
from pathlib import Path
import sys

import aimdk_msgs
from ament_index_python.packages import get_package_prefix
from aimdk_msgs.msg import (
    CommonRequest, JointStateArray, McBodyPose, McInputAction,
    McServoControlMode, PmuState, RequestHeader,
)
from aimdk_msgs.srv import SetMcInputSource
from rclpy.type_support import check_for_type_support

expected = Path(os.path.abspath(sys.argv[1]))
module = Path(os.path.abspath(aimdk_msgs.__file__))
prefix = Path(get_package_prefix('aimdk_msgs'))
if not module.is_relative_to(expected):
    raise SystemExit(f'FAIL: aimdk_msgs loaded from {module}, expected under {expected}')
if not prefix.is_relative_to(expected):
    raise SystemExit(f'FAIL: ROS package prefix {prefix} is not under {expected}')
# merged: install/  isolated: install/aimdk_msgs/
if prefix != expected and prefix.parent != expected:
    raise SystemExit(f'FAIL: unexpected package prefix depth: {prefix}')
if not module.is_relative_to(prefix):
    raise SystemExit(f'FAIL: aimdk_msgs loaded from {module}, package prefix is {prefix}')
declared = os.environ.get('AIMDK_MSGS_PREFIX', '').strip()
if declared and Path(os.path.abspath(declared)) != prefix:
    raise SystemExit(f'FAIL: caller expects prefix {declared}, ROS resolves {prefix}')
if 'third_party/aimdk_msgs' in os.environ.get('PYTHONPATH', ''):
    raise SystemExit('FAIL: legacy third_party/aimdk_msgs remains in PYTHONPATH')
print(f'OK: SDK overlay {prefix}')

fields = ('header source stand_height bend_forward bend_sideways twist_waist '
          'raise_head turn_head tilt_head head_ctrl_mode waist_ctrl_mode').split()
if list(McBodyPose.get_fields_and_field_types()) != fields:
    raise SystemExit('FAIL: McBodyPose does not match the required 11-field interface')
for message in (CommonRequest, JointStateArray, McBodyPose, McInputAction,
                McServoControlMode, PmuState, RequestHeader, SetMcInputSource,
                SetMcInputSource.Request, SetMcInputSource.Response):
    check_for_type_support(message)
print('OK: McBodyPose fields and required message/service typesupport')

dist = Path(sys.argv[2])
for sub in ('msg', 'srv'):
    namespace = importlib.import_module(f'aimdk_msgs.{sub}')
    names = [name for name, value in inspect.getmembers(namespace, inspect.isclass)
             if not name.startswith('_') and value.__module__.startswith(f'aimdk_msgs.{sub}.')]
    if not names:
        raise SystemExit(f'FAIL: aimdk_msgs.{sub} is empty')
    if dist.is_dir():
        count = sum(1 for _ in dist.rglob(f'*.{sub}'))
        if count != len(names):
            raise SystemExit(f'FAIL: {sub} count {len(names)} differs from source {count}')
    print(f'OK: {len(names)} {sub} types')
if not dist.is_dir():
    print(f'NOTE: no source tree {dist}; source count comparison skipped')
print('OK: required SDK messages are usable; check the firmware interface tag separately.')
PY
