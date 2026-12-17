"""Exercise the adapter's actual arbitration methods without a ROS graph."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import threading

SOURCE = Path(__file__).parents[1] / 'scripts' / 'waist_scan_helper.py'

def methods():
    tree = ast.parse(SOURCE.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'WaistScanHelper')
    names = {'_ensure_input_source', '_owner_poll_done'}
    module = ast.Module(body=[n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names], type_ignores=[])
    env = dict(INPUT_SOURCE_NAME='pcd_waist_scan', OWNERSHIP_WINDOW_SEC=2,
               McInputAction=NS(INPUTACTION_ADD=1001, INPUTACTION_MODIFY=1002, INPUTACTION_ENABLE=2001),
               time=NS(monotonic=lambda: 10))
    exec(compile(module, str(SOURCE), 'exec'), env)
    return env

def fixture():
    log = NS(info=lambda *_: None, error=lambda *_: None)
    client = NS(wait_for_service=lambda **_: True)
    return NS(_stop_event=threading.Event(), _set_source_client=client,
              _get_source_client=client, _current_source=lambda: 'node',
              _config=NS(input_priority=80), get_logger=lambda: log,
              _registered_source=False, _ownership_lost=False)

def test_existing_owner_does_not_prevent_registration_and_enable():
    node = fixture(); actions = []
    node._set_source = lambda action: actions.append(action) or True
    assert methods()['_ensure_input_source'](node)
    assert actions == [1001, 2001]
    assert node._registered_source

def test_existing_registration_is_modified_before_enable():
    node = fixture(); actions = []
    node._set_source = lambda action: actions.append(action) or action != 1001
    assert methods()['_ensure_input_source'](node)
    assert actions == [1001, 1002, 2001]

def test_arbitration_window_is_bounded():
    node = fixture()
    response = NS(response=NS(header=NS(code=0)), input_source=NS(name='node'))
    future = NS(result=lambda: response)
    poll = methods()['_owner_poll_done']
    node._first_command_mono = 9
    poll(node, future)
    assert not node._stop_event.is_set()
    node._first_command_mono = 7
    poll(node, future)
    assert node._stop_event.is_set() and node._ownership_lost


def test_neutral_wire_command_is_nonzero_absolute_and_within_tolerance():
    tree = ast.parse(SOURCE.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == '_RobotIO')
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'publish')
    def message():
        return NS(header=NS(), head_ctrl_mode=NS(), waist_ctrl_mode=NS())
    env = dict(McBodyPose=message, McServoControlMode=NS(ABSOLUTE_MODE=1, RELATIVE_MODE=0))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), 'exec'), env)
    sent = []
    node = NS(get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: None)),
              _body_pose_pub=NS(publish=sent.append), note_command_published=lambda: None)
    command = NS(source='pcd_waist_scan', stand_height=0., bend_forward=0.,
                 bend_sideways=0., twist_waist=0., raise_head=0., turn_head=0.,
                 tilt_head=0., head_absolute=False, waist_absolute=True)
    env['publish'](NS(_node=node), command)
    assert 0 < abs(sent[-1].twist_waist) <= .001
    assert sent[-1].waist_ctrl_mode.value == 1
    command.twist_waist = -.785398
    env['publish'](NS(_node=node), command)
    assert sent[-1].twist_waist == command.twist_waist
