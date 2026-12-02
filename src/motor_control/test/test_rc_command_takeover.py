"""回归验证手动运动指令与遥控摇杆之间的控制权切换。"""

import ast
import json
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE = Path(__file__).parents[1] / "motor_control" / "motor_control.py"

STATE_DICT = {
    "h": "HOLD", "x": "ENABLE", "w": "FORWARD", "s": "BACKWARD",
    "a": "LEFT", "d": "RIGHT", "u": "START", "z": "DISABLE",
    "l": "LOADING", "r": "AUTO_CLEANING",
}


def _load_methods():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "MotorControlNode"
    )
    names = {
        "status_callback", "keyboard_callback", "_release_rc_for_manual_command",
        "web_rc_speed_callback", "_activate_rc_control",
    }
    methods = [
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name in names
    ]
    namespace = {
        "json": json, "String": SimpleNamespace, "STATE_DICT": STATE_DICT,
        "RC_MANUAL_TAKEOVER_MIN_RPM": 1.0,
        "RC_DISABLE_RESTORE_STATES": ("HOLD", "ENABLE", "DISABLE", "AUTO_CLEANING"),
        "Vector3": SimpleNamespace, "time": time,
    }
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace


def _make_controller():
    namespace = _load_methods()
    controller = SimpleNamespace(
        current_status="RC_ENABLE",
        current_control_mode="NORMAL",
        rc_control=True,
        web_control_active=False,
        boundary_test_control_active=False,
        get_logger=Mock(return_value=Mock()),
        publish_state=Mock(),
        switch_state=Mock(),
        _note_manual_takeover=Mock(),
    )
    for name in ("status_callback", "keyboard_callback", "_release_rc_for_manual_command"):
        setattr(controller, name, namespace[name].__get__(controller))
    return controller


@pytest.mark.parametrize("payload", [
    "w",
    json.dumps({"command": "w"}),
    json.dumps({"command": "FORWARD"}),
])
def test_manual_command_releases_rc_and_switches_state(payload):
    controller = _make_controller()

    controller.status_callback(SimpleNamespace(data=payload))

    assert controller.rc_control is False
    assert controller.current_control_mode == "NORMAL"
    controller.switch_state.assert_called_once_with("w", wheel_only=False)


def test_keyboard_motion_releases_rc():
    controller = _make_controller()

    controller.keyboard_callback(SimpleNamespace(data="w"))

    assert controller.rc_control is False
    controller.switch_state.assert_called_once_with("w")


def test_hold_releases_rc_with_wheel_only():
    controller = _make_controller()

    controller.status_callback(SimpleNamespace(data="h"))

    assert controller.rc_control is False
    controller.switch_state.assert_called_once_with("h", wheel_only=True)


def test_non_motion_command_keeps_rc_control():
    controller = _make_controller()

    controller.status_callback(SimpleNamespace(data=json.dumps({"command": "x"})))

    assert controller.rc_control is True
    controller.switch_state.assert_called_once_with("x", wheel_only=False)


def _make_joystick_controller(**overrides):
    namespace = _load_methods()
    controller = SimpleNamespace(
        current_status="FORWARD",
        current_control_mode="NORMAL",
        rc_control=False,
        web_control_active=False,
        is_in_bin_process=False,
        previous_control_mode=None,
        rc_previous_status=None,
        web_rc_left_speed=0.0,
        web_rc_right_speed=0.0,
        web_rc_brush_speed=0.0,
        web_rc_last_update=0.0,
        brush_use_kinco=False,
        _enable_brush_test_can_run=Mock(return_value=False),
        _cancel_kinco_motion=Mock(),
        _note_manual_takeover=Mock(),
        set_motors_speed=Mock(),
        set_brush_speed=Mock(),
        get_logger=Mock(return_value=Mock()),
    )
    for name in ("web_rc_speed_callback", "_activate_rc_control"):
        setattr(controller, name, namespace[name].__get__(controller))
    vars(controller).update(overrides)
    return controller


def test_joystick_frame_reclaims_rc_control():
    controller = _make_joystick_controller()

    controller.web_rc_speed_callback(SimpleNamespace(x=-10.0, y=10.0, z=20.0))

    assert controller.rc_control is True
    assert controller.current_status == "RC_ENABLE"
    assert controller.rc_previous_status == "FORWARD"
    assert controller.previous_control_mode == "NORMAL"
    assert controller.web_rc_left_speed == -10.0
    assert controller.web_rc_right_speed == 10.0
    assert controller.web_rc_brush_speed == 20.0
    controller.set_motors_speed.assert_called_once_with(0.0, 0.0)


def test_zero_joystick_frame_keeps_manual_control():
    controller = _make_joystick_controller()

    controller.web_rc_speed_callback(SimpleNamespace(x=0.0, y=0.0, z=50.0))

    assert controller.rc_control is False
    assert controller.current_status == "FORWARD"
    assert controller.web_rc_brush_speed == 50.0
    controller.set_motors_speed.assert_not_called()


@pytest.mark.parametrize("overrides", [
    {"is_in_bin_process": True},
    {"web_control_active": True},
    {"current_status": "DISABLE"},
])
def test_joystick_frame_ignored_outside_manual_control(overrides):
    controller = _make_joystick_controller(**overrides)

    controller.web_rc_speed_callback(SimpleNamespace(x=-10.0, y=10.0, z=0.0))

    assert controller.rc_control is False
    assert controller.current_status == overrides.get("current_status", "FORWARD")


def _make_rc_disable_controller(saved_status, keep_brush=False):
    namespace = _load_methods()
    logger = Mock()
    controller = SimpleNamespace(
        current_status="RC_ENABLE",
        current_control_mode="NORMAL",
        rc_control=True,
        previous_control_mode="NORMAL",
        rc_previous_status=saved_status,
        direction_timer=None,
        brush_use_kinco=False,
        web_control_active=False,
        _enable_brush_test_can_run=Mock(return_value=keep_brush),
        _cancel_kinco_motion=Mock(),
        switch_state=Mock(),
        set_motors_speed=Mock(),
        publish_state=Mock(),
        get_logger=Mock(return_value=logger),
    )
    controller.status_callback = namespace["status_callback"].__get__(controller)
    return controller, logger


@pytest.mark.parametrize(("saved", "expected_key"), [
    ("HOLD", "h"),
    ("ENABLE", "x"),
    ("DISABLE", "z"),
    ("AUTO_CLEANING", "r"),
])
def test_rc_disable_restores_only_safe_states(saved, expected_key):
    controller, _ = _make_rc_disable_controller(saved)

    controller.status_callback(SimpleNamespace(data=json.dumps({"command": "RC_DISABLE"})))

    assert controller.rc_control is False
    controller.switch_state.assert_called_once_with(expected_key, wheel_only=False)


@pytest.mark.parametrize("saved", [
    "FORWARD", "BACKWARD", "LEFT", "RIGHT", "START", "LOADING",
])
def test_rc_disable_replaces_motion_restore_with_hold(saved):
    controller, logger = _make_rc_disable_controller(saved)

    controller.status_callback(SimpleNamespace(data=json.dumps({"command": "RC_DISABLE"})))

    assert controller.rc_control is False
    controller.switch_state.assert_called_once_with("h", wheel_only=False)
    assert logger.warn.called


def test_rc_disable_hold_keeps_brush_test():
    controller, _ = _make_rc_disable_controller("HOLD", keep_brush=True)

    controller.status_callback(SimpleNamespace(data=json.dumps({"command": "RC_DISABLE"})))

    controller.switch_state.assert_called_once_with("h", wheel_only=True)


def test_rc_disable_enable_with_brush_test_restores_without_motion():
    controller, _ = _make_rc_disable_controller("ENABLE", keep_brush=True)

    controller.status_callback(SimpleNamespace(data=json.dumps({"command": "RC_DISABLE"})))

    assert controller.current_status == "ENABLE"
    controller.switch_state.assert_not_called()
    controller.set_motors_speed.assert_called_once_with(0.0, 0.0)
