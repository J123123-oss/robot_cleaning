"""回归验证非RC来源运动指令会释放RC控制权。"""

import ast
import json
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
    }
    methods = [
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name in names
    ]
    namespace = {"json": json, "String": SimpleNamespace, "STATE_DICT": STATE_DICT}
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
