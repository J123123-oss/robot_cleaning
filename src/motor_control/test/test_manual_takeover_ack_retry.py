"""人工接管确认重发回归。

2026-12-09 现场：HOLD 后 0.2s 发出的 CONFIRM 被导航节点拒绝，而
`_service_manual_takeover` 发布后立即清掉 pending，之后不再重发，
导致 `waypoint_recovery_diverge` 无法解除。这里锁定重发节奏与上限。
"""

import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE = Path(__file__).parents[1] / "motor_control" / "motor_control.py"

METHOD_NAMES = {"_note_manual_takeover", "_service_manual_takeover"}


def _load_methods():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "MotorControlNode"
    )
    methods = [
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name in METHOD_NAMES
    ]
    clock = {"now": 500.0}
    namespace = {
        "time": SimpleNamespace(monotonic=lambda: clock["now"]),
        "MANUAL_TAKEOVER_RETRY_INTERVAL_SEC": 1.0,
        "MANUAL_TAKEOVER_MAX_ATTEMPTS": 8,
        "_clock": clock,
    }
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace


def _make_controller(**overrides):
    namespace = _load_methods()
    controller = SimpleNamespace(
        nav_status="PAUSE",
        current_control_mode="NORMAL",
        current_status="HOLD",
        rc_control=False,
        web_control_active=False,
        _manual_takeover_pending=False,
        _manual_takeover_attempts=0,
        _manual_takeover_last_ack_time=0.0,
        _manual_takeover_source="",
        get_logger=Mock(return_value=Mock()),
        _manual_takeover_chassis_stopped=Mock(return_value=True),
        _publish_manual_intervention_ack=Mock(),
    )
    for key, value in overrides.items():
        setattr(controller, key, value)
    for name in METHOD_NAMES:
        setattr(controller, name, namespace[name].__get__(controller))
    controller._clock = namespace["_clock"]
    controller._publish = controller._publish_manual_intervention_ack
    return controller


def test_ack_keeps_pending_after_publish():
    controller = _make_controller()
    controller._note_manual_takeover("MQTT")
    controller._service_manual_takeover()
    assert controller._publish.call_count == 1
    assert controller._manual_takeover_pending is True
    assert controller._manual_takeover_attempts == 1


def test_ack_is_not_repeated_before_interval():
    controller = _make_controller()
    controller._note_manual_takeover("MQTT")
    controller._service_manual_takeover()
    controller._clock["now"] += 0.2
    controller._service_manual_takeover()
    assert controller._publish.call_count == 1


def test_ack_is_retried_after_interval():
    controller = _make_controller()
    controller._note_manual_takeover("MQTT")
    controller._service_manual_takeover()
    controller._clock["now"] += 1.1
    controller._service_manual_takeover()
    assert controller._publish.call_count == 2
    assert controller._manual_takeover_attempts == 2


def test_ack_stops_after_max_attempts_and_warns():
    controller = _make_controller()
    controller._note_manual_takeover("MQTT")
    for _ in range(8):
        controller._service_manual_takeover()
        controller._clock["now"] += 1.1
    assert controller._publish.call_count == 8
    controller._service_manual_takeover()
    assert controller._publish.call_count == 8
    assert controller.get_logger.return_value.warn.call_count == 1


def test_new_manual_action_resets_attempt_budget():
    controller = _make_controller()
    controller._note_manual_takeover("MQTT")
    for _ in range(8):
        controller._service_manual_takeover()
        controller._clock["now"] += 1.1
    assert controller._publish.call_count == 8
    controller._note_manual_takeover("RC")
    assert controller._manual_takeover_attempts == 0
    controller._service_manual_takeover()
    assert controller._publish.call_count == 9


def test_ack_does_not_wait_for_chassis_stop_feedback():
    """人工接管确认不依赖停发或低速残留的轮速反馈。"""
    controller = _make_controller(
        _manual_takeover_chassis_stopped=Mock(return_value=False)
    )
    controller._note_manual_takeover("MQTT")
    controller._service_manual_takeover()
    assert controller._publish.call_count == 1
    assert controller._manual_takeover_pending is True


def test_pending_cleared_when_navigation_leaves_pause():
    controller = _make_controller(nav_status="WAYPOINT_MOVE")
    controller._note_manual_takeover("MQTT")
    controller._service_manual_takeover()
    assert controller._publish.call_count == 0
    assert controller._manual_takeover_pending is False


def test_no_takeover_while_auto_cleaning():
    controller = _make_controller(current_control_mode="AUTO_CLEANING")
    controller._note_manual_takeover("MQTT")
    assert controller._manual_takeover_pending is False
    controller._service_manual_takeover()
    assert controller._publish.call_count == 0


def test_no_ack_while_rc_control_active():
    controller = _make_controller(rc_control=True)
    controller._note_manual_takeover("MQTT")
    controller._service_manual_takeover()
    assert controller._publish.call_count == 0
