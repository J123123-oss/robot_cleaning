import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _method(name):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def _node():
    namespace = {
        "math": __import__("math"),
        "WTRTK": object,
        "ControlMode": SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING"),
    }
    method = _method("_check_wtrtk_attitude_drift")
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), "exec"), namespace)
    node = SimpleNamespace(
        enable_wtrtk_auto_restart=True,
        current_control_mode="AUTO_CLEANING",
        wtrtk_auto_restart_angle_limit_deg=15.0,
        wtrtk_auto_restart_drift_timeout_sec=30.0,
        _wtrtk_attitude_history=__import__("collections").deque(maxlen=300),
        _wtrtk_drift_since=None,
        _wtrtk_restart_in_progress=False,
        _request_wtrtk_restart=Mock(),
    )
    node._request_wtrtk_restart.side_effect = lambda: setattr(
        node, "_wtrtk_restart_in_progress", True
    )
    return namespace["_check_wtrtk_attitude_drift"], node


def _message(angle_x, angle_y, heading):
    return SimpleNamespace(angle_x=angle_x, angle_y=angle_y, ins_heading=heading)


def test_static_slope_angle_does_not_trigger_restart():
    check, node = _node()
    for index in range(350):
        check(node, _message(17.0, 4.0, 90.0), index / 10)
    node._request_wtrtk_restart.assert_not_called()


def test_sustained_changing_attitude_triggers_restart_after_timeout():
    check, node = _node()
    for index in range(360):
        elapsed = index / 10
        check(node, _message(16.0 + (index % 20) * 0.2, 4.0, (elapsed * 3) % 360), elapsed)
    node._request_wtrtk_restart.assert_called_once_with()


def test_non_auto_mode_clears_drift_window():
    check, node = _node()
    node._wtrtk_drift_since = 2.0
    node.current_control_mode = "HOLD"
    check(node, _message(20.0, 4.0, 90.0), 10.0)
    assert node._wtrtk_drift_since is None
