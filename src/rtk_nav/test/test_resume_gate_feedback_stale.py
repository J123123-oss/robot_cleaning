"""恢复门控在轮速反馈停发时的静止兜底回归。

2026-12-09 现场：人工确认已被接受，但 `/motor/drive_twist` 在静止后停发，
`_motion_resume_gate` 只按接收时效判定 → 永久 blocked，车辆无法恢复。
兜底必须仅在能证明静止时放行。
"""

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"

METHOD_NAMES = {
    "_motion_resume_gate",
    "_resume_gate_feedback_stale_allowed",
    "_log_resume_feedback_stale_allowed",
    "normalize_angle",
}


def _load_methods():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    methods = [
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name in METHOD_NAMES
    ]
    namespace = {
        "math": math,
        "time": SimpleNamespace(monotonic=lambda: 100.0),
        "RESUME_DRIVE_FEEDBACK_MAX_AGE": 0.5,
        "HEADING_ABNORMAL_THRESHOLD": 15.0,
        "POST_CALIB_RELEASE_LATERAL_M": 0.5,
        "BOUNDARY_STOP_LINEAR_MPS": 0.01,
        "BOUNDARY_STOP_ANGULAR_RAD_S": 0.05,
    }
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace


NOW = 1000.0


def _make_node(**overrides):
    namespace = _load_methods()
    node = SimpleNamespace(
        nav_context={"target_waypoint": (120.0, 30.0, 0.0)},
        current_gps=(120.0, 30.0),
        _position_sample_trusted=True,
        rtk_solution_ready=True,
        _boundary_drive_stamp_ns=1,
        _boundary_drive_receive_monotonic=NOW - 0.1,
        _boundary_drive_velocity=(0.0, 0.0),
        _boundary_stop_monotonic=NOW - 5.0,
        last_state="HOLD",
        stanley_path_direction=0.0,
        stanley_path_start=None,
        imu_yaw=0.0,
        _resume_feedback_stale_log_time=0.0,
        get_logger=Mock(return_value=Mock()),
    )
    for key, value in overrides.items():
        setattr(node, key, value)
    node.calculate_bearing = lambda lon1, lat1, lon2, lat2: 0.0
    node.calculate_lateral_error = lambda pos, start, end: 0.0
    for name in METHOD_NAMES:
        setattr(node, name, namespace[name].__get__(node))
    return node


def test_fresh_zero_feedback_passes_gate():
    node = _make_node()
    assert node._motion_resume_gate(NOW) == "ok"


def test_stale_feedback_with_zero_speed_and_hold_is_allowed():
    """反馈停发但最后一条为零速且底盘 HOLD：不再 blocked。"""
    node = _make_node(_boundary_drive_receive_monotonic=NOW - 5.0)
    assert node._resume_gate_feedback_stale_allowed(NOW) is True
    assert node._motion_resume_gate(NOW) == "ok"


def test_stale_feedback_still_rejects_moving_wheels():
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        _boundary_drive_velocity=(0.05, 0.0),
    )
    assert node._resume_gate_feedback_stale_allowed(NOW) is False
    assert node._motion_resume_gate(NOW) == "blocked"


def test_stale_feedback_rejects_when_not_in_hold():
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        last_state="NORMAL",
    )
    assert node._resume_gate_feedback_stale_allowed(NOW) is False
    assert node._motion_resume_gate(NOW) == "blocked"


def test_stale_feedback_rejects_without_stop_command():
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        _boundary_stop_monotonic=None,
    )
    assert node._resume_gate_feedback_stale_allowed(NOW) is False
    assert node._motion_resume_gate(NOW) == "blocked"


def test_stale_feedback_rejects_before_stop_command():
    """停车指令之前的时间点不允许兜底放行。"""
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        _boundary_stop_monotonic=NOW + 1.0,
    )
    assert node._resume_gate_feedback_stale_allowed(NOW) is False
    assert node._motion_resume_gate(NOW) == "blocked"


def test_stale_feedback_rejects_non_finite_velocity():
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        _boundary_drive_velocity=(float("nan"), 0.0),
    )
    assert node._resume_gate_feedback_stale_allowed(NOW) is False
    assert node._motion_resume_gate(NOW) == "blocked"


def test_missing_feedback_stamp_still_blocks():
    node = _make_node(_boundary_drive_stamp_ns=None)
    assert node._motion_resume_gate(NOW) == "blocked"


def test_fallback_still_applies_heading_gate():
    """兜底只解决反馈时效，航向异常仍要走原地校准。"""
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        imu_yaw=30.0,
    )
    assert node._motion_resume_gate(NOW) == "calibrate"


def test_fallback_log_is_rate_limited():
    node = _make_node(_boundary_drive_receive_monotonic=NOW - 5.0)
    node._log_resume_feedback_stale_allowed(NOW)
    node._log_resume_feedback_stale_allowed(NOW + 1.0)
    node._log_resume_feedback_stale_allowed(NOW + 3.5)
    logger = node.get_logger.return_value
    assert logger.warn.call_count == 2
