"""恢复门控只把"新鲜反馈且明确仍在运动"视为未停稳的回归。

2026-12-09 现场：人工确认已被接受，但 `/motor/drive_twist` 在静止后停发，
`_motion_resume_gate` 只按接收时效判定 → 永久 blocked。
2026-12-11 现场：停发后兜底仍要求最后一条实测速度接近零，残留的
0.02~0.03m/s 低速采样让兜底持续拒绝，人工只能重启服务。
现在缺失、过期以及低速残留都不阻塞；只有新鲜且明显非零的反馈才阻塞。
"""

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"

METHOD_NAMES = {
    "_motion_resume_gate",
    "_resume_feedback_still_moving",
    "_log_resume_feedback_stale_allowed",
    "_body_heading_for_drive_direction",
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
        "RESUME_DRIVE_STILL_LINEAR_MPS": 0.05,
        "RESUME_DRIVE_STILL_ANGULAR_RAD_S": 0.20,
        "HEADING_ABNORMAL_THRESHOLD": 15.0,
        "POST_CALIB_RELEASE_LATERAL_M": 0.5,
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
        _boundary_drive_receive_monotonic=NOW - 0.1,
        _boundary_drive_velocity=(0.0, 0.0),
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
    node._ensure_bridge_entry_direction = lambda bearing: "FORWARD"
    for name in METHOD_NAMES:
        setattr(node, name, namespace[name].__get__(node))
    return node


def test_fresh_zero_feedback_passes_gate():
    node = _make_node()
    assert node._motion_resume_gate(NOW) == "ok"


def test_stale_feedback_passes_without_stop_command():
    """反馈停发即放行，不再要求可证的零速样本或停车时刻。"""
    node = _make_node(_boundary_drive_receive_monotonic=NOW - 5.0)
    assert node._resume_feedback_still_moving(NOW) is False
    assert node._motion_resume_gate(NOW) == "ok"


def test_missing_feedback_passes_gate():
    node = _make_node(_boundary_drive_receive_monotonic=None)
    assert node._motion_resume_gate(NOW) == "ok"


def test_low_speed_residual_no_longer_blocks():
    """静止时残留的 0.02m/s 采样属于抖动，不再判定为未停稳。"""
    node = _make_node(_boundary_drive_velocity=(0.02, 0.0))
    assert node._resume_feedback_still_moving(NOW) is False
    assert node._motion_resume_gate(NOW) == "ok"


def test_fresh_moving_wheels_still_block():
    node = _make_node(_boundary_drive_velocity=(0.08, 0.0))
    assert node._resume_feedback_still_moving(NOW) is True
    assert node._motion_resume_gate(NOW) == "blocked"


def test_fresh_rotation_still_blocks():
    node = _make_node(_boundary_drive_velocity=(0.0, 0.35))
    assert node._motion_resume_gate(NOW) == "blocked"


def test_stale_moving_sample_does_not_block():
    """陈旧的高速采样不能再阻塞：停车后电机不再刷新采样戳。"""
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        _boundary_drive_velocity=(0.20, 0.0),
    )
    assert node._motion_resume_gate(NOW) == "ok"


def test_non_finite_velocity_does_not_block():
    node = _make_node(_boundary_drive_velocity=(float("nan"), 0.0))
    assert node._motion_resume_gate(NOW) == "ok"


def test_fallback_still_applies_heading_gate():
    """反馈条件放宽后，航向异常仍要走原地校准。"""
    node = _make_node(
        _boundary_drive_receive_monotonic=NOW - 5.0,
        imu_yaw=30.0,
    )
    assert node._motion_resume_gate(NOW) == "calibrate"


def test_untracked_position_or_missing_target_still_blocks():
    assert _make_node(_position_sample_trusted=False)._motion_resume_gate(NOW) == "blocked"
    assert _make_node(
        nav_context={"target_waypoint": None}
    )._motion_resume_gate(NOW) == "blocked"


def test_fallback_log_is_rate_limited():
    node = _make_node(_boundary_drive_receive_monotonic=NOW - 5.0)
    node._log_resume_feedback_stale_allowed(NOW)
    node._log_resume_feedback_stale_allowed(NOW + 1.0)
    node._log_resume_feedback_stale_allowed(NOW + 3.5)
    logger = node.get_logger.return_value
    assert logger.warn.call_count == 2
