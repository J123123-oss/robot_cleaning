import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


def _load_methods():
    source_path = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
    tree = ast.parse(source_path.read_text(encoding="utf-8"))
    node_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "RTKNavControlNode"
    )
    body = [ast.ClassDef(
        name="Navigation", bases=[], keywords=[], decorator_list=[],
        body=[
            node for node in node_class.body
            if isinstance(node, ast.FunctionDef)
            and node.name in {"_resume_from_rtk_timeout", "_reset_rtk_recovery_window"}
        ],
    )]
    scope = {
        "NavState": SimpleNamespace(
            PAUSE="PAUSE",
            WAYPOINT_MOVE="WAYPOINT_MOVE",
            WAYPOINT_CALIB="WAYPOINT_CALIB",
            INITIAL_MOVE="INITIAL_MOVE",
            IDLE="IDLE",
            COMPLETED="COMPLETED",
        ),
        "RTK_DATA_TIMEOUT": 1.0,
        "RTK_RECOVERY_STABLE_SEC": 0.5,
        "RTK_RECOVERY_MIN_SAMPLES": 5,
        "ERROR_RTK_TIMEOUT": 8,
        "math": __import__("math"),
    }
    exec(compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])),
                 str(source_path), "exec"), scope)
    return scope["Navigation"]


def _make_node(methods, state="PAUSE", reason="rtk_timeout"):
    node = methods()
    node.nav_context = {
        "nav_state": state,
        "pause_reason": reason,
        "pre_pause_state": "WAYPOINT_MOVE",
    }
    node.last_wtrtk_time = 10.0
    node.rtk_data_timed_out = False
    node.rtk_solution_ready = True
    node._position_sample_trusted = True
    node.last_gps_status = 4
    node.last_orientation_status = 4
    node.position_data_valid = True
    node.imu_yaw = 0.0
    node._rtk_recovery_since = None
    node._rtk_recovery_sample_count = 6
    node._rtk_recovery_max_gap = 0.1
    node._rtk_recovery_last_frame_time = 10.0
    node.stanley_path_start = object()
    node.stanley_path_direction = object()
    node.multi_waypoint_generator = object()
    node.nav_running = True
    node.clear_rtk_error_bits = Mock()
    node.publish_stop_speed = Mock()
    node.get_logger = Mock()
    node._prepare_auto_cleaning_heading_gate = Mock()
    node._motion_resume_gate = lambda now: "ok"
    node._reset_heading_abnormal_tracking = Mock()
    node._log_resume_gate_blocked = Mock()
    return node


def test_rtk_timeout_resumes_after_stable_dual_fixed_window():
    node = _make_node(_load_methods())

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._resume_from_rtk_timeout(10.2) is False
    assert node._resume_from_rtk_timeout(10.5) is True

    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["pre_pause_state"] is None
    assert node.stanley_path_start is None
    assert node.stanley_path_direction is None
    assert node.multi_waypoint_generator is None
    assert node.nav_running is False
    node.clear_rtk_error_bits.assert_called_once_with(8)
    node._prepare_auto_cleaning_heading_gate.assert_called_once_with(
        "RTK数据恢复", force=True
    )


def test_rtk_timeout_recovery_restarts_window_when_data_not_fixed():
    node = _make_node(_load_methods())

    assert node._resume_from_rtk_timeout(10.0) is False
    node.rtk_solution_ready = False
    assert node._resume_from_rtk_timeout(10.2) is False
    assert node._rtk_recovery_since is None
    node.rtk_solution_ready = True
    node._rtk_recovery_sample_count = 6
    node._rtk_recovery_max_gap = 0.1
    assert node._resume_from_rtk_timeout(10.3) is False
    assert node._resume_from_rtk_timeout(10.8) is True


def test_rtk_timeout_recovery_requires_enough_fresh_samples():
    node = _make_node(_load_methods())
    node._rtk_recovery_sample_count = 4

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._resume_from_rtk_timeout(10.5) is False


def test_rtk_timeout_recovery_rejects_large_frame_gap():
    node = _make_node(_load_methods())
    node._rtk_recovery_max_gap = 1.2

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._resume_from_rtk_timeout(10.5) is False


def test_rtk_timeout_recovery_restores_initial_move_and_ignores_other_pause():
    node = _make_node(_load_methods())
    node.nav_context["pre_pause_state"] = "INITIAL_MOVE"

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._resume_from_rtk_timeout(10.5) is True
    assert node.nav_context["nav_state"] == "INITIAL_MOVE"

    other = _make_node(_load_methods())
    other.nav_context["pause_reason"] = "boundary_io_timeout"
    assert other._resume_from_rtk_timeout(10.0) is False


def test_rtk_timeout_recovery_restores_waypoint_calib_generator():
    node = _make_node(_load_methods())
    node.nav_context["pre_pause_state"] = "WAYPOINT_CALIB"
    node.nav_context["calib_generator"] = object()
    node.nav_context["calibration_active"] = False

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._resume_from_rtk_timeout(10.5) is True

    assert node.nav_context["nav_state"] == "WAYPOINT_CALIB"
    assert node.nav_context["calib_generator"] is None
    assert node.nav_context["calibration_active"] is True


def test_rtk_timeout_recovery_waits_while_data_timed_out():
    node = _make_node(_load_methods())
    node.rtk_data_timed_out = True

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._rtk_recovery_since is None


def test_rtk_timeout_pause_keeps_zero_speed_alive():
    source_path = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
    source = source_path.read_text(encoding="utf-8")
    block = source[
        source.index("def handle_rtk_data_timeout"):
        source.index("def _reset_rtk_recovery_window")
    ]
    timeout_branch = block[block.index("if not self.rtk_data_timed_out"):]
    assert "else:" in timeout_branch
    assert "断流暂停期间持续下发零速保持" in timeout_branch
    assert "self.publish_stop_speed()" in timeout_branch
