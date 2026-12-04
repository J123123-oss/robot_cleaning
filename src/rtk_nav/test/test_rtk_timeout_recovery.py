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
            and node.name == "_resume_from_rtk_timeout"
        ],
    )]
    scope = {
        "NavState": SimpleNamespace(
            PAUSE="PAUSE",
            WAYPOINT_MOVE="WAYPOINT_MOVE",
            INITIAL_MOVE="INITIAL_MOVE",
            IDLE="IDLE",
            COMPLETED="COMPLETED",
        ),
        "RTK_DATA_TIMEOUT": 1.0,
        "RTK_RECOVERY_STABLE_SEC": 0.5,
        "ERROR_RTK_TIMEOUT": 8,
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
    node._rtk_recovery_since = None
    node.stanley_path_start = object()
    node.stanley_path_direction = object()
    node.multi_waypoint_generator = object()
    node.nav_running = True
    node.clear_rtk_error_bits = Mock()
    node.publish_nav_state = Mock()
    node.publish_stop_speed = Mock()
    node.get_logger = Mock()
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
    node.publish_nav_state.assert_called_once_with("WAYPOINT_MOVE")


def test_rtk_timeout_recovery_restarts_window_when_data_not_fixed():
    node = _make_node(_load_methods())

    assert node._resume_from_rtk_timeout(10.0) is False
    node.rtk_solution_ready = False
    assert node._resume_from_rtk_timeout(10.2) is False
    node.rtk_solution_ready = True
    assert node._resume_from_rtk_timeout(10.3) is False
    assert node._resume_from_rtk_timeout(10.8) is True


def test_rtk_timeout_recovery_restores_initial_move_and_ignores_other_pause():
    node = _make_node(_load_methods())
    node.nav_context["pre_pause_state"] = "INITIAL_MOVE"

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._resume_from_rtk_timeout(10.5) is True
    assert node.nav_context["nav_state"] == "INITIAL_MOVE"

    other = _make_node(_load_methods())
    other.nav_context["pause_reason"] = "boundary_io_timeout"
    assert other._resume_from_rtk_timeout(10.0) is False


def test_rtk_timeout_recovery_waits_while_data_timed_out():
    node = _make_node(_load_methods())
    node.rtk_data_timed_out = True

    assert node._resume_from_rtk_timeout(10.0) is False
    assert node._rtk_recovery_since is None
