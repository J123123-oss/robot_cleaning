# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _function(tree, name):
    return next(node for node in ast.walk(tree)
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
                and node.name == name)


def _source_tree():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    return source, ast.parse(source)


def test_heading_callback_tracks_continuous_zero_angle_frames():
    _, tree = _source_tree()
    callback = ast.unparse(_function(tree, "heading_callback"))

    assert "zero_angle_start_time" in callback
    assert "msg.angle_x == 0.0 and msg.angle_y == 0.0" in callback


def test_rtk_timeout_handler_consumes_zero_angle_timeout():
    _, tree = _source_tree()
    handler = ast.unparse(_function(tree, "handle_rtk_data_timeout"))

    assert "zero_angle_start_time" in handler
    assert "RTK_DATA_TIMEOUT" in handler
    assert "rtk_timeout" in handler


def test_heading_timeout_recovery_rebuilds_navigation_generator():
    _, tree = _source_tree()
    handler = _function(tree, "handle_rtk_data_timeout")
    state_class = next(node for node in tree.body
                       if isinstance(node, ast.ClassDef) and node.name == "NavState")
    constants = [node for node in tree.body if isinstance(node, ast.Assign)]
    navigation = ast.ClassDef("Navigation", [], [], [handler], [])
    scope = {"time": SimpleNamespace(monotonic=lambda: 20.0), "math": math}
    exec(compile(ast.fix_missing_locations(ast.Module(
        constants + [state_class, navigation], [])), str(SOURCE_PATH), "exec"), scope)
    node = scope["Navigation"]()
    state = scope["NavState"]
    node.zero_angle_start_time = None
    node.heading_abnormal_start_time = 1.0
    node.heading_timed_out = True
    node._last_heading_recovery_check = 0.0
    node.nav_context = {"nav_state": state.PAUSE, "pause_reason": "heading_timeout",
                        "pre_pause_state": state.WAYPOINT_MOVE, "brush_active": False}
    node.multi_waypoint_generator = iter([(0.0, 0.0)])
    node.nav_running = False
    node._is_heading_normal = Mock(return_value=True)
    node.clear_rtk_error_bits = Mock()
    node.publish_brush_speed = Mock()
    node.publish_stop_speed = Mock()
    node.brush_speed_rpm = 70.0
    node._prepare_auto_cleaning_heading_gate = Mock()

    def _gate_side_effect(*args, **kwargs):
        node.multi_waypoint_generator = None
        node.nav_running = False

    node._prepare_auto_cleaning_heading_gate.side_effect = _gate_side_effect
    node.get_logger = Mock(return_value=Mock())

    assert node.handle_rtk_data_timeout() is False
    assert node.nav_context["nav_state"] == state.PAUSE
    assert node.multi_waypoint_generator is None
    assert node.nav_running is False
    node._prepare_auto_cleaning_heading_gate.assert_called_once_with(
        "航向异常恢复", force=True
    )


def test_heading_recovery_requires_fixed_quality_and_segment_error():
    _, tree = _source_tree()
    source = ast.unparse(_function(tree, "_is_heading_normal"))

    assert "last_gps_status" in source
    assert "last_orientation_status" in source
    assert "position_data_valid" in source
    assert "rtk_solution_ready" in source
    assert "get_heading_error" in source


def test_heading_timeout_stays_paused_when_data_is_not_fresh():
    _, tree = _source_tree()
    handler = _function(tree, "handle_rtk_data_timeout")
    state_class = next(node for node in tree.body
                       if isinstance(node, ast.ClassDef) and node.name == "NavState")
    constants = [node for node in tree.body if isinstance(node, ast.Assign)]
    navigation = ast.ClassDef("Navigation", [], [], [handler], [])
    scope = {"time": SimpleNamespace(monotonic=lambda: 20.0), "math": math}
    exec(compile(ast.fix_missing_locations(ast.Module(
        constants + [state_class, navigation], [])), str(SOURCE_PATH), "exec"), scope)
    node = scope["Navigation"]()
    node.zero_angle_start_time = None
    node.heading_abnormal_start_time = 1.0
    node.heading_timed_out = True
    node._last_heading_recovery_check = 0.0
    node.nav_context = {"nav_state": scope["NavState"].PAUSE,
                        "pause_reason": "heading_timeout"}
    node.nav_running = False
    node._is_heading_normal = Mock(return_value=False)

    assert node.handle_rtk_data_timeout() is True
    assert node.nav_context["nav_state"] == scope["NavState"].PAUSE
    assert node.nav_running is False


def _heading_normal_node(target_heading):
    _, tree = _source_tree()
    method = _function(tree, "_is_heading_normal")
    constants = [node for node in tree.body if isinstance(node, ast.Assign)]
    navigation = ast.ClassDef("Navigation", [], [], [method], [])
    scope = {"time": SimpleNamespace(monotonic=lambda: 10.0), "math": math}
    exec(compile(ast.fix_missing_locations(ast.Module(
        constants + [navigation], [])), str(SOURCE_PATH), "exec"), scope)
    node = scope["Navigation"]()
    node.last_wtrtk_time = 10.0
    node.zero_angle_start_time = None
    node.last_gps_status = 4
    node.last_orientation_status = 4
    node.position_data_valid = True
    node.rtk_solution_ready = True
    node.stanley_path_direction = target_heading
    node.nav_context = {}
    node.imu_yaw = 0.0
    node.get_heading_error = (
        lambda target: (target - node.imu_yaw + 180.0) % 360.0 - 180.0
    )
    return node


def test_heading_normal_requires_segment_error_and_fixed_quality():
    node = _heading_normal_node(0.0)
    assert node._is_heading_normal() is True

    node.stanley_path_direction = 90.0
    assert node._is_heading_normal() is False

    node.stanley_path_direction = 0.0
    node.last_gps_status = 3
    assert node._is_heading_normal() is False


def test_heading_normal_without_target_heading_keeps_gate_fallback():
    node = _heading_normal_node(None)

    # 目标航向缓存缺失时无法比较误差，交由后续 AUTO 航向门控处理。
    assert node._is_heading_normal() is True
