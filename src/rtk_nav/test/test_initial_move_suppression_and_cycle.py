# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

"""INITIAL_MOVE 区域超声波屏蔽距离上限 + 边界矫正周期计数不被传感器释放清零。"""

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
LAUNCH_PATH = Path(__file__).parents[1] / "launch" / "run.launch.py"

METHODS = {
    "_is_ultrasonic_suppression_allowed", "_exit_ultrasonic_suppression",
    "_reset_ultrasonic_suppression_runtime", "_suppression_area_matches",
    "_suppression_area_identity", "_start_boundary_correction",
    "_record_boundary_cycle", "_reset_boundary_cycle_tracking",
    "_boundary_cycle_moved_away", "_reset_boundary_correction",
    "_boundary_sensors_for_motion", "_raw_boundary_sensor_names",
    "_active_boundary_sensor_names",
}


def _build_node():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    source_class = next(item for item in tree.body
                        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode")
    body = [item for item in source_class.body
            if isinstance(item, ast.FunctionDef) and item.name in METHODS]
    # staticmethod 装饰器在 exec 后仍有效
    node_class = ast.ClassDef("Node", [], [], body, [])
    constants = [item for item in tree.body if isinstance(item, ast.Assign)]
    classes = [item for item in tree.body if isinstance(item, ast.ClassDef)
               and item.name in {"NavState", "ControlMode", "BoundaryCorrectState"}]
    scope = {"math": math, "time": SimpleNamespace(monotonic=lambda: 0.0)}
    exec(compile(ast.fix_missing_locations(ast.Module(constants + classes + [node_class], [])),
                 str(SOURCE_PATH), "exec"), scope)
    node = scope["Node"]()
    node.NavState = scope["NavState"]
    node.ControlMode = scope["ControlMode"]
    node.get_logger = Mock()
    # 简化平面坐标：1e-5 度 ≈ 1 m
    node.latlon_to_utm = lambda lat, lon: (lon * 1e5, lat * 1e5)
    return node, scope


@pytest.fixture
def gate_node():
    node, _ = _build_node()
    node.current_control_mode = node.ControlMode.AUTO_CLEANING
    node._rtk_ready_for_ultrasonic_suppression = lambda: True
    node.current_cleaning_area = "bridge-8-6"
    node.get_cleaning_area_for_waypoint = lambda: "bridge-8-6"
    node.ultrasonic_suppression_areas = {"bridge-8-6"}
    node.ultrasonic_suppression_active = False
    node.ultrasonic_suppression_area = ""
    node.boundary_correct_locked = False
    node.current_waypoint_idx = 0
    node.waypoints = [(0.0, 0.0, 0.0)]
    node.initial_move_suppression_distance_m = 10.0
    node.nav_context = {"nav_state": node.NavState.INITIAL_MOVE}
    return node


def test_initial_move_suppressed_within_distance(gate_node):
    gate_node.calc_distance_to_waypoint = lambda wp: 0.9
    assert gate_node._is_ultrasonic_suppression_allowed()
    assert gate_node.ultrasonic_suppression_active


def test_initial_move_not_suppressed_beyond_distance(gate_node):
    gate_node.calc_distance_to_waypoint = lambda wp: 10.5
    assert not gate_node._is_ultrasonic_suppression_allowed()
    assert not gate_node.ultrasonic_suppression_active


def test_initial_move_distance_limit_is_configurable(gate_node):
    gate_node.initial_move_suppression_distance_m = 0.5
    gate_node.calc_distance_to_waypoint = lambda wp: 0.9
    assert not gate_node._is_ultrasonic_suppression_allowed()


def test_initial_move_unknown_distance_is_not_suppressed(gate_node):
    gate_node.calc_distance_to_waypoint = lambda wp: float("inf")
    assert not gate_node._is_ultrasonic_suppression_allowed()


def test_waypoint_move_unaffected_by_initial_distance_limit(gate_node):
    gate_node.nav_context["nav_state"] = gate_node.NavState.WAYPOINT_MOVE
    gate_node.calc_distance_to_waypoint = lambda wp: 100.0
    assert gate_node._is_ultrasonic_suppression_allowed()


def test_launch_declares_initial_move_suppression_distance_default_10m():
    source = LAUNCH_PATH.read_text(encoding="utf-8")
    assert '"initial_move_suppression_distance_m"' in source
    assert 'default_value=TextSubstitution(text="10.0")' in source
    assert "ld.add_action(declare_initial_move_suppression_distance_arg)" in source


@pytest.fixture
def cycle_node():
    node, scope = _build_node()
    node.BoundaryCorrectState = scope["BoundaryCorrectState"]
    node.mid_left = node.mid_right = node.back_left = node.back_right = False
    node.confirmed_sensors = set()
    node.nav_context = {}
    node.imu_yaw = 0.0
    node.current_gps = (0.0, 0.0)
    node.rtk_solution_ready = True
    node._position_sample_trusted = True
    node._position_trusted_time = 0.0
    node._fallback_age = lambda now, stamp: now - stamp
    node._get_live_blocked_directions = lambda: set()
    node._pause_boundary_retreat_timeout = Mock()
    node.publish_stop_speed = Mock()
    node._reset_boundary_cycle_tracking()
    node._reset_boundary_correction()
    node.cycle_max = scope["BOUNDARY_CYCLE_MAX"]
    return node


def _one_cycle(node):
    """模拟一次完整矫正：触发 → 启动 → 传感器释放 → 完成。"""
    node.back_right = True
    node._start_boundary_correction(0.0, {"back_right"})
    node.back_right = False
    exhausted = node._record_boundary_cycle()
    node._reset_boundary_correction()
    return exhausted


def test_cycle_count_survives_sensor_release_and_hits_limit(cycle_node):
    results = [_one_cycle(cycle_node) for _ in range(cycle_node.cycle_max)]
    assert results[:-1] == [False] * (cycle_node.cycle_max - 1)
    assert results[-1] is True


def test_cycle_count_resets_when_trigger_moves_far_away(cycle_node):
    _one_cycle(cycle_node)
    _one_cycle(cycle_node)
    cycle_node.current_gps = (2e-5, 0.0)  # ≈2 m 外的新位置
    assert _one_cycle(cycle_node) is False
    assert cycle_node.boundary_cycle_count == 1


def test_cycle_reset_distance_is_configurable(cycle_node):
    cycle_node.boundary_cycle_reset_distance_m = 3.0
    _one_cycle(cycle_node)
    _one_cycle(cycle_node)
    cycle_node.current_gps = (2e-5, 0.0)  # ≈2 m，未超过 3 m
    assert _one_cycle(cycle_node) is True


def test_launch_declares_boundary_cycle_reset_distance_default_1m():
    source = LAUNCH_PATH.read_text(encoding="utf-8")
    assert '"boundary_cycle_reset_distance_m"' in source
    assert 'default_value=TextSubstitution(text="1.0")' in source
    assert "ld.add_action(declare_boundary_cycle_reset_distance_arg)" in source


def test_cycle_count_resets_on_different_sensor_group(cycle_node):
    _one_cycle(cycle_node)
    _one_cycle(cycle_node)
    cycle_node.mid_left = True
    cycle_node._start_boundary_correction(0.0, {"mid_left"})
    assert cycle_node.boundary_cycle_count == 0
