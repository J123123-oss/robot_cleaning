import ast
import math
from pathlib import Path
from types import MethodType
from unittest.mock import Mock

import pytest
from test_waypoint_tracking_recovery import _make_node


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def load_recovery_selector():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    constant = next(
        node for node in tree.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "SLOPE_RECOVERY_LATERAL_OFFSET"
                for target in node.targets)
    )
    method = next(
        node for cls in tree.body if isinstance(cls, ast.ClassDef)
        for node in cls.body
        if isinstance(node, ast.FunctionDef)
        and node.name == "_should_recover_slip_by_target_bearing"
    )
    namespace = {"math": math, "LOW_DISTANCE": 1.5}
    exec(compile(ast.Module(body=[constant], type_ignores=[]), str(SOURCE), "exec"), namespace)
    method.name = "select_recovery"
    exec(compile(ast.fix_missing_locations(ast.Module(
        body=[method], type_ignores=[])), str(SOURCE), "exec"), namespace)
    return namespace["select_recovery"]


@pytest.mark.parametrize(
    ("lateral_offset", "distance", "expected"),
    [(0.40, 12.0, True), (-0.31, 8.0, True), (0.14, 12.0, False),
     (0.40, 0.8, False), (float("nan"), 12.0, False)],
)
def test_first_heading_recovery_uses_target_bearing_only_for_clear_slip(
    lateral_offset, distance, expected
):
    selector = load_recovery_selector()
    assert selector(None, lateral_offset, distance) is expected


def test_slope_recovery_checks_direct_geofence_before_switching_modes():
    source = ast.unparse(ast.parse(SOURCE.read_text(encoding="utf-8")))
    move = source[source.index("def multi_waypoint_nav_generator("):]
    branch = move[move.index("self._should_recover_slip_by_target_bearing("):]
    branch = branch[:branch.index("if self.nav_context['waypoint_recalib_count'] >= 2:")]
    assert "segment_allowed_by_payload" in branch
    assert "trip_geofence_stop" in branch


def test_slope_recovery_uses_distance_based_speed_profile():
    source = ast.unparse(ast.parse(SOURCE.read_text(encoding="utf-8")))
    move = source[source.index("def multi_waypoint_nav_generator("):]
    bearing_mode = move[move.index("if self.nav_context.get('force_bearing_mode'):"):]
    bearing_mode = bearing_mode[:bearing_mode.index("bridge_drive_direction =")]
    assert "self.nav_context.get('slope_recovery_active')" in bearing_mode
    assert "current_base_speed = min(current_base_speed, LINEAR_SPEED_BASE * 0.5)" not in bearing_mode
    assert "if distance < LOW_DISTANCE:" in move
    assert "current_base_speed = LINEAR_SPEED_BASE * speed_scale" in move


def test_first_abnormal_heading_switches_to_target_bearing_on_sloped_segment():
    node, namespace = _make_node()
    node.imu_yaw = -30.0
    node.calculate_lateral_error.return_value = -0.4
    node.calculate_bearing.return_value = -2.5
    node._should_recover_slip_by_target_bearing = MethodType(load_recovery_selector(), node)
    generator = node.multi_waypoint_nav_generator()

    outputs = [next(generator) for _ in range(5)]

    assert outputs[-1] == (0.0, 0.0)
    assert node.nav_context["calibration_active"] is True
    assert node.nav_context["waypoint_recalib_count"] == 1
    assert node.nav_context["slope_recovery_active"] is True
    assert node.nav_context["force_bearing_mode"] is True
    assert node.nav_context["calib_target_heading"] == -2.5


def test_first_abnormal_heading_keeps_path_calibration_without_lateral_slip():
    node, _ = _make_node()
    node.imu_yaw = -30.0
    node.calculate_lateral_error.return_value = -0.1
    node._should_recover_slip_by_target_bearing = MethodType(load_recovery_selector(), node)
    generator = node.multi_waypoint_nav_generator()

    assert [next(generator) for _ in range(5)][-1] == (0.0, 0.0)
    assert node.nav_context.get("force_bearing_mode") is False
    assert node.nav_context["calib_target_heading"] == -6.8


def test_slip_recovery_stops_if_direct_target_path_is_outside_geofence():
    node, _ = _make_node()
    node.imu_yaw = -30.0
    node.calculate_lateral_error.return_value = -0.4
    node._should_recover_slip_by_target_bearing = MethodType(load_recovery_selector(), node)
    node.enable_geofence = True
    node.geofence_payload = {"areas": []}
    node.trip_geofence_stop = Mock()
    generator = node.multi_waypoint_nav_generator()

    assert [next(generator) for _ in range(5)][-1] == (0.0, 0.0)
    node.trip_geofence_stop.assert_called_once_with("slope_recovery_outside_allowed_region")
    assert node.nav_context.get("slope_recovery_active") is not True
