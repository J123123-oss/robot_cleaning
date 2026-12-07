import ast
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Optional
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from rtk_nav.geofence_geometry import (
    point_allowed_by_payload,
    point_allowed_with_clearance,
    segment_allowed_by_payload,
    segment_allowed_with_clearance,
    segment_coverage_entry,
    segment_recovery_candidates,
)

SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _load_navigation():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    method_names = {
        "_current_segment_recovery_bounds",
        "_segment_recovery_clearance_levels",
        "_point_clearance_level",
        "_outside_retreat_leg_allowed",
        "_segment_recovery_analysis",
        "_segment_recovery_plan",
        "_segment_recovery_turn_blocked",
        "_select_waypoint_recovery_leg",
        "_pause_waypoint_recovery_turn_blocked",
        "_reset_waypoint_recovery_leg_policy",
        "_release_waypoint_recovery_brush_hold",
        "_service_geofence_recovery_plan",
        "_direct_geofence_recovery_plan",
        "_find_geofence_recovery_path",
        "_geofence_recovery_safety_payload",
        "_nearest_bridge_recovery_target",
        "_bridge_only_payload",
        "_point_in_bridge_corridor",
        "_waypoint_recovery_segment_allowed",
        "_is_bridge_area_name",
        "get_cleaning_area_for_waypoint",
        "normalize_angle",
        "calculate_bearing",
    }
    node_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "RTKNavControlNode"
    )
    body = [node for node in tree.body if isinstance(node, ast.Assign)]
    body += [node for node in tree.body if isinstance(node, ast.AnnAssign)]
    body.append(ast.ClassDef(
        name="Navigation", bases=[], keywords=[], decorator_list=[],
        body=[
            node for node in node_class.body
            if isinstance(node, ast.FunctionDef) and node.name in method_names
        ],
    ))
    namespace = {
        "math": math,
        "time": SimpleNamespace(monotonic=lambda: 10.0),
        "Optional": Optional,
        "segment_recovery_candidates": segment_recovery_candidates,
        "point_allowed_by_payload": point_allowed_by_payload,
        "point_allowed_with_clearance": point_allowed_with_clearance,
        "segment_allowed_by_payload": segment_allowed_by_payload,
        "segment_allowed_with_clearance": segment_allowed_with_clearance,
        "segment_coverage_entry": segment_coverage_entry,
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


def _bridge_payload():
    return {
        "bridges": [{
            "name": "bridge-test",
            "centerline_utm": [[0.0, 0.0], [2.0, 0.0]],
            "expansion_radius_m": 0.45,
        }],
        "bridge_expansion_radius_m": 0.45,
    }


def _area_payload():
    return {
        "areas": [{
            "name": "area-test",
            "boundary_utm": [
                [-1.0, -0.5],
                [3.0, -0.5],
                [3.0, 0.5],
                [-1.0, 0.5],
            ],
        }],
        "bridges": [],
    }


def _make_node(payload=None):
    namespace = _load_navigation()
    node = namespace["Navigation"]()
    node.geofence_payload = payload or _bridge_payload()
    node.enable_geofence = True
    node.geofence_recovery_clearance_m = 0.15
    node.nav_context = {}
    node.waypoints = [(0.0, 0.0, 0.0), (0.00002, 0.0, 90.0)]
    node.waypoint_areas = ["", ""]
    node.current_waypoint_idx = 1
    node.stanley_path_start = (0.0, 0.0)
    node.current_gps = (0.0, 0.0)
    node.imu_yaw = 90.0
    node.brush_active = True
    node.check_and_control_brush = Mock()
    node.latlon_to_utm = lambda lat, lon: (lon * 100000.0, lat * 100000.0)
    node.get_cleaning_area_for_waypoint = lambda: node.waypoint_areas[
        node.current_waypoint_idx
    ]
    node.get_logger = Mock(return_value=Mock())
    return node, namespace


def test_segment_recovery_candidates_retreat_margin_inside_the_end():
    candidates = segment_recovery_candidates(
        (2.1, 0.0), (0.0, 0.0), (2.0, 0.0), margin_m=0.45
    )

    assert candidates[0] == pytest.approx((1.55, 0.0))
    assert math.dist(candidates[0], (2.1, 0.0)) == pytest.approx(0.55)
    assert all(0.45 - 1e-9 <= point[0] <= 1.55 + 1e-9 for point in candidates)


def test_segment_recovery_plan_returns_margin_point_then_waypoint():
    node, _ = _make_node()

    path = node._segment_recovery_plan((2.1, 0.0), (2.0, 0.0))

    assert path is not None
    assert path[0] == pytest.approx((2.1, 0.0))
    assert path[1] == pytest.approx((1.55, 0.0))
    assert path[2] == pytest.approx((2.0, 0.0))
    assert node.nav_context["waypoint_recovery_leg_clearance_m"] == pytest.approx(
        0.15
    )
    assert node.nav_context["waypoint_recovery_brush_held_off"] is True
    node.check_and_control_brush.assert_called_once()


def test_segment_recovery_plan_allows_inside_edge_start_with_full_coverage():
    node, _ = _make_node(_area_payload())

    path = node._segment_recovery_plan((1.0, 0.42), (2.0, 0.0))

    assert path is not None
    assert path[0] == pytest.approx((1.0, 0.42))
    # 起点贴边只要求整条回边仍被允许区域覆盖，不再按起点余量降级；
    # 逐帧只复核覆盖，目标点余量在规划时检查一次。
    assert node.nav_context["waypoint_recovery_leg_clearance_m"] == pytest.approx(
        0.15
    )


def test_segment_recovery_plan_rejects_large_pivot_inside_bridge():
    node, _ = _make_node()
    node.imu_yaw = 0.0

    assert node._segment_recovery_plan((2.1, 0.0), (2.0, 0.0)) is None


def test_segment_recovery_plan_rejects_position_outside_the_fence():
    node, _ = _make_node()

    assert node._segment_recovery_plan((1.0, 0.8), (2.0, 0.0)) is None
    assert node.nav_context.get("waypoint_recovery_leg_clearance_m") is None
    assert node.nav_context.get("waypoint_recovery_brush_held_off") is None


def test_segment_recovery_plan_rejects_retreat_beyond_one_meter():
    node, _ = _make_node()

    assert node._segment_recovery_plan((2.6, 0.0), (2.0, 0.0)) is None


def test_recovery_service_prefers_segment_plan_without_visibility_search():
    node, _ = _make_node()

    def _no_worker():
        raise AssertionError("visibility search must stay disabled by default")

    node._ensure_geofence_planner_executor = _no_worker

    status, path = node._service_geofence_recovery_plan(
        (2.1, 0.0), (2.0, 0.0)
    )

    assert status == "ready"
    assert path[1] == pytest.approx((1.55, 0.0))


def test_recovery_service_falls_back_to_direct_check_when_projection_fails():
    node, _ = _make_node()
    node._direct_geofence_recovery_plan = Mock(return_value=None)
    node._ensure_geofence_planner_executor = Mock(
        side_effect=AssertionError("visibility search must stay disabled")
    )

    status, path = node._service_geofence_recovery_plan(
        (1.0, 0.8), (2.0, 0.0)
    )

    assert status == "blocked"
    assert path is None
    node._direct_geofence_recovery_plan.assert_called_once()


def test_segment_recovery_analysis_allows_outside_start_one_way_retreat():
    node, _ = _make_node()

    analysis = node._segment_recovery_analysis(
        (2.46, 0.0), (2.0, 0.0), allow_outside_start=True
    )

    assert analysis is not None
    assert analysis["outside_start"] is True
    assert analysis["target"] == pytest.approx((1.55, 0.0))
    # 起点在外时按解析区间确认“进入后不再离开”，余量取目标点余量。
    assert analysis["leg_clearances"][0] == pytest.approx(0.15)
    plan = node._segment_recovery_plan((2.46, 0.0), (2.0, 0.0))
    assert plan is not None
    assert plan[1] == pytest.approx((1.55, 0.0))
    assert node.nav_context["waypoint_recovery_outside_leg"] is True


def test_outside_start_retreat_still_respects_one_meter_limit():
    node, _ = _make_node()

    assert node._segment_recovery_analysis(
        (2.6, 0.0), (2.0, 0.0), allow_outside_start=True
    ) is None


def test_waypoint_recovery_segment_allows_outside_start_without_cached_flag():
    node, _ = _make_node()
    node.nav_context = {}

    assert node._waypoint_recovery_segment_allowed(
        (2.46, 0.0), (1.55, 0.0)
    ) is True
    assert node._waypoint_recovery_segment_allowed(
        (2.46, 0.0), (3.0, 0.0)
    ) is False


def test_segment_recovery_analysis_keeps_per_leg_clearances():
    node, _ = _make_node()

    analysis = node._segment_recovery_analysis((2.1, 0.0), (2.0, 0.0))

    assert analysis is not None
    assert analysis["leg_clearances"] == pytest.approx([0.15, 0.15])


def test_waypoint_recovery_reselects_direction_for_each_leg():
    node, _ = _make_node()
    node.nav_context.update({
        "waypoint_recovery_direction": -1,
        "force_bearing_target": None,
    })
    node.imu_yaw = 90.0

    assert node._select_waypoint_recovery_leg(
        10.0, 10.0, 10.00001, 10.0
    ) is True

    assert node.nav_context["waypoint_recovery_direction"] == 1
    assert node.nav_context["force_bearing_target"] == pytest.approx(0.0)
    assert node.nav_context["waypoint_recovery_leg_target"] == pytest.approx(
        (10.0, 10.00001)
    )

    node.imu_yaw = 0.0
    assert node._select_waypoint_recovery_leg(
        10.0, 10.0, 9.99999, 10.0
    ) is True
    assert node.nav_context["waypoint_recovery_direction"] == -1


def test_waypoint_recovery_second_leg_checks_bridge_pivot_limit():
    node, _ = _make_node()
    node.imu_yaw = 0.0

    # 起点在桥架中心线上，目标向东，最小原地转角为90°，超过45°限制。
    assert node._select_waypoint_recovery_leg(
        0.0, 0.0, 0.0, 0.00001
    ) is False

    # 远离桥架的普通区域允许同样的转向。
    assert node._select_waypoint_recovery_leg(
        10.0, 10.0, 10.0, 10.00001
    ) is True


def test_reset_waypoint_recovery_policy_releases_brush_hold():
    node, _ = _make_node()
    node.nav_context["waypoint_recovery_brush_held_off"] = True

    node._reset_waypoint_recovery_leg_policy()

    assert node.nav_context["waypoint_recovery_leg_clearance_m"] is None
    assert node.nav_context["waypoint_recovery_leg_clearances"] is None
    assert node.nav_context["waypoint_recovery_leg_target"] is None
    assert node.nav_context["waypoint_recovery_outside_leg"] is False
    assert node.nav_context["waypoint_recovery_brush_held_off"] is False
    node.check_and_control_brush.assert_called()


def test_waypoint_recovery_segment_check_uses_planned_leg_clearance():
    node, _ = _make_node(_area_payload())
    node.nav_context["waypoint_recovery_leg_clearance_m"] = 0.0

    assert node._waypoint_recovery_segment_allowed(
        (1.0, 0.40), (1.2, 0.0)
    )
