import ast
import math
import sys
from pathlib import Path
from types import MethodType, SimpleNamespace
from typing import Optional
from unittest.mock import Mock

import pytest

PACKAGE = Path(__file__).parents[1]
LINEAR_SPEED_BASE = 0.35 / (2.0 * math.pi * 0.05 / 60.0)
sys.path.insert(0, str(PACKAGE))
from rtk_nav.geofence_geometry import (
    nearest_recovery_target, point_allowed_by_payload,
    point_allowed_with_clearance, point_to_polyline_distance,
    segment_allowed_by_payload, segment_coverage_entry,
    segment_recovery_candidates,
)


def offset_latlon_by_heading(lon, lat, heading_deg, distance_m):
    heading = math.radians(heading_deg)
    return (
        lon + distance_m * math.sin(heading) / 90000.0,
        lat + distance_m * math.cos(heading) / 111000.0,
    )


@pytest.fixture
def navigator():
    source = PACKAGE / "rtk_nav" / "rtk_nav.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    names = {
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
        "_service_geofence_recovery",
        "_geofence_recovery_safety_payload",
        "_point_in_bridge_corridor",
        "_build_bridge_limited_lateral_candidates",
        "_select_bridge_limited_lateral_recovery",
        "_resolve_post_calib_lateral_recovery",
        "_nearest_bridge_recovery_target",
        "_bridge_reentry_path_allowed",
        "_geofence_recovery_target_clearance",
        "_geofence_recovery_resume_path_safe",
        "_geofence_position_inside_recovery_clearance",
        "_abort_geofence_recovery",
        "_retry_geofence_recovery_blocked",
        "_release_waypoint_recovery_brush_hold",
        "_current_segment_recovery_bounds",
        "_segment_recovery_clearance_levels",
        "_point_clearance_level",
        "_outside_retreat_leg_allowed",
        "_segment_recovery_analysis",
    }
    methods = [item for item in ast.walk(tree)
               if isinstance(item, ast.FunctionDef) and item.name in names]
    selector = next(item for item in tree.body if isinstance(item, ast.FunctionDef)
                    and item.name == "select_geofence_recovery_heading")
    scope = {"math": math, "Tuple": tuple, "Optional": Optional,
             "time": SimpleNamespace(monotonic=lambda: 10.0),
             "NavState": SimpleNamespace(INITIAL_MOVE="INITIAL_MOVE", WAYPOINT_MOVE="WAYPOINT_MOVE"),
             "BOUNDARY_IO_MAX_AGE": 0.25,
             "GEOFENCE_RECOVERY_TURN_SPEED": 6.684508,
             "GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS": 3,
             "GEOFENCE_AUTO_RECOVERY_PROGRESS_RESET_M": 1.0,
             "GEOFENCE_RECOVERY_MIN_DRIVE_DISTANCE": 0.20,
             "GEOFENCE_RECOVERY_TARGET_TOLERANCE_M": 0.10,
             "RTK_FALLBACK_SENSOR_MAX_AGE": 0.25,
             "GEOFENCE_RECOVERY_DATA_WAIT_SEC": 5.0,
             "GEOFENCE_RECOVERY_DATA_LOST_MAX_SEC": 90.0,
             "GEOFENCE_RECOVERY_BLOCKED_RETRIES": 2,
             "GEOFENCE_RECOVERY_BLOCKED_RETRY_DELAY_SEC": 1.0,
             "BRIDGE_RECOVERY_MAX_HEADING_ERROR_DEG": 45.0,
             "LINEAR_SPEED_BASE": LINEAR_SPEED_BASE,
             "LOW_DISTANCE": 1.5,
             "GEOFENCE_AUTO_RECOVERY_MAX_WAIT_SEC": 90.0,
             "GEOFENCE_AUTO_RECOVERY_DELAY_SEC": 3.0,
             "GEOFENCE_STOP_WAIT_SEC": 10.0,
             "BRIDGE_LIMITED_RECOVERY_LOOKAHEADS_M": (0.5, 0.3),
             "BRIDGE_LIMITED_RECOVERY_SCALES": (1.0, 0.5, 0.25),
             "BRIDGE_REENTRY_MAX_DIST": 1.5,
             "BRIDGE_REENTRY_CORRIDOR_TOLERANCE_M": 0.15,
             "BRIDGE_REENTRY_SAMPLE_STEP_M": 0.05,
             "BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M": 0.05,
             "SEGMENT_RECOVERY_MARGIN_M": 0.45,
             "SEGMENT_RECOVERY_MAX_DISTANCE_M": 1.0,
             "SEGMENT_RECOVERY_MIN_MOVE_M": 0.05,
             "SEGMENT_RECOVERY_MIN_SEGMENT_M": 0.30,
             "SEGMENT_RECOVERY_MERGE_TARGET_M": 0.05,
             "SEGMENT_RECOVERY_PLAN_BUDGET_SEC": 0.25,
             "CALIB_SEGMENT_TURN_DEG": 45.0,
             "segment_recovery_candidates": segment_recovery_candidates,
             "segment_coverage_entry": segment_coverage_entry,
             "offset_latlon_by_heading": offset_latlon_by_heading,
             "nearest_recovery_target": nearest_recovery_target,
             "point_allowed_by_payload": point_allowed_by_payload,
             "point_to_polyline_distance": point_to_polyline_distance,
             "point_allowed_with_clearance": point_allowed_with_clearance,
             "segment_allowed_by_payload": lambda *_: True,
             "segment_allowed_with_clearance": lambda *_, **__: True,
             "String": lambda: SimpleNamespace(data="")}
    exec(compile(ast.Module(body=[selector, *methods], type_ignores=[]), str(source), "exec"), scope)
    node = SimpleNamespace(
        geofence_latched=True, geofence_recovery_active=False, geofence_recovery=None,
        geofence_recovery_clearance_m=0.0,
        geofence_recovery_target_clearance_m=0.5,
        geofence_entry_payload=None, geofence_entry_pending=False,
        gps_update_sequence=1, brush_active=True, _arrival_confirmation=Mock(),
        publish_stop_speed=Mock(), publish_geofence_recovery_ready=Mock(),
        get_logger=Mock(), geofence_payload={"areas": [], "bridges": [
            {"centerline_utm": [[0, 0], [0, 10]]}], "expansion_radius_m": 1.0,
            "bridge_expansion_radius_m": 1.0},
        waypoints=[(1, 2, 0)], current_waypoint_idx=0, _position_guard=SimpleNamespace(blocked=False),
        rtk_solution_ready=True, _position_sample_trusted=True, _position_trusted_time=10.0,
        last_wtrtk_time=10.0, last_io_time=10.0, _auto_heading_gate_pending=False,
        _boundary_stop_until=None, current_gps=(0.1, 5.0), imu_yaw=90.0,
        _fallback_age=lambda now, stamp: now - stamp, _boundary_chassis_stopped=Mock(return_value=True),
        _boundary_motion_inhibited=Mock(return_value=False),
        heading_abnormal_start_time=None, heading_timed_out=False,
        get_cleaning_area_for_waypoint=lambda: "clearing",
        _is_bridge_area_name=lambda area: str(area).startswith("bridge"),
        latlon_to_utm=lambda lat, lon: (lon, lat), check_geofence_position=Mock(return_value=False),
        nav_context={"nav_state": "PAUSE", "pause_reason": "geofence_stop",
                     "angle_abnormal_count": 0},
        publish_nav_state=Mock(), _boundary_blocks_motion=Mock(return_value=False),
        get_heading_error=lambda target: (target - node.imu_yaw + 180) % 360 - 180,
        normalize_angle=lambda value: (value + 180.0) % 360.0 - 180.0,
        _publish_geofence_recovery_active=Mock(), _publish_motor_speed=Mock(),
        trip_geofence_stop=Mock(), geofence_recovery_complete_pub=Mock(),
    )
    node._geofence_recovery_target_clearance = MethodType(
        scope["_geofence_recovery_target_clearance"], node
    )
    node._geofence_recovery_resume_path_safe = MethodType(
        scope["_geofence_recovery_resume_path_safe"], node
    )
    node._geofence_position_inside_recovery_clearance = MethodType(
        scope["_geofence_position_inside_recovery_clearance"], node
    )
    node._abort_geofence_recovery = MethodType(
        scope["_abort_geofence_recovery"], node
    )
    node._retry_geofence_recovery_blocked = MethodType(
        scope["_retry_geofence_recovery_blocked"], node
    )
    node._release_waypoint_recovery_brush_hold = MethodType(
        scope["_release_waypoint_recovery_brush_hold"], node
    )
    node._current_segment_recovery_bounds = MethodType(
        scope["_current_segment_recovery_bounds"], node
    )
    node._segment_recovery_clearance_levels = MethodType(
        scope["_segment_recovery_clearance_levels"], node
    )
    node._point_clearance_level = MethodType(
        scope["_point_clearance_level"], node
    )
    node._outside_retreat_leg_allowed = MethodType(
        scope["_outside_retreat_leg_allowed"], node
    )
    node._segment_recovery_analysis = MethodType(
        scope["_segment_recovery_analysis"], node
    )
    node._geofence_recovery_safety_payload = MethodType(
        scope["_geofence_recovery_safety_payload"], node
    )
    node._point_in_bridge_corridor = MethodType(
        scope["_point_in_bridge_corridor"], node
    )
    node._select_bridge_limited_lateral_recovery = MethodType(
        scope["_select_bridge_limited_lateral_recovery"], node
    )
    node._build_bridge_limited_lateral_candidates = MethodType(
        scope["_build_bridge_limited_lateral_candidates"], node
    )
    node._resolve_post_calib_lateral_recovery = MethodType(
        scope["_resolve_post_calib_lateral_recovery"], node
    )
    node._nearest_bridge_recovery_target = MethodType(
        scope["_nearest_bridge_recovery_target"], node
    )
    node._bridge_reentry_path_allowed = MethodType(
        scope["_bridge_reentry_path_allowed"], node
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        scope["_reset_geofence_auto_recovery_budget"], node
    )
    scope["Bool"] = SimpleNamespace
    node._cancel_geofence_planner_state = Mock()
    node._begin_geofence_recovery = MethodType(scope["_begin_geofence_recovery"], node)
    node._begin_geofence_recovery(auto_trigger=True)
    return node, scope["_service_geofence_recovery"]


def test_true_outside_recovery_uses_segment_projection_target(navigator):
    node, service = navigator
    node.stanley_path_start = (0.0, 0.0)
    node.waypoints = [(0.0, 2.0, 0.0)]
    node.current_gps = (0.1, 2.1)
    node.imu_yaw = 10.0

    service(node, 10.0)

    recovery = node.geofence_recovery
    assert recovery["segment_recovery"] is True
    assert recovery["confirm_clearance"] == pytest.approx(0.05)
    assert recovery["target"] == pytest.approx((0.0, 1.55), abs=1e-6)
    assert recovery["phase"] in ("TURN", "SETTLE")
    assert node.trip_geofence_stop.call_count == 0


def test_recovery_drives_backward_with_smaller_rotation_and_disables_brush(navigator):
    node, service = navigator
    service(node, 10.0)
    assert node.geofence_recovery["direction"] == "BACKWARD"
    assert node.brush_active is False
    assert node.geofence_latched
    node.current_gps = (0.1, 4.7)
    service(node, 10.1)
    # 目标距离0.1m低于LOW_DISTANCE；对称安装倒车为左右轮反向。
    assert node._publish_motor_speed.call_args.args == pytest.approx(
        (LINEAR_SPEED_BASE * 0.3, -LINEAR_SPEED_BASE * 0.3)
    )


def test_recovery_drive_scales_speed_within_one_meter_limit(navigator):
    node, service = navigator
    service.__globals__["nearest_recovery_target"] = lambda *_: (0.9, 5.0)
    service(node, 10.0)
    assert node.geofence_recovery["phase"] in ("TURN", "SETTLE")

    node.imu_yaw = 90.0
    node.geofence_recovery["phase"] = "DRIVE"
    service(node, 10.0)

    speed_scale = 0.8 / 1.5 * 0.7
    assert node._publish_motor_speed.call_args.args == pytest.approx(
        (-LINEAR_SPEED_BASE * speed_scale, LINEAR_SPEED_BASE * speed_scale)
    )


def test_recovery_drive_ignores_pending_auto_heading_gate(navigator):
    node, service = navigator
    node._auto_heading_gate_pending = True

    service(node, 10.0)
    assert node.geofence_recovery["direction"] == "BACKWARD"
    node.current_gps = (0.1, 4.7)
    service(node, 10.1)

    assert node._publish_motor_speed.call_args.args == pytest.approx(
        (LINEAR_SPEED_BASE * 0.3, -LINEAR_SPEED_BASE * 0.3)
    )


def test_confirm_does_not_complete_in_place_when_motion_required(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = True
    node._boundary_chassis_stopped.return_value = True
    node._geofence_recovery_resume_path_safe = lambda *_: True
    node.geofence_recovery.update({
        "require_motion": True,
        "entered_drive": False,
        "motion_confirmed": False,
    })

    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)

    assert node.geofence_latched is True
    assert node.nav_context["nav_state"] == "GEOFENCE_RECOVERY"
    node.geofence_recovery_complete_pub.publish.assert_not_called()


def test_recovery_completes_with_rtk_motion_only(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = True
    node._boundary_chassis_stopped.return_value = True
    node._geofence_recovery_resume_path_safe = lambda *_: True
    node.geofence_recovery.update({
        "require_motion": True,
        "entered_drive": True,
        "motion_confirmed": False,
        "drive_start_point": (0.1, 4.8),
        "phase": "DRIVE",
        "origin": (0.1, 5.0),
        "heading": node.imu_yaw,
        "direction": "FORWARD",
        "target": (0.1, 5.0),
    })

    # 仅 RTK 位移达到 0.20m 即确认，不再要求里程计。
    service(node, 10.0)
    assert node.geofence_recovery["motion_confirmed"] is True
    assert node.geofence_latched is True

    node.last_wtrtk_time = 10.6
    node.last_io_time = 10.6
    node._position_trusted_time = 10.6
    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.6)

    assert node.geofence_latched is False
    node.geofence_recovery_complete_pub.publish.assert_called_once()


def test_recovery_stops_at_target_even_past_distance_limit(navigator):
    node, service = navigator
    node._boundary_chassis_stopped.return_value = True
    node.check_geofence_position.return_value = False
    node.geofence_recovery.update({
        "phase": "DRIVE",
        "entered_drive": True,
        "motion_confirmed": True,
        "drive_start_point": (0.1, 3.9),
        "origin": (0.1, 3.9),
        "heading": node.imu_yaw,
        "direction": "FORWARD",
        "target": (0.1, 5.05),
    })

    # 起点直线已超过 1m，但距目标仅 0.05m，应停车确认而不是判超限。
    service(node, 10.0)
    node.trip_geofence_stop.assert_not_called()
    node.publish_stop_speed.assert_called()
    node._publish_motor_speed.assert_not_called()


def test_recovery_turn_uses_slip_adjustment_speed(navigator):
    node, service = navigator
    node.geofence_recovery["phase"] = "TURN"
    node.geofence_recovery["origin"] = (0.1, 5.0)
    node.geofence_recovery["heading"] = node.imu_yaw + 30.0
    node._boundary_blocks_motion.return_value = False

    service(node, 10.0)
    node.gps_update_sequence = 2
    service(node, 10.0)

    assert node._publish_motor_speed.call_args.args == (
        -6.684508, -6.684508
    )


def test_three_new_inside_samples_and_stopped_feedback_required(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = True
    node._boundary_chassis_stopped.return_value = False
    for sequence in (2, 2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)
    assert node.geofence_latched
    node._boundary_chassis_stopped.return_value = True
    service(node, 10.0)
    assert not node.geofence_latched
    assert node.nav_context["nav_state"] == "INITIAL_MOVE"


def test_recovery_completion_clears_heading_timer_and_sets_bridge_guard(navigator):
    node, service = navigator
    node.get_cleaning_area_for_waypoint = (
        lambda: "bridge-2-16-128-129-end"
    )
    node._geofence_recovery_resume_path_safe = lambda *_: True
    node.current_waypoint_idx = 6
    node.heading_abnormal_start_time = 1.0
    node.heading_timed_out = True
    node.nav_context["angle_abnormal_count"] = 5
    node.check_geofence_position.return_value = True
    node._boundary_chassis_stopped.return_value = True
    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)

    assert node.geofence_latched is False
    assert node.heading_abnormal_start_time is None
    assert node.heading_timed_out is False
    assert node.nav_context["angle_abnormal_count"] == 0
    assert node.nav_context["bridge_recovery_heading_guard"] is True


def test_recovery_completion_clears_stale_waypoint_recovery_context(navigator):
    node, service = navigator
    node._geofence_recovery_resume_path_safe = lambda *_: True
    node.check_geofence_position.return_value = True
    node._boundary_chassis_stopped.return_value = True
    node.nav_context.update({
        "waypoint_recovery_pending": False,
        "waypoint_recovery_active": True,
        "waypoint_recovery_aligned": True,
        "waypoint_recovery_direction": -1,
        "waypoint_recovery_intermediate": (1.0, 2.0),
        "force_bearing_mode": True,
        "force_bearing_target": 90.0,
        "force_bearing_recalib_count": 2,
        "force_bearing_min_distance": 0.4,
        "distance_increase_count": 3,
        "geofence_recovery_path": [(1.0, 2.0)],
        "geofence_recovery_path_index": 1,
    })
    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)

    assert node.geofence_latched is False
    assert node.nav_context["waypoint_recovery_pending"] is True
    assert node.nav_context["waypoint_recovery_active"] is False
    assert node.nav_context["waypoint_recovery_aligned"] is False
    assert node.nav_context["waypoint_recovery_direction"] is None
    assert node.nav_context["waypoint_recovery_intermediate"] is None
    assert node.nav_context["force_bearing_mode"] is False
    assert node.nav_context["force_bearing_target"] is None
    assert node.nav_context["force_bearing_recalib_count"] == 0
    assert node.nav_context["distance_increase_count"] == 0
    assert node.nav_context["geofence_recovery_path"] is None
    assert node.nav_context["geofence_recovery_path_index"] == 0


def test_recovery_completion_does_not_require_forward_progress(navigator):
    node, service = navigator
    node._geofence_recovery_resume_path_safe = lambda *_: True
    node.check_geofence_position.return_value = True
    node._boundary_chassis_stopped.return_value = True
    node.nav_context["geofence_auto_recovery_attempts"] = 2

    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)

    assert node.geofence_latched is False
    assert node.nav_context["geofence_auto_recovery_attempts"] == 2
    assert node.nav_context["geofence_auto_recovery_progress_origin"] is not None


def test_stale_localization_during_movement_locks_again(navigator):
    node, service = navigator
    service(node, 10.0)
    node.geofence_recovery["phase"] = "DRIVE"
    service(node, 10.6)
    node.trip_geofence_stop.assert_not_called()
    service(node, 15.7)
    node.trip_geofence_stop.assert_not_called()
    service(node, 101.0)
    node.trip_geofence_stop.assert_called_with("recovery_timeout")


def test_boundary_trigger_during_recovery_locks_again(navigator):
    node, service = navigator
    service(node, 10.0)
    node._boundary_motion_inhibited.return_value = True
    service(node, 10.1)
    node.trip_geofence_stop.assert_called_with("recovery_motion_inhibited")


def test_recovery_waits_for_stop_before_turning(navigator):
    node, service = navigator
    node._boundary_chassis_stopped.return_value = False
    service(node, 10.0)
    node._publish_motor_speed.assert_not_called()
    assert node.geofence_recovery["phase"] == "WAIT"


def test_recovery_waits_for_fresh_io(navigator):
    node, service = navigator
    node.last_io_time = 9.0
    service(node, 10.0)
    node._publish_motor_speed.assert_not_called()
    assert node.geofence_recovery["phase"] == "WAIT"


def test_target_for_large_polygon_is_near_edge():
    fence = {"areas": [{"boundary_utm": [[0, 0], [100, 0], [100, 100], [0, 100]]}], "bridges": []}
    target = nearest_recovery_target((-0.5, 50), fence)
    assert point_allowed_by_payload(target, fence)
    assert math.dist(target, (-0.5, 50)) < 1.0


def test_recovery_target_can_be_in_common_entry_area():
    fence = {
        "areas": [{"boundary_utm": [[0, 0], [10, 0], [10, 10], [0, 10]]}],
        "bridges": [],
    }
    target = nearest_recovery_target((-0.5, 5), fence)
    assert target is not None
    assert point_allowed_by_payload(target, fence)


def test_recovery_uses_deeper_target_clearance_than_path_clearance(navigator):
    node, service = navigator
    node.geofence_recovery_clearance_m = 0.15
    node.geofence_recovery_target_clearance_m = 0.50
    node.gps_update_sequence = 2
    captured = {}

    def capture_target(point, payload, clearance_m):
        captured["clearance_m"] = clearance_m
        return (5.0, 0.6)

    service.__globals__["nearest_recovery_target"] = capture_target
    service(node, 10.0)

    assert captured["clearance_m"] == pytest.approx(0.50 + 0.15)


def test_recovery_does_not_clear_latch_when_resume_path_is_unsafe(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = True
    node.gps_update_sequence = 2
    service.__globals__["segment_allowed_by_payload"] = lambda *_: False

    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)

    node.trip_geofence_stop.assert_called_once_with(
        "recovery_resume_path_not_safe"
    )
    assert node.geofence_latched


def test_recovery_target_clearance_deepens_after_another_auto_attempt(navigator):
    node, service = navigator
    node.geofence_recovery_clearance_m = 0.15
    node.nav_context["geofence_auto_recovery_attempts"] = 1

    clearance = service.__globals__["_geofence_recovery_target_clearance"](node)

    assert clearance == pytest.approx(0.65)


def test_resume_path_check_includes_common_entry_area(navigator):
    node, service = navigator
    node.geofence_payload = {"areas": [{"boundary_utm": [[0, 0], [1, 0], [1, 1]]}]}
    node.geofence_entry_payload = {
        "areas": [{"boundary_utm": [[2, 2], [3, 2], [3, 3]]}]
    }
    node.geofence_entry_pending = True
    node.waypoints = [(2.6, 2.2, 0.0)]
    captured = {}

    def capture(start, end, payload):
        captured["payload"] = payload
        return True

    service.__globals__["segment_allowed_by_payload"] = capture

    assert node._geofence_recovery_resume_path_safe((0.0, 0.0)) is True
    assert captured["payload"]["areas"] == [
        *node.geofence_payload["areas"],
        *node.geofence_entry_payload["areas"],
    ]


def test_resume_path_check_skips_entry_area_after_first_waypoint(navigator):
    node, service = navigator
    node.geofence_payload = {"areas": [{"boundary_utm": [[0, 0], [1, 0], [1, 1]]}]}
    node.geofence_entry_payload = {
        "areas": [{"boundary_utm": [[2, 2], [3, 2], [3, 3]]}]
    }
    node.geofence_entry_pending = False
    node.waypoints = [(0.6, 0.3, 0.0)]
    captured = {}

    def capture(start, end, payload):
        captured["payload"] = payload
        return True

    service.__globals__["segment_allowed_by_payload"] = capture

    assert node._geofence_recovery_resume_path_safe((0.0, 0.0)) is True
    assert captured["payload"]["areas"] == node.geofence_payload["areas"]


def test_recovery_confirms_inside_narrow_bridge_corridor(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = True
    node.geofence_payload = {
        "areas": [],
        "bridges": [{
            "centerline_utm": [[0, 0], [0, 10]],
            "expansion_radius_m": 0.3,
        }],
        "expansion_radius_m": 0.6,
        "bridge_expansion_radius_m": 0.3,
    }
    node.current_gps = (0.1, 5.0)
    node.waypoints = [(0.1, 2.0, 0.0)]

    for sequence in (2, 3, 4):
        node.gps_update_sequence = sequence
        service(node, 10.0)

    assert node.geofence_latched is False
    assert node.nav_context["nav_state"] == "INITIAL_MOVE"


def test_resume_path_uses_full_coverage_inside_bridge(navigator):
    node, service = navigator
    node.geofence_payload = {
        "areas": [],
        "bridges": [{
            "centerline_utm": [[0, 0], [0, 10]],
            "expansion_radius_m": 0.3,
        }],
        "expansion_radius_m": 0.6,
        "bridge_expansion_radius_m": 0.3,
    }
    node.waypoints = [(0.1, 2.0, 0.0)]
    full_coverage = Mock(
        side_effect=lambda start, end, payload: start == (0.1, 5.0)
    )
    service.__globals__["segment_allowed_by_payload"] = full_coverage

    assert node._geofence_recovery_resume_path_safe((0.1, 5.0)) is True
    full_coverage.assert_called_once()
    assert node._geofence_recovery_resume_path_safe((5.0, 5.0)) is False


def test_bridge_limited_lateral_recovery_reduces_compensation(navigator):
    node, service = navigator
    node.geofence_payload = {"areas": [], "bridges": []}
    node.calculate_bearing = lambda *_: 0.0
    node.normalize_angle = lambda value: (value + 180.0) % 360.0 - 180.0
    node.nav_context["post_calib_lateral_recovery_lateral_error"] = 0.2
    node.nav_context["post_calib_lateral_recovery_correction_deg"] = -10.0
    checker = Mock(side_effect=[False, False, True])
    service.__globals__["segment_allowed_with_clearance"] = checker

    bearing, correction, lookahead = (
        node._select_bridge_limited_lateral_recovery(
            0.0, 0.0, 0.0, 1.0, "FORWARD"
        )
    )

    assert bearing == pytest.approx(-2.5)
    assert correction == pytest.approx(-2.5)
    assert lookahead == pytest.approx(0.5)
    assert checker.call_count == 3


def test_post_calib_lateral_recovery_continues_when_limited_is_safe(navigator):
    node, _ = navigator
    node._select_bridge_limited_lateral_recovery = Mock(
        return_value=(-90.0, -3.0, 0.5)
    )

    decision = node._resolve_post_calib_lateral_recovery(
        0.0, 0.0, 0.0, 1.0, "FORWARD"
    )

    assert decision == ("continue", -90.0, -3.0, 0.5)


def test_post_calib_lateral_recovery_pauses_when_unsafe(navigator):
    node, _ = navigator
    node._select_bridge_limited_lateral_recovery = Mock(return_value=None)

    decision = node._resolve_post_calib_lateral_recovery(
        0.0, 0.0, 0.0, 1.0, "FORWARD"
    )

    assert decision == ("pause", None, None, None)


def test_bridge_reentry_target_stays_near_corridor(navigator):
    node, _ = navigator
    payload = {
        "areas": [],
        "bridges": [{
            "centerline_utm": [[0, 0], [0, 10]],
            "expansion_radius_m": 0.3,
        }],
        "expansion_radius_m": 0.6,
        "bridge_expansion_radius_m": 0.3,
    }

    result = node._nearest_bridge_recovery_target((0.4, 5.0), payload, 1.5)

    assert result is not None
    target, bridge = result
    assert target == pytest.approx((0.0, 5.0))
    assert node._bridge_reentry_path_allowed(
        (0.4, 5.0), target, bridge, payload
    ) is True
    assert node._nearest_bridge_recovery_target((2.0, 5.0), payload, 1.5) is None


def test_recovery_uses_bridge_reentry_when_outside_corridor(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = False
    node.geofence_payload = {
        "areas": [],
        "bridges": [{
            "centerline_utm": [[0, 0], [0, 10]],
            "expansion_radius_m": 0.3,
        }],
        "expansion_radius_m": 0.6,
        "bridge_expansion_radius_m": 0.3,
    }
    node.current_gps = (0.4, 5.0)
    node.gps_update_sequence = 2

    service(node, 10.0)

    node.trip_geofence_stop.assert_not_called()
    assert node.geofence_recovery["phase"] in ("TURN", "SETTLE")
    assert node.nav_context["nav_state"] == "GEOFENCE_RECOVERY"


def test_recovery_does_not_confirm_on_bridge_edge(navigator):
    node, service = navigator
    node.check_geofence_position.return_value = True
    node.geofence_payload = {
        "areas": [],
        "bridges": [{
            "centerline_utm": [[0, 0], [0, 10]],
            "expansion_radius_m": 0.3,
        }],
        "expansion_radius_m": 0.6,
        "bridge_expansion_radius_m": 0.3,
    }
    node.current_gps = (0.29, 5.0)
    node.gps_update_sequence = 2

    service(node, 10.0)

    assert node.geofence_latched is True
    node.trip_geofence_stop.assert_not_called()
    assert node.geofence_recovery["phase"] in ("TURN", "SETTLE")
    assert node.nav_context["nav_state"] == "GEOFENCE_RECOVERY"


def test_transient_data_loss_waits_before_aborting(navigator):
    node, service = navigator
    node.geofence_recovery.update({
        "phase": "DRIVE",
        "origin": (0.1, 5.0),
        "heading": node.imu_yaw,
        "direction": "FORWARD",
        "target": (0.1, 5.0),
    })
    node.last_wtrtk_time = 9.0

    service(node, 10.0)
    assert node.geofence_recovery["data_lost_since"] == 10.0
    node.trip_geofence_stop.assert_not_called()

    service(node, 15.1)
    node.trip_geofence_stop.assert_not_called()

    service(node, 101.0)
    node.trip_geofence_stop.assert_called_once_with("recovery_timeout")
    assert node.nav_context["geofence_auto_recovery_terminal"] is True


def test_data_wait_counts_toward_total_deadline(navigator):
    node, service = navigator
    node.geofence_recovery.update({
        "phase": "DRIVE",
        "origin": (0.1, 5.0),
        "heading": node.imu_yaw,
        "direction": "FORWARD",
        "target": (0.1, 5.0),
    })
    node.last_wtrtk_time = 9.0

    service(node, 10.0)
    assert node.geofence_recovery["data_lost_since"] == 10.0
    node.trip_geofence_stop.assert_not_called()

    node.last_wtrtk_time = 50.0
    node.last_io_time = 50.0
    node._position_trusted_time = 50.0
    service(node, 50.0)
    assert node.nav_context["geofence_auto_recovery_started"] == 10.0
    assert node.geofence_recovery["data_lost_since"] is None
    node.trip_geofence_stop.assert_not_called()

    service(node, 100.0)
    node.trip_geofence_stop.assert_called_once_with("recovery_timeout")


def test_unrecoverable_recovery_target_aborts_terminal(navigator):
    node, service = navigator
    service.__globals__["nearest_recovery_target"] = lambda *_: None
    node._nearest_bridge_recovery_target = lambda *_: None
    node._boundary_chassis_stopped.return_value = True

    service(node, 10.0)

    node.trip_geofence_stop.assert_called_once_with(
        "recovery_target_unavailable_or_too_far"
    )
    assert node.nav_context["geofence_auto_recovery_terminal"] is True


def test_recovery_distance_exceeded_aborts_terminal(navigator):
    node, service = navigator
    node.geofence_recovery.update({
        "phase": "DRIVE",
        "origin": (0.1, 5.0),
        "heading": node.imu_yaw,
        "direction": "FORWARD",
        "target": (0.1, 5.0),
    })
    node.current_gps = (0.1, 7.5)

    service(node, 10.0)

    node.trip_geofence_stop.assert_called_once_with("recovery_distance_exceeded")
    assert node.nav_context["geofence_auto_recovery_terminal"] is True


def test_bridge_recovery_large_turn_enters_turn_phase(navigator):
    node, service = navigator
    service.__globals__["nearest_recovery_target"] = lambda *_: (0.1, 5.9)
    node._is_bridge_area_name = lambda area: str(area).startswith("bridge")
    node.get_cleaning_area_for_waypoint = lambda: "bridge-test"
    node._boundary_chassis_stopped.return_value = True

    service(node, 10.0)

    node.trip_geofence_stop.assert_not_called()
    assert node.geofence_recovery["phase"] in ("TURN", "SETTLE")
    assert node.nav_context.get("geofence_auto_recovery_terminal") is not True


def test_bridge_recovery_large_turn_completes_in_45_degree_segments(navigator):
    node, service = navigator
    service.__globals__["nearest_recovery_target"] = lambda *_: (0.1, 5.9)

    service(node, 10.0)

    recovery = node.geofence_recovery
    assert recovery["heading"] == pytest.approx(45.0)
    assert recovery["turn_final_heading"] == pytest.approx(0.0)
    assert recovery["phase"] == "TURN"

    # 第一段到位后先停车，只推进到下一段，不在一次动作里转完 90°。
    node.imu_yaw = 45.0
    service(node, 10.0)
    assert recovery["heading"] == pytest.approx(0.0)
    assert recovery["phase"] == "TURN_SETTLE"
    node.publish_stop_speed.assert_called()

    service(node, 10.0)
    assert recovery["phase"] == "TURN"

    node.imu_yaw = 0.0
    service(node, 10.0)
    assert recovery["phase"] == "SETTLE"

    service(node, 10.0)
    assert recovery["phase"] == "DRIVE"
    assert node.trip_geofence_stop.call_count == 0


def test_turn_blocked_retries_inside_same_recovery(navigator):
    node, service = navigator
    service.__globals__["nearest_recovery_target"] = lambda *_: (0.1, 5.9)
    node._point_in_bridge_corridor = lambda *args: False
    node._is_bridge_area_name = lambda area: False
    node._boundary_chassis_stopped.return_value = True
    node._boundary_blocks_motion.return_value = True

    service(node, 10.0)
    node.trip_geofence_stop.assert_not_called()
    assert node.geofence_recovery["retry_after"] == 13.0
    for now, count in [(11, 1), (13, 2), (13.1, 2), (16.2, 3), (16.3, 3)]:
        node.last_wtrtk_time = node.last_io_time = node._position_trusted_time = now
        service(node, now)
        assert node.nav_context["geofence_auto_recovery_attempts"] == count
        assert node.nav_context["geofence_auto_recovery_started"] == 10.0
    assert node.nav_context["geofence_auto_recovery_terminal"]
    node.trip_geofence_stop.assert_called_once()
    assert all(c.args == ("GEOFENCE_RECOVERY",)
               for c in node.publish_nav_state.call_args_list)


def test_reverse_reentry_past_target_plane_aborts_before_next_command(navigator):
    node, service = navigator
    node.geofence_recovery.update(
        phase="DRIVE", entered_drive=True, motion_confirmed=True,
        origin=(0.1, 4.5), target=(0.1, 4.8), direction="BACKWARD",
        heading=node.imu_yaw,
    )
    service(node, 10.0)
    node.trip_geofence_stop.assert_called_once_with("recovery_target_passed")
    node._publish_motor_speed.assert_not_called()


def test_side_slip_does_not_confirm_forward_progress(navigator):
    node, service = navigator
    node.geofence_recovery.update(
        phase="DRIVE", entered_drive=True, motion_confirmed=False, require_motion=True,
        origin=(0.4, 5.0), drive_start_point=(0.4, 5.0), target=(0.4, 5.5),
        direction="BACKWARD", heading=node.imu_yaw,
    )
    node.gps_update_sequence += 1
    node.check_geofence_position.return_value = True
    service(node, 10.0)
    assert not node.geofence_recovery["motion_confirmed"]
    assert node.geofence_recovery["inside_count"] == 0


def test_feedback_wait_has_no_motion_and_uses_one_shared_budget(navigator):
    node, service = navigator
    node._boundary_chassis_stopped.return_value = False
    for now in (10.0, 15.0, 20.0, 22.9, 23.0):
        node.last_wtrtk_time = node.last_io_time = node._position_trusted_time = now
        service(node, now)
        assert node.nav_context["nav_state"] == "GEOFENCE_RECOVERY"
        assert node.nav_context["geofence_auto_recovery_attempts"] == (2 if now == 23 else 1)
        assert not node._publish_geofence_recovery_active.call_args.args[0]
    node._publish_motor_speed.assert_not_called()
    node.trip_geofence_stop.assert_not_called()
    service(node, 100.0)
    node.trip_geofence_stop.assert_called_once_with("recovery_timeout")
