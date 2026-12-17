"""用真实导航生成器复现日志中的纠偏误停和首点切换残留。"""

import ast
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Dict, Generator, List, Optional, Tuple
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from rtk_nav.navigation_position_safety import ArrivalConfirmation, PositionJumpGuard
from rtk_nav.geofence_geometry import (
    point_allowed_by_payload,
    point_allowed_with_clearance,
    segment_allowed_by_payload,
    segment_allowed_with_clearance,
    segment_coverage_entry,
    segment_recovery_candidates,
    utm_to_latlon,
)


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _load_navigation():
    """只隔离 ROS 接口，执行源码中的控制方法与生成器。"""
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    method_names = {
        "normalize_angle", "get_path_heading", "get_adaptive_stanley_k",
        "stanley_steering_control", "_stanley_lateral_angle",
        "_tracking_heading_guard_error", "_reset_waypoint_tracking",
        "_record_force_bearing_progress", "_force_bearing_diverging",
        "_record_waypoint_overshoot",
        "_waypoint_initial_recovery_needed",
        "_speed_for_lateral_error_growth",
        "_should_recover_slip_by_target_bearing",
        "_start_slope_heading_recovery",
        "_is_bridge_area_name", "_is_bridge_entry_waypoint",
        "_bridge_arrival_tolerance",
        "_prefer_bridge_arrival_over_force_bearing",
        "_target_bearing_for_alignment",
        "_select_bridge_drive_direction", "_is_bridge_approach_waypoint",
        "_get_bridge_approach_bearing", "_get_waypoint_calibration_heading",
        "_get_effective_path_heading", "_ensure_bridge_entry_direction",
        "_resolve_waypoint_control_heading",
        "_reset_heading_abnormal_tracking", "start_heading_recalibration",
        "multi_waypoint_nav_generator",
        "move_to_first_waypoint",
        "_confirm_waypoint_arrival", "_get_resume_path_direction",
        "_get_resume_calibration_heading", "_calibrate_with_boundary_retreat",
        "_pause_waypoint_calibration",
        "_use_calibration_position_correction",
        "_get_calib_slip_prebias_waypoint",
        "_clear_post_calib_bearing_hold",
        "_clear_post_calib_lateral_recovery",
        "_post_calib_recovery_heartbeat_text",
        "_log_post_calib_recovery_truncated",
        "_activate_post_calib_bearing_hold",
        "_update_post_calib_bearing_hold",
        "_fail_post_calib_lateral_recovery",
        "_find_geofence_recovery_path",
        "_current_segment_recovery_bounds",
        "_segment_recovery_clearance_levels",
        "_point_clearance_level",
        "_outside_retreat_leg_allowed",
        "_segment_recovery_analysis",
        "_segment_recovery_plan",
        "_select_waypoint_recovery_leg",
        "_recovery_leg_speed",
        "_motion_resume_gate",
        "_rebuild_manual_recovery_segment",
        "_clear_edge_turn_brush_reverse_hold",
        "_classify_post_calib_lateral_recovery",
        "_get_motion_direction_from_speed",
        "_publish_motor_speed",
        "_start_waypoint_low_clearance_recovery",
        "_waypoint_low_clearance_recovery_allowed",
        "_start_auto_heading_gate_path_alignment",
        "_body_heading_for_drive_direction",
        "_post_calib_lateral_recovery_trigger_for_current_area",
        "_recovery_motion_allowed",
        "_post_calib_trigger_confirmed",
        "_post_calib_lateral_recovery_effective_trigger",
        "_projection_recovery_threshold",
        "map_stanley_wheel_speeds",
        "_pause_waypoint_recovery_turn_blocked",
        "_reset_waypoint_recovery_leg_policy",
        "_release_waypoint_recovery_brush_hold",
        "calculate_bearing",
        "_nearest_bridge_recovery_target",
        "_geofence_recovery_safety_payload",
        "_bridge_only_payload",
        "_waypoint_recovery_segment_allowed",
        "_point_in_bridge_corridor",
        "_direct_geofence_recovery_plan",
        "_service_geofence_recovery_plan",
        "_service_post_calib_lateral_recovery",
        "calculate_lateral_error",
        "calculate_bearing",
    }
    node_class = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                      and n.name == "RTKNavControlNode")
    body = [n for n in tree.body if isinstance(n, ast.Assign)]
    body += [n for n in tree.body if isinstance(n, ast.AnnAssign)]
    body += [n for n in tree.body if isinstance(n, ast.ClassDef)
             and n.name in {"NavState", "ControlMode", "CalibOrigin"}]
    body += [n for n in tree.body if isinstance(n, ast.FunctionDef)
             and n.name in {"combine_rtk_correction",
                            "combine_stanley_and_visual_correction",
                            "select_geofence_recovery_heading",
                            "select_initial_approach_heading",
                            "apply_drive_direction",
                            "offset_latlon_by_heading",
                            "calculate_uncommanded_heading_error"}]
    body.append(ast.ClassDef(
        name="Navigation", bases=[], keywords=[], decorator_list=[],
        body=[n for n in node_class.body if isinstance(n, ast.FunctionDef)
              and n.name in method_names],
    ))
    namespace = {
        "math": math, "time": SimpleNamespace(monotonic=lambda: 10.0),
        "segment_allowed_by_payload": segment_allowed_by_payload,
        "point_allowed_by_payload": point_allowed_by_payload,
        "point_allowed_with_clearance": point_allowed_with_clearance,
        "segment_allowed_with_clearance": segment_allowed_with_clearance,
        "segment_coverage_entry": segment_coverage_entry,
        "segment_recovery_candidates": segment_recovery_candidates,
        "utm_to_latlon": utm_to_latlon,
        "rclpy": SimpleNamespace(ok=lambda: True),
        "CalibrationResult": SimpleNamespace(QUALITY_LOSS=object()),
        "Dict": Dict, "Generator": Generator, "List": List,
        "Optional": Optional, "Tuple": Tuple,
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


def _calibrate():
    yield (3.0, 3.0)
    yield (0.0, 0.0)
    return True


def _finished_initial_move():
    if False:
        yield
    return True


def _completed_calibration():
    if False:
        yield
    return True


def _failed_calibration():
    yield (0.0, 0.0)
    return False


def _make_node():
    ns = _load_navigation()
    node = ns["Navigation"]()
    node.waypoints = [
        (120.06973751, 30.32021544, 351.80),
        (120.06972614, 30.32028353, 261.72),
        (120.06972100, 30.32028289, 171.80),
    ]
    node.current_waypoint_idx = 1
    node.current_gps = node.waypoints[0][:2]
    node.imu_yaw = 9.3
    node.imu_calibration_offset = 0.0
    node.nav_running = True
    node._arrival_confirmation = ArrivalConfirmation()
    node._position_guard = PositionJumpGuard()
    node._position_sample_trusted = True
    node.gps_update_sequence = 1
    node.current_control_mode = ns["ControlMode"].AUTO_CLEANING
    node.enable_geofence = False
    node.geofence_entry_pending = False
    node.geofence_entry_payload = None
    node.geofence_recovery_clearance_m = 0.15
    node.enable_calib_position_correction = False
    node.raw_ins_heading = 0.0
    node.rtk_install_offset = 0.0
    node.last_orientation_status = 4
    node.last_gps_status = 4
    node.enable_post_calib_bearing_hold = True
    node.geofence_recovery_active = False
    node.calib_segment_turn_deg = 45.0
    node.force_bearing_recovery_alignment_deg = 8.0
    node.brush_active = False
    node.boundary_correct_locked = False
    node.blocked_directions = set()
    node.heading_abnormal_start_time = None
    node.heading_timed_out = False
    node.last_waypoint_cache = node.waypoints[0]
    node.cross_file_last_waypoint = None
    node.stanley_path_start = node.waypoints[0][:2]
    node.stanley_path_direction = -6.8
    node.stanley_k_path = 0.45
    node.stanley_k_near_target = 0.42
    node.rtk_max_correction = ns["RTK_MAX_CORRECTION_SPEED"]
    node.visual_max_correction = 1.5
    node.rtk_correction_ratio = node.visual_correction_ratio = 1.0
    node.visual_sample_heading_error_deg = 0.0
    node._last_visual_heading_correction = 0.0
    node._last_visual_lateral_correction = 0.0
    node._last_stanley_log_time = 0.0
    node.gps_update_sequence = 1
    node.nav_context = {
        "nav_state": ns["NavState"].WAYPOINT_MOVE,
        "target_waypoint": node.waypoints[1],
        "last_distance": 0.0, "last_target_heading": 0.0,
        "angle_abnormal_count": 0, "waypoint_recalib_count": 0,
        "force_bearing_mode": False, "force_bearing_target": None,
        "force_bearing_min_distance": float("inf"),
        "force_bearing_progress_distance": float("inf"),
        "force_bearing_recalib_count": 0, "distance_increase_count": 0,
        "post_calib_bearing_hold_pending": False,
        "post_calib_bearing_hold_active": False,
        "post_calib_bearing_hold_start_time": None,
        "post_calib_bearing_hold_start_distance": None,
        "post_calib_bearing_hold_target": None,
        "post_calib_lateral_recovery_active": False,
        "post_calib_lateral_recovery_start_time": None,
        "post_calib_lateral_recovery_start_distance": None,
        "calib_target_heading": None,
        "calib_resume_target_heading": None,
        "calibration_active": False,
        "calib_origin": None,
        "retreat_enabled": False,
        "retreat_active": False,
    }
    node.get_logger = Mock(return_value=Mock())
    node.check_control_mode = Mock(return_value=True)
    node.publish_nav_state = Mock()
    node.publish_stop_speed = Mock()
    node.set_rtk_error_bits = Mock()
    node.check_and_control_brush = Mock()
    node._reset_boundary_cycle_tracking = Mock()
    node._clear_retreat_context = Mock()
    node._persist_progress = Mock()
    node._is_ultrasonic_suppression_allowed = Mock(return_value=False)
    node._is_calibration_boundary_active = Mock(return_value=False)
    # 本文件聚焦既有 Stanley/航向恢复行为，途中打滑专项由独立测试覆盖。
    node._should_start_waypoint_slip_recovery = Mock(return_value=False)
    node._update_traction_watchdog = Mock(return_value=False)
    node._publish_motor_speed = Mock()
    node._evaluate_edge_turn_brush_off = Mock(return_value=False)
    node._apply_travel_boundary = lambda left, right: (left, right)
    node.get_boundary_correct_speed = Mock(return_value=(0.0, 0.0))
    node.get_target_waypoint = lambda idx: node.waypoints[idx]
    node.get_cleaning_area_for_waypoint = lambda: (
        getattr(node, "waypoint_areas", ["", "", ""])[node.current_waypoint_idx]
    )
    node.calc_distance_to_waypoint = Mock(return_value=7.0)
    node.calculate_lateral_error = Mock(return_value=-0.273)
    node.calculate_path_bearing = Mock(return_value=-6.8)
    node.calculate_bearing = Mock(return_value=-6.8)
    node._get_projection_ratio = Mock(return_value=0.2)
    node.latlon_to_utm = lambda lat, lon: (lon * 100000, lat * 100000)
    node._boundary_chassis_stopped = Mock(return_value=True)
    node.get_visual_steering_correction = Mock(return_value=0.0)
    node.calibrate_heading_at_waypoint = Mock(
        side_effect=lambda *args, **kwargs: _calibrate()
    )
    node._calibrate_with_boundary_retreat = Mock(side_effect=lambda *_: _calibrate())
    node.move_to_first_waypoint = _finished_initial_move
    return node, ns


def test_logged_stanley_recovery_is_not_interrupted_after_five_frames():
    node, ns = _make_node()
    generator = node.multi_waypoint_nav_generator()

    outputs = [next(generator) for _ in range(5)]

    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert node.nav_context["waypoint_recalib_count"] == 0
    assert all(left < 0 < right for left, right in outputs)
    node.calibrate_heading_at_waypoint.assert_not_called()


def test_uncommanded_turn_still_stops_and_requests_recalibration():
    node, ns = _make_node()
    node.imu_yaw = -30.0  # 向横向修正所需方向的反侧偏离。
    generator = node.multi_waypoint_nav_generator()

    outputs = [next(generator) for _ in range(5)]

    assert outputs[-1] == (0.0, 0.0)
    assert node.nav_context["calibration_active"]
    assert node.nav_context["calib_target_heading"] == -6.8
    warnings = [c.args[0] for c in node.get_logger().warn.call_args_list]
    assert any("持续5帧" in message for message in warnings)
    assert all("持续0帧" not in message for message in warnings)


def test_initial_completion_does_not_compare_new_target_to_old_minimum():
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.imu_yaw = -6.8
    node.calculate_lateral_error.return_value = 0.0
    node.nav_context.update(
        nav_state=ns["NavState"].INITIAL_MOVE,
        force_bearing_mode=True, force_bearing_min_distance=0.04,
        distance_increase_count=9, force_bearing_recalib_count=3,
    )
    generator = node.multi_waypoint_nav_generator()

    left, right = next(generator)

    assert node.current_waypoint_idx == 1
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert not node.nav_context["force_bearing_mode"]
    assert node.nav_context["force_bearing_min_distance"] == float("inf")
    assert node.nav_context["distance_increase_count"] == 0
    assert node.nav_context["force_bearing_recalib_count"] == 0
    assert left < 0 < right


def test_force_bearing_progress_prevents_false_fourth_alignment_stop():
    node, ns = _make_node()
    node.imu_yaw = 0.0
    node.calculate_bearing.return_value = 30.0
    node.calc_distance_to_waypoint.return_value = 1.0
    node.nav_context.update(
        force_bearing_mode=True, force_bearing_progress_distance=1.5,
        force_bearing_recalib_count=3,
    )

    output = next(node.multi_waypoint_nav_generator())

    assert output == (3.0, 3.0)
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert node.nav_context["force_bearing_recalib_count"] == 1


def test_force_bearing_without_progress_retains_fourth_alignment_stop():
    node, ns = _make_node()
    node.imu_yaw = 0.0
    node.calculate_bearing.return_value = 30.0
    node.calc_distance_to_waypoint.return_value = 1.0
    node.nav_context.update(
        force_bearing_mode=True, force_bearing_progress_distance=1.0,
        force_bearing_recalib_count=3,
    )

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "force_bearing_limit_cycle"
    node.publish_stop_speed.assert_called()


def test_arrival_stops_before_requesting_the_planned_right_angle_heading():
    node, ns = _make_node()
    node.calc_distance_to_waypoint.return_value = 0.05
    generator = node.multi_waypoint_nav_generator()
    for sequence in (1, 2):
        node.gps_update_sequence = sequence
        assert next(generator) == (0.0, 0.0)
        assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE

    node.gps_update_sequence = 3
    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_CALIB
    assert node.nav_context["calib_target_heading"] == pytest.approx(-98.28)
    node.calibrate_heading_at_waypoint.assert_called_once_with(
        pytest.approx(-98.28), enable_position_correction=False
    )


def test_real_backtracking_still_triggers_divergence_protection():
    node, _ = _make_node()
    node.nav_context["force_bearing_min_distance"] = 1.0

    assert not any(node._force_bearing_diverging(1.6) for _ in range(9))
    assert node._force_bearing_diverging(1.6)


def test_overshoot_stops_on_first_trusted_sample_fifteen_cm_past_end():
    for length in (0.80, 14.40):
        node, _ = _make_node()
        node.latlon_to_utm = lambda lat, lon: (lon, lat)
        node.stanley_path_start = (0, 0)
        end = (length, 0)
        projection = 1 + 0.15 / length
        node.gps_update_sequence = 10
        assert not node._record_waypoint_overshoot(1 + 0.149 / length, 0.50, end)
        assert not node._record_waypoint_overshoot(projection, 0.50, end)
        node.gps_update_sequence += 1
        node._position_sample_trusted = False
        assert not node._record_waypoint_overshoot(projection, 0.50, end)
        node._position_sample_trusted = True
        assert node._record_waypoint_overshoot(projection, 0.50, end)
        node.gps_update_sequence += 1
        assert not node._record_waypoint_overshoot(projection, 0.07, end)


def test_short_segment_and_initial_overshoot_use_metric_geometry():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    assert node._waypoint_initial_recovery_needed((0, -0.84), (0, 0), (0, 0), 0.84)
    assert node._waypoint_initial_recovery_needed((0, 0.8), (0, 0), (0, 0.2), 0.6)
    assert not node._waypoint_initial_recovery_needed((0, 0.1), (0, 0), (0, 1), 0.9)
    assert not node._waypoint_initial_recovery_needed((0, 0.05), (0, 0), (0, 0), 0.05)


def test_overshoot_on_first_fix_after_skipping_endpoint():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.stanley_path_start = (0, 0)
    assert node._record_waypoint_overshoot(1.25, 0.20, (0.8, 0))


def test_lateral_error_before_endpoint_does_not_trigger_overshoot():
    node, _ = _make_node()
    assert not node._record_waypoint_overshoot(0.99, 0.8, (1, 0))


def test_waypoint_tracking_reset_clears_overshoot_and_recovery_state():
    node, _ = _make_node()
    node.nav_context.update(
        waypoint_min_distance=0.6,
        waypoint_distance_growth_count=2,
        waypoint_divergence_last_sequence=7,
        waypoint_recovery_active=True,
        waypoint_recovery_aligned=True,
        waypoint_recovery_direction=-1,
    )

    node._reset_waypoint_tracking()

    assert node.nav_context["waypoint_min_distance"] == float("inf")
    assert node.nav_context["waypoint_distance_growth_count"] == 0
    assert node.nav_context["waypoint_divergence_last_sequence"] is None
    assert not node.nav_context["waypoint_recovery_active"]
    assert not node.nav_context["waypoint_recovery_aligned"]
    assert node.nav_context["waypoint_recovery_direction"] is None


def test_overshoot_stops_then_enters_low_speed_straight_recovery():
    node, ns = _make_node()
    node.calc_distance_to_waypoint.return_value = 0.8
    node._confirm_waypoint_arrival = Mock(return_value=False)
    node._get_projection_ratio = Mock(return_value=1.1)
    node._record_waypoint_overshoot = Mock(side_effect=[True, False])
    node.calculate_bearing = Mock(return_value=-6.8)
    node.imu_yaw = -6.8
    node.stanley_steering_control = Mock(return_value=(-52.0, 52.0))
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["waypoint_recovery_pending"]
    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["waypoint_recovery_active"]
    assert node.nav_context["waypoint_recovery_direction"] == 1
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert next(generator) == (-15.6, 15.6)
    node.stanley_steering_control.assert_not_called()


def test_overshoot_recovery_chooses_reverse_to_avoid_large_turn():
    node, _ = _make_node()
    node.calc_distance_to_waypoint.return_value = 0.8
    node._confirm_waypoint_arrival = Mock(return_value=False)
    node._get_projection_ratio = Mock(return_value=1.1)
    node._record_waypoint_overshoot = Mock(return_value=True)
    node.calculate_bearing = Mock(return_value=150.0)
    node.imu_yaw = 0.0

    generator = node.multi_waypoint_nav_generator()
    assert next(generator) == (0.0, 0.0)
    assert next(generator) == (0.0, 0.0)

    assert node.nav_context["waypoint_recovery_direction"] == -1
    assert node.nav_context["force_bearing_target"] == pytest.approx(-30.0)


def test_waypoint_recovery_reaims_after_slip_without_stanley():
    node, _ = _make_node()
    node.imu_yaw = 10.0
    node.calculate_bearing.return_value = 10.0
    node.nav_context.update(force_bearing_mode=True, waypoint_recovery_active=True)
    assert node._select_waypoint_recovery_leg(*node.current_gps[::-1], *node.waypoints[1][:2][::-1])
    node.stanley_steering_control = Mock()
    generator = node.multi_waypoint_nav_generator()
    assert next(generator) == (-15.6, 15.6)
    node.calculate_bearing.return_value = 30.0
    node._boundary_chassis_stopped.return_value = False
    assert next(generator) == (0.0, 0.0)
    node._boundary_chassis_stopped.return_value = True
    assert next(generator) == (0.0, 0.0)
    left, right = next(generator)
    assert left == right < 0
    node.stanley_steering_control.assert_not_called()


def test_duplicate_waypoint_stops_waits_for_feedback_and_reverses():
    node, _ = _make_node()
    node.waypoints[1] = node.waypoints[0]
    node.nav_context["target_waypoint"] = node.waypoints[1]
    node.stanley_path_start = None
    node.calc_distance_to_waypoint.return_value = 0.84
    node._confirm_waypoint_arrival = Mock(return_value=False)
    node._boundary_chassis_stopped.side_effect = [False, True]
    node.calculate_bearing.return_value = 180.0
    node.imu_yaw = 0.0
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert next(generator) == (0.0, 0.0)
    node.calibrate_heading_at_waypoint.assert_not_called()
    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["waypoint_recovery_direction"] == -1


def test_duplicate_waypoint_outside_geofence_does_not_move():
    node, _ = _make_node()
    node.waypoints[1] = node.waypoints[0]
    node.nav_context["target_waypoint"] = node.waypoints[1]
    node.stanley_path_start = None
    node.calc_distance_to_waypoint.return_value = 0.84
    node._confirm_waypoint_arrival = Mock(return_value=False)
    node.enable_geofence = True
    node.enable_geofence_candidate_path_planning = False
    node.geofence_payload = {"areas": []}
    node._start_waypoint_low_clearance_recovery = Mock(return_value=False)
    node._pause_geofence_recovery_path_blocked = Mock(return_value=True)
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert next(generator) == (0.0, 0.0)
    node._pause_geofence_recovery_path_blocked.assert_called_once_with(
        "waypoint_recovery_outside_allowed_region"
    )
    node.calibrate_heading_at_waypoint.assert_not_called()


@pytest.mark.parametrize("heading,lateral,expected", [
    (-16.1, -24.3, 0.0), (16.1, 24.3, 0.0),
    (0.0, -24.3, 0.0), (-40.4, -24.3, -16.1),
    (16.1, -24.3, 16.1), (-16.1, 24.3, -16.1),
    (float("nan"), -24.3, float("inf")),
])
def test_heading_guard_accepts_only_the_commanded_recovery_corridor(
    heading, lateral, expected,
):
    ns = _load_navigation()

    assert ns["calculate_uncommanded_heading_error"](heading, lateral) == pytest.approx(expected)


@pytest.mark.parametrize("disabled_setting", ["rtk_max_correction", "rtk_correction_ratio"])
def test_disabled_rtk_correction_does_not_allow_a_recovery_turn(disabled_setting):
    node, _ = _make_node()
    setattr(node, disabled_setting, 0.0)

    error = node._tracking_heading_guard_error(-16.1, (0, 0), (0, 0), (1, 0), 52, 7)

    assert error == -16.1


def test_centimeter_position_noise_does_not_clear_no_progress_count():
    node, _ = _make_node()
    node.nav_context.update(force_bearing_progress_distance=1.0, force_bearing_recalib_count=3)

    for distance in (0.99, 1.01, 0.98, 0.99):
        node._record_force_bearing_progress(distance)
        assert node.nav_context["force_bearing_recalib_count"] == 3
        assert node.nav_context["force_bearing_progress_distance"] == 1.0

    node._record_force_bearing_progress(0.89)
    assert node.nav_context["force_bearing_recalib_count"] == 0
    assert node.nav_context["force_bearing_progress_distance"] == 0.89
    node.nav_context["force_bearing_recalib_count"] = 1
    for distance in (0.91, 0.90, 0.88):
        node._record_force_bearing_progress(distance)
    assert node.nav_context["force_bearing_recalib_count"] == 1


@pytest.mark.parametrize("lateral,heading_error,expected_diff", [
    (-0.273, -10.8, -3.005), (-0.338, -0.4, -6.415),
])
def test_shared_geometry_preserves_logged_wheel_commands(lateral, heading_error, expected_diff):
    node, _ = _make_node()
    node.calculate_lateral_error.return_value = lateral

    left, right = node.stanley_steering_control(
        (0, 0), -heading_error, (0, 0), (1, 0), 0.0, 52.0, 7.0,
    )

    assert left == pytest.approx(-52.0 + expected_diff, abs=0.001)
    assert right == pytest.approx(52.0 + expected_diff, abs=0.001)


def test_normal_turn_advances_only_after_calibration_completes():
    node, ns = _make_node()
    node.calc_distance_to_waypoint.return_value = 0.05
    node.nav_context.update(
        force_bearing_mode=True, force_bearing_min_distance=0.05,
        force_bearing_progress_distance=0.16, force_bearing_recalib_count=3,
        distance_increase_count=9,
    )
    generator = node.multi_waypoint_nav_generator()

    for sequence in (1, 2):
        node.gps_update_sequence = sequence
        assert next(generator) == (0.0, 0.0)
        assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    node.gps_update_sequence = 3
    assert next(generator) == (0.0, 0.0)  # 到点先停车。
    assert next(generator) == (3.0, 3.0)  # 原地旋转期间不切换目标。
    assert node.current_waypoint_idx == 1
    assert next(generator) == (0.0, 0.0)
    assert node.current_waypoint_idx == 1
    assert next(generator) == (0.0, 0.0)  # 校准成功才允许切换。
    assert node.current_waypoint_idx == 2
    assert node.nav_context["target_waypoint"] == node.waypoints[2]
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert not node.nav_context["force_bearing_mode"]
    assert node.nav_context["force_bearing_min_distance"] == float("inf")
    assert node.nav_context["force_bearing_recalib_count"] == 0
    assert node.nav_context["distance_increase_count"] == 0


@pytest.mark.parametrize("yaw,expected_calibrations", [(9.3, 1), (-30.0, 2)])
def test_first_waypoint_uses_same_recovery_guard_after_initial_alignment(yaw, expected_calibrations):
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.imu_initialized = True
    node.gps_update_sequence = 1
    node.get_clock = Mock()
    node.imu_yaw = yaw
    generator = ns["Navigation"].move_to_first_waypoint(node)

    assert next(generator) == (3.0, 3.0)  # 初始对准。
    assert next(generator) == (0.0, 0.0)
    outputs = [next(generator) for _ in range(5)]

    assert node._calibrate_with_boundary_retreat.call_count == expected_calibrations
    if expected_calibrations == 1:
        assert all(left < 0 < right for left, right in outputs)
        assert node.nav_context["waypoint_recalib_count"] == 0
    else:
        assert outputs[-1] == (3.0, 3.0)
        assert node.nav_context["waypoint_recalib_count"] == 1


def test_initial_waypoint_overshoot_stops_and_realigns_from_current_position():
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.current_gps = (120.06970, 30.32020)
    node.imu_initialized = True
    node.get_clock = Mock()
    node.calc_distance_to_waypoint = Mock(return_value=0.8)
    node._confirm_waypoint_arrival = Mock(return_value=False)
    node._waypoint_initial_recovery_needed = Mock(side_effect=[True, False])
    node._get_projection_ratio = Mock(return_value=1.1)
    node.calculate_bearing = Mock(return_value=0.0)
    node.imu_yaw = 0.0
    node.stanley_steering_control = Mock(return_value=(10.0, 10.0))
    generator = ns["Navigation"].move_to_first_waypoint(node)

    assert next(generator) == (3.0, 3.0)
    assert next(generator) == (0.0, 0.0)
    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["initial_recovery_pending"]

    assert next(generator) == (3.0, 3.0)
    assert next(generator) == (0.0, 0.0)
    assert not node.nav_context["initial_recovery_pending"]
    assert node._calibrate_with_boundary_retreat.call_count == 2
    assert next(generator) == (10.0, 10.0)


def test_reverse_first_waypoint_tracks_motion_bearing_without_false_heading_error():
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.imu_initialized = True
    node.get_clock = Mock()
    node.imu_yaw = 69.23
    node.calculate_bearing.return_value = -110.77
    node.calculate_path_bearing.return_value = -110.96
    node.calculate_lateral_error.return_value = 0.0
    generator = ns["Navigation"].move_to_first_waypoint(node)

    assert next(generator) == (3.0, 3.0)
    assert next(generator) == (0.0, 0.0)
    outputs = [next(generator) for _ in range(5)]

    assert all(left > 0 > right for left, right in outputs)
    assert node.nav_context["waypoint_recalib_count"] == 0
    node._calibrate_with_boundary_retreat.assert_called_once()


def test_reverse_force_bearing_aligns_vehicle_away_from_target():
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.imu_initialized = True
    node.get_clock = Mock()
    node.imu_yaw = 69.23
    node.calculate_bearing.return_value = -110.77
    node.calculate_path_bearing.return_value = -110.96
    generator = ns["Navigation"].move_to_first_waypoint(node)
    next(generator)
    next(generator)
    node.nav_context["force_bearing_mode"] = True
    node.imu_yaw = 20.0

    assert next(generator) == (3.0, 3.0)
    target = node._calibrate_with_boundary_retreat.call_args.args[0]
    assert target == pytest.approx(69.23)


def test_failed_first_waypoint_final_calibration_does_not_complete():
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.imu_initialized = True
    node.get_clock = Mock()
    node.calc_distance_to_waypoint.return_value = 0.05
    node._confirm_waypoint_arrival = Mock(return_value=True)
    node._pause_initial_heading_calibration_failure = Mock()
    def failed_calibration(*args):
        if False:
            yield
        return False
    node._calibrate_with_boundary_retreat = failed_calibration

    generator = ns["Navigation"].move_to_first_waypoint(node)
    assert next(generator) == (0.0, 0.0)
    node._pause_initial_heading_calibration_failure.assert_called_once()
    with pytest.raises(StopIteration) as finished:
        next(generator)
    assert finished.value.value is False


def test_initial_calibration_preserves_boundary_pause_reason():
    node, ns = _make_node()
    node.current_waypoint_idx = 0
    node.imu_initialized = True
    node.get_clock = Mock()
    node._pause_initial_heading_calibration_failure = Mock()

    def blocked_calibration(*args):
        node.nav_context.update(nav_state=ns["NavState"].PAUSE,
                                pause_reason="boundary_retreat_timeout")
        if False:
            yield
        return False

    node._calibrate_with_boundary_retreat = blocked_calibration
    generator = ns["Navigation"].move_to_first_waypoint(node)
    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["pause_reason"] == "boundary_retreat_timeout"
    node._pause_initial_heading_calibration_failure.assert_not_called()


def test_waypoint_turn_displacement_does_not_skip_the_current_waypoint():
    node, ns = _make_node()
    node.nav_context.update(nav_state=ns["NavState"].WAYPOINT_CALIB,
                            calib_generator=iter(()), is_angle_recalib=False,
                            calib_retry_count=0)
    def completed():
        if False:
            yield
        return True
    node.nav_context["calib_generator"] = completed()
    node.calc_distance_to_waypoint.return_value = 1.2
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert node.current_waypoint_idx == 1
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert node.nav_context["waypoint_recovery_pending"] is True
    assert node.nav_context["calib_realign_count"] == 1


def test_calibration_slip_prebias_offsets_opposite_to_observed_drift():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    waypoint = (120.0, 30.0, 90.0)

    prebiased = node._get_calib_slip_prebias_waypoint(
        waypoint, (120.0, 30.0), (120.000005, 30.0)
    )

    east_offset_m = (prebiased[0] - waypoint[0]) * 111320 * math.cos(math.radians(30.0))
    north_offset_m = (prebiased[1] - waypoint[1]) * 111320
    assert east_offset_m == pytest.approx(-0.482, abs=0.002)
    assert north_offset_m == pytest.approx(0.0, abs=0.002)
    assert prebiased[2] == waypoint[2]


def test_calibration_slip_prebias_is_capped_at_eight_tenths_meter():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    waypoint = (120.0, 30.0, 90.0)

    prebiased = node._get_calib_slip_prebias_waypoint(
        waypoint, (120.0, 30.0), (120.000020, 30.0)
    )

    offset_m = abs(prebiased[0] - waypoint[0]) * 111320 * math.cos(math.radians(30.0))
    assert offset_m == pytest.approx(0.8, abs=0.002)


def test_calibration_slip_prebias_ignores_invalid_or_negligible_drift():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    waypoint = (120.0, 30.0, 90.0)

    assert node._get_calib_slip_prebias_waypoint(waypoint, waypoint, waypoint) == waypoint
    assert node._get_calib_slip_prebias_waypoint(
        waypoint, waypoint, (float("nan"), 30.0)
    ) == waypoint


def test_calibration_prebias_recovery_checks_actual_target_against_geofence():
    node, _ = _make_node()
    original = node.waypoints[1]
    prebiased = (original[0] - 0.000004, original[1], original[2])
    node.enable_calib_slip_compensation = True
    node.nav_context.update(calib_prebias_waypoint=prebiased,
                            calib_slip_compensation_active=True,
                            waypoint_recovery_pending=True)
    node.calc_distance_to_waypoint.return_value = 0.8
    node._confirm_waypoint_arrival = Mock(return_value=False)
    node.enable_geofence = True
    node.geofence_payload = {"areas": []}
    node._pause_geofence_recovery_path_blocked = Mock(return_value=True)
    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    node._pause_geofence_recovery_path_blocked.assert_called_once_with(
        "waypoint_recovery_outside_allowed_region"
    )
    node.calibrate_heading_at_waypoint.assert_not_called()


def test_prebias_arrival_calibrates_original_waypoint_and_keeps_original_target():
    node, ns = _make_node()
    original = node.waypoints[1]
    prebiased = (original[0] - 0.000004, original[1], original[2])
    node.enable_calib_slip_compensation = True
    node.current_gps = prebiased[:2]
    node.nav_context.update(calib_prebias_waypoint=prebiased,
                            calib_slip_compensation_active=True,
                            waypoint_recovery_active=True)
    node.calc_distance_to_waypoint = Mock(return_value=0.0)
    node._confirm_waypoint_arrival = Mock(return_value=True)

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    node.calc_distance_to_waypoint.assert_called_with(prebiased)
    assert node.nav_context["target_waypoint"] == original
    assert node.nav_context["calib_prebias_waypoint"] == prebiased
    assert node.nav_context["calib_slip_start"] == prebiased[:2]
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_CALIB
    node.calibrate_heading_at_waypoint.assert_called_once_with(
        node.normalize_angle(original[2]), original,
        enable_position_correction=False,
    )


def test_turn_slip_sets_prebias_from_calibration_start_not_original_point():
    node, ns = _make_node()
    node.enable_calib_slip_compensation = True
    node._calib_compensation_turn_safe = Mock(return_value=True)
    original = node.waypoints[1]
    start = (original[0] + 0.000002, original[1])
    node.current_gps = (start[0] + 0.000006, start[1])
    node.nav_context.update(nav_state=ns["NavState"].WAYPOINT_CALIB,
                            is_angle_recalib=False, calib_retry_count=0,
                            calib_slip_start=start)
    def completed():
        if False:
            yield
        return True
    node.nav_context["calib_generator"] = completed()
    node.calc_distance_to_waypoint.return_value = 1.2

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    prebiased = node.nav_context["calib_prebias_waypoint"]
    assert prebiased[0] < original[0]
    assert prebiased[1] == original[1]
    assert node.current_waypoint_idx == 1


@pytest.mark.parametrize("distance, trusted, expected_state", [
    (0.08, True, "WAYPOINT_MOVE"),
    (0.74, True, "WAYPOINT_MOVE"),
    (0.74, False, "PAUSE"),
])
def test_waypoint_calibration_completion_checks_position(distance, trusted, expected_state):
    node, ns = _make_node()
    node.nav_context.update(nav_state=ns["NavState"].WAYPOINT_CALIB,
                            is_angle_recalib=False, calib_retry_count=0)
    def completed():
        if False:
            yield
        return True
    node.nav_context["calib_generator"] = completed()
    node.calc_distance_to_waypoint.return_value = distance
    node._position_sample_trusted = trusted
    next(node.multi_waypoint_nav_generator())
    assert node.nav_context["nav_state"] == expected_state


def test_waypoint_calibration_pauses_after_realign_budget_is_exhausted():
    node, ns = _make_node()
    node.nav_context.update(nav_state=ns["NavState"].WAYPOINT_CALIB,
                            is_angle_recalib=False, calib_retry_count=0,
                            calib_realign_count=2)
    def completed():
        if False:
            yield
        return True
    node.nav_context["calib_generator"] = completed()
    node.calc_distance_to_waypoint.return_value = 1.2
    next(node.multi_waypoint_nav_generator())
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "calib_stuck"


def test_bridge_entry_reverse_swaps_stanley_output_and_uses_virtual_heading():
    node, ns = _make_node()
    node.waypoint_areas = ["cleaning", "bridge-2-3", "bridge-2-3"]
    node.imu_yaw = 180.0
    node.stanley_path_start = None
    node.stanley_path_direction = None
    node.calculate_path_bearing = Mock(return_value=-6.8)
    node.stanley_steering_control = Mock(return_value=(-52.0, 52.0))

    output = next(node.multi_waypoint_nav_generator())

    assert output == (52.0, -52.0)
    assert node.nav_context["bridge_entry_direction"] == "BACKWARD"
    call = node.stanley_steering_control.call_args.kwargs
    assert call["path_direction"] == pytest.approx(-6.8)
    assert call["current_heading"] == pytest.approx(0.0)
    assert call["velocity"] == pytest.approx(52.0)


def test_bridge_entry_reverse_uses_shared_near_waypoint_speed_scaling():
    node, ns = _make_node()
    node.waypoint_areas = ["cleaning", "bridge-2-3", "bridge-2-3"]
    node.imu_yaw = 180.0
    node.stanley_path_start = None
    node.stanley_path_direction = None
    node.calculate_path_bearing = Mock(return_value=-6.8)
    node.calc_distance_to_waypoint.return_value = 0.75
    node.stanley_steering_control = Mock(return_value=(-18.2, 18.2))

    next(node.multi_waypoint_nav_generator())

    call = node.stanley_steering_control.call_args.kwargs
    expected_speed = 52.0 * (0.75 / 1.5 * 0.7)
    assert call["velocity"] == pytest.approx(expected_speed)


def test_second_waypoint_in_bridge_area_keeps_forward_stanley_output():
    node, ns = _make_node()
    node.waypoints.append((120.06971500, 30.32028000, 171.80))
    node.waypoint_areas = ["cleaning", "bridge-2-3", "bridge-2-3"]
    node.current_waypoint_idx = 2
    node.nav_context["target_waypoint"] = node.waypoints[2]
    node.current_gps = node.waypoints[1][:2]
    node.imu_yaw = 0.0
    node.stanley_path_start = node.waypoints[1][:2]
    node.stanley_path_direction = 0.0
    node.stanley_steering_control = Mock(return_value=(-52.0, 52.0))

    output = next(node.multi_waypoint_nav_generator())

    assert output == (-52.0, 52.0)
    assert node.nav_context.get("bridge_entry_direction") is None


@pytest.mark.parametrize("lateral_error,bearing_only", [(0.155, True), (0.25, False)])
def test_bridge_close_approach_limits_lateral_correction(lateral_error, bearing_only):
    node, _ = _make_node()
    node.waypoint_areas = ["bridge-2-3", "bridge-2-3", "bridge-2-3"]
    node.imu_yaw = -6.8
    node.calc_distance_to_waypoint.return_value = 0.34
    node.calculate_lateral_error.return_value = lateral_error
    node.stanley_steering_control = Mock(return_value=(-20.0, 20.0))

    next(node.multi_waypoint_nav_generator())

    assert node.stanley_steering_control.call_args.kwargs["bearing_only"] is bearing_only


def test_bridge_arrival_tolerance_requires_repeated_heading_abnormal():
    node, ns = _make_node()
    node.waypoint_areas = ["bridge-4-6-end"]
    node.current_waypoint_idx = 0

    node.nav_context["waypoint_recalib_count"] = 0
    assert node._bridge_arrival_tolerance(0.15) == ns["RTK_WAYPOINT_TOLERANCE"]
    assert node._bridge_arrival_tolerance(0.09) == ns["RTK_WAYPOINT_TOLERANCE"]

    node.nav_context["waypoint_recalib_count"] = 1
    assert node._bridge_arrival_tolerance(0.15) == ns["RTK_WAYPOINT_TOLERANCE"]

    node.nav_context["waypoint_recalib_count"] = 2
    assert (
        node._bridge_arrival_tolerance(0.15)
        == ns["BRIDGE_CLOSE_ARRIVAL_TOLERANCE"]
    )
    assert node._bridge_arrival_tolerance(0.25) == ns["RTK_WAYPOINT_TOLERANCE"]

    node.waypoint_areas = ["8-Small-E-140-137-136_start"]
    assert node._bridge_arrival_tolerance(0.15) == ns["RTK_WAYPOINT_TOLERANCE"]


def test_bridge_second_abnormal_prefers_relaxed_arrival_over_force_bearing():
    node, ns = _make_node()
    node.waypoint_areas = ["bridge-1-2"]
    node.current_waypoint_idx = 0
    node.nav_context["waypoint_recalib_count"] = 2

    assert node._prefer_bridge_arrival_over_force_bearing(0.16) is True
    assert node._prefer_bridge_arrival_over_force_bearing(0.25) is False

    node.nav_context["waypoint_recalib_count"] = 1
    assert node._prefer_bridge_arrival_over_force_bearing(0.16) is False

    node.nav_context["waypoint_recalib_count"] = 2
    node.waypoint_areas = ["8-Small-E-140-137-136_start"]
    assert node._prefer_bridge_arrival_over_force_bearing(0.16) is False


def test_slope_recovery_lateral_threshold_covers_observed_post_turn_slip():
    node, _ = _make_node()

    assert node._should_recover_slip_by_target_bearing(-0.16, 5.0) is True
    assert node._should_recover_slip_by_target_bearing(-0.14, 5.0) is False
    assert node._should_recover_slip_by_target_bearing(-0.16, 1.0) is False
    assert node._should_recover_slip_by_target_bearing(float("nan"), 5.0) is False


def test_moderate_lateral_slip_uses_target_bearing_before_path_direction():
    node, ns = _make_node()
    node.imu_yaw = 20.0
    node.stanley_path_direction = 4.7
    node.calculate_lateral_error = Mock(return_value=-0.16)
    node.calc_distance_to_waypoint.return_value = 5.0
    node.calculate_bearing.return_value = 6.0
    node.stanley_steering_control = Mock(return_value=(-30.0, 30.0))
    node.nav_context.update(waypoint_recalib_count=0, angle_abnormal_count=0)
    generator = node.multi_waypoint_nav_generator()

    for _ in range(5):
        next(generator)

    assert node.nav_context["force_bearing_mode"] is True
    assert node.nav_context["slope_recovery_active"] is True
    assert node.nav_context["calib_target_heading"] == pytest.approx(6.0)
    assert node.nav_context["calib_origin"] == ns["CalibOrigin"].HEADING_RECOVERY
    assert node.nav_context["calib_generator"] is not None


def test_post_calibration_bearing_hold_uses_target_bearing_for_small_slip():
    node, ns = _make_node()
    node.current_gps = node.waypoints[1][:2]
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_generator=_completed_calibration(),
        is_angle_recalib=False,
        calib_retry_count=0,
        calib_realign_count=0,
    )
    node.calc_distance_to_waypoint = Mock(side_effect=[0.05, 14.0, 12.0, 10.9])
    node._confirm_waypoint_arrival = Mock(return_value=True)
    node._boundary_chassis_stopped = Mock(return_value=True)
    node.stanley_steering_control = Mock(return_value=(-30.0, 30.0))
    # 已在清扫线上：不触发校准后横向回线，验证纯 bearing-only 起步保护
    node.calculate_lateral_error.return_value = 0.0
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["post_calib_bearing_hold_pending"] is True
    assert node.current_waypoint_idx == 2

    assert next(generator) == (-30.0, 30.0)
    hold_call = node.stanley_steering_control.call_args.kwargs
    assert hold_call["bearing_only"] is True
    assert hold_call["path_direction"] == pytest.approx(-6.8)
    assert hold_call["velocity"] == pytest.approx(ns["LINEAR_SPEED_BASE"])
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert node.nav_context["waypoint_recalib_count"] == 0

    assert next(generator) == (-30.0, 30.0)
    assert node.stanley_steering_control.call_args.kwargs["bearing_only"] is True

    assert next(generator) == (-30.0, 30.0)
    normal_call = node.stanley_steering_control.call_args.kwargs
    assert normal_call["bearing_only"] is False
    assert normal_call["velocity"] == pytest.approx(ns["LINEAR_SPEED_BASE"])
    assert node.nav_context["post_calib_bearing_hold_active"] is False



def test_post_calibration_slip_enters_bounded_line_recovery():
    node, _ = _make_node()
    node._activate_post_calib_bearing_hold()
    node.calculate_lateral_error.return_value = 0.20

    assert node._update_post_calib_bearing_hold(
        node.current_gps[1],
        node.current_gps[0],
        node.waypoints[1][1],
        node.waypoints[1][0],
        5.0,
        "FORWARD",
    ) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    correction = node.nav_context["post_calib_bearing_hold_target"] - node.calculate_bearing.return_value
    assert correction < 0.0
    assert abs(correction) <= 20.0


def _recovery_node(lateral):
    node, ns = _make_node()
    node._activate_post_calib_bearing_hold()
    node.calculate_lateral_error.return_value = lateral
    return node, ns


def _update_hold(node, distance=5.0, direction="FORWARD"):
    return node._update_post_calib_bearing_hold(
        node.current_gps[1], node.current_gps[0],
        node.waypoints[1][1], node.waypoints[1][0],
        distance, direction,
    )


@pytest.mark.parametrize("lateral, expected", [
    (0.20, -math.degrees(math.atan2(0.20, 1.0))),
    (-0.20, math.degrees(math.atan2(0.20, 1.0))),
    (1.20, -20.0),
    (-1.20, 20.0),
])
def test_post_calibration_line_recovery_correction_sign_and_clamp(lateral, expected):
    node, _ = _recovery_node(lateral)

    assert _update_hold(node) is True

    target = node.nav_context["post_calib_bearing_hold_target"]
    assert target == pytest.approx(-6.8 + expected)
    assert node.nav_context[
        "post_calib_lateral_recovery_correction_deg"
    ] == pytest.approx(expected)


def test_post_calibration_line_recovery_uses_stronger_correction_for_initial_step():
    node, ns = _recovery_node(0.20)

    _update_hold(node, distance=5.0)
    initial_correction = node.nav_context[
        "post_calib_lateral_recovery_correction_deg"
    ]

    _update_hold(
        node,
        distance=5.0 - ns["POST_CALIB_LATERAL_RECOVERY_INITIAL_DISTANCE_M"],
    )

    later_correction = node.nav_context[
        "post_calib_lateral_recovery_correction_deg"
    ]
    expected_initial = -math.degrees(math.atan2(0.20, 1.0))
    expected_later = -math.degrees(math.atan2(0.20, 1.5))
    assert initial_correction == pytest.approx(expected_initial)
    assert abs(initial_correction) > abs(later_correction)
    assert later_correction == pytest.approx(expected_later)


def test_post_calibration_line_recovery_uses_passed_position():
    node, _ = _recovery_node(0.20)
    node.current_gps = (0.0, 0.0)  # 不应读取节点缓存位置

    node._update_post_calib_bearing_hold(
        30.5, 120.5, node.waypoints[1][1], node.waypoints[1][0], 5.0, "FORWARD"
    )

    for call in node.calculate_bearing.call_args_list:
        assert call.args[:2] == (30.5, 120.5)


def test_small_post_calibration_slip_keeps_plain_target_bearing():
    node, _ = _recovery_node(0.09)

    assert _update_hold(node) is True

    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_bearing_hold_target"] == pytest.approx(-6.8)


@pytest.mark.parametrize("areas, direction", [
    (["cleaning", "cleaning", "cleaning"], "BACKWARD"),
    (["cleaning", "bridge-2-3", "bridge-2-3"], "FORWARD"),
    (["cleaning", "cleaning", "bridge-2-3"], "FORWARD"),
])
def test_post_calibration_line_recovery_skips_bridge_and_reverse(areas, direction):
    node, _ = _recovery_node(0.30)
    node.waypoint_areas = areas

    assert _update_hold(node, direction=direction) is True

    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_correction_deg"] == 0.0


def test_post_calibration_line_recovery_exits_when_converged():
    node, _ = _recovery_node(0.20)
    _update_hold(node)
    node.calculate_lateral_error.return_value = 0.05

    # 收敛需连续 3 个新可信定位样本确认。
    for _ in range(3):
        node.gps_update_sequence += 1
        assert _update_hold(node, distance=4.8) is True

    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_failed"] is False
    assert node.nav_context["post_calib_bearing_hold_target"] == pytest.approx(-6.8)


def test_post_calibration_line_recovery_distance_exhausted_enters_pause():
    node, ns = _recovery_node(0.20)
    _update_hold(node, distance=8.0)
    # 起步保护本身 3 m 才结束，这里验证回线 2 m 未收敛先判失败。
    node.nav_context["post_calib_bearing_hold_start_distance"] = 8.5

    assert _update_hold(
        node, distance=8.0 - ns["POST_CALIB_LATERAL_RECOVERY_DISTANCE"]
    ) is False

    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_failed"] is True
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )


def test_post_calibration_line_recovery_timeout_enters_pause():
    node, ns = _recovery_node(0.20)
    _update_hold(node)
    node.nav_context["post_calib_bearing_hold_start_time"] = 9.0
    node.nav_context["post_calib_lateral_recovery_start_time"] = (
        10.0 - ns["POST_CALIB_LATERAL_RECOVERY_TIMEOUT"]
    )

    assert _update_hold(node, distance=4.9) is False

    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_failed"] is True
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )


def test_hold_timeout_does_not_truncate_active_line_recovery():
    """现场航点71：起步保护 4s 到期时偏差仍 0.34m，回线必须继续而不是被截断。"""
    node, ns = _recovery_node(0.365)
    _update_hold(node, distance=14.0)
    # 起步保护已到期，回线刚进行 3s、未收敛、未走满 2m
    node.nav_context["post_calib_bearing_hold_start_time"] = (
        10.0 - ns["POST_CALIB_BEARING_HOLD_TIMEOUT"] - 0.1
    )
    node.nav_context["post_calib_lateral_recovery_start_time"] = 7.0
    node.calculate_lateral_error.return_value = 0.338

    assert _update_hold(node, distance=12.74) is True

    assert node.nav_context["post_calib_bearing_hold_active"] is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    assert node.nav_context["post_calib_bearing_hold_target"] < -6.8


def test_hold_distance_limit_does_not_truncate_active_line_recovery():
    node, ns = _recovery_node(0.30)
    _update_hold(node, distance=10.0)
    node.nav_context["post_calib_bearing_hold_start_distance"] = (
        10.0 + ns["POST_CALIB_BEARING_HOLD_DISTANCE"]
    )

    assert _update_hold(node, distance=9.0) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True


def test_extended_hold_ends_together_with_line_recovery():
    node, ns = _recovery_node(0.30)
    _update_hold(node, distance=10.0)
    node.nav_context["post_calib_bearing_hold_start_time"] = 5.0
    node.calculate_lateral_error.return_value = 0.05  # 已收敛

    for _ in range(3):
        node.gps_update_sequence += 1
        result = _update_hold(node, distance=9.0)

    assert result is False
    assert node.nav_context["post_calib_bearing_hold_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_active"] is False


def test_extended_hold_line_recovery_timeout_enters_pause():
    node, ns = _recovery_node(0.30)
    _update_hold(node, distance=10.0)
    node.nav_context["post_calib_bearing_hold_start_time"] = 0.0
    node.nav_context["post_calib_lateral_recovery_start_time"] = (
        10.0 - ns["POST_CALIB_LATERAL_RECOVERY_TIMEOUT"]
    )

    assert _update_hold(node, distance=9.5) is False
    assert node.nav_context["post_calib_bearing_hold_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_failed"] is True
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE


def test_near_point_ends_hold_and_logs_truncated_line_recovery():
    node, ns = _recovery_node(0.30)
    _update_hold(node, distance=10.0)
    node.calculate_lateral_error.return_value = 0.10
    logger = node.get_logger.return_value
    logger.info.reset_mock()

    assert _update_hold(node, distance=ns["LOW_DISTANCE"] - 0.1) is False

    assert node.nav_context["post_calib_bearing_hold_active"] is False
    messages = [c.args[0] for c in logger.info.call_args_list]
    assert any("校准后横向回线结束" in m for m in messages)


@pytest.mark.parametrize("flag", ["force_bearing_mode", "waypoint_recovery_active"])
def test_recovery_modes_still_cancel_extended_hold(flag):
    node, _ = _recovery_node(0.30)
    _update_hold(node, distance=10.0)
    node.nav_context["post_calib_bearing_hold_start_time"] = 0.0
    node.nav_context[flag] = True

    assert _update_hold(node, distance=9.0) is False
    assert node.nav_context["post_calib_bearing_hold_active"] is False


def _start_post_calibration_generator(node, ns):
    node.current_gps = node.waypoints[1][:2]
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_generator=_completed_calibration(),
        is_angle_recalib=False,
        calib_retry_count=0,
        calib_realign_count=0,
    )
    node.calc_distance_to_waypoint = Mock(side_effect=[0.05, 14.0, 13.5])
    node._confirm_waypoint_arrival = Mock(return_value=True)
    node._boundary_chassis_stopped = Mock(return_value=True)
    node.stanley_steering_control = Mock(return_value=(-30.0, 30.0))
    generator = node.multi_waypoint_nav_generator()
    assert next(generator) == (0.0, 0.0)
    return generator


def test_post_calibration_line_recovery_sends_compensated_bearing_to_stanley():
    node, ns = _make_node()
    node.calculate_lateral_error.return_value = 0.30
    generator = _start_post_calibration_generator(node, ns)

    assert next(generator) == (-30.0, 30.0)

    call = node.stanley_steering_control.call_args.kwargs
    expected_target = -6.8 - min(
        20.0, math.degrees(math.atan2(0.30, 1.0))
    )
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    assert node.nav_context["post_calib_bearing_hold_target"] == pytest.approx(
        expected_target
    )
    # 回线阶段先限幅航向误差，避免一次大差速画弧。
    assert call["path_direction"] == pytest.approx(
        node.imu_yaw
        - ns["POST_CALIB_LATERAL_RECOVERY_MAX_CONTROL_HEADING_DEG"]
    )
    assert call["bearing_only"] is True


def test_post_calibration_line_recovery_checks_geofence_along_compensated_bearing():
    node, ns = _make_node()
    node.calculate_lateral_error.return_value = 0.30
    node.enable_geofence = True
    node.enable_geofence_candidate_path_planning = False
    node.geofence_payload = {"areas": []}
    node._pause_geofence_recovery_path_blocked = Mock(return_value=True)
    checked = []

    def _blocked(start, end, payload, clearance):
        checked.append((start, end))
        return False

    ns["segment_allowed_with_clearance"] = _blocked
    node.geofence_recovery_clearance_m = 0.15
    generator = _start_post_calibration_generator(node, ns)

    assert next(generator) == (0.0, 0.0)

    node._pause_geofence_recovery_path_blocked.assert_called_once_with(
        "post_calib_lateral_recovery_outside_allowed_region"
    )
    node.stanley_steering_control.assert_not_called()
    expected = -6.8 - math.degrees(math.atan2(0.30, 1.0))
    lon, lat = node.current_gps
    end_lon, end_lat = ns["offset_latlon_by_heading"](
        lon, lat, expected,
        ns["POST_CALIB_LATERAL_RECOVERY_INITIAL_LOOKAHEAD_M"]
    )
    expected_end = node.latlon_to_utm(end_lat, end_lon)
    # latlon_to_utm 在测试中按 1e5 缩放，abs=1e-3 约为 1 cm。
    assert checked[-1][1][0] == pytest.approx(expected_end[0], abs=1e-3)
    assert checked[-1][1][1] == pytest.approx(expected_end[1], abs=1e-3)


def test_post_calibration_heartbeat_reports_line_recovery_state():
    node, _ = _recovery_node(0.20)
    _update_hold(node)

    text = node._post_calib_recovery_heartbeat_text()

    assert "recover=1" in text
    assert "recover_lat=+0.200m" in text
    assert "recover_corr=-11.3°" in text

    node._clear_post_calib_bearing_hold()
    assert node._post_calib_recovery_heartbeat_text() == ""


def test_recalibration_starts_without_previous_move_timeout():
    node, _ = _make_node()
    node.heading_abnormal_start_time = 1.0
    node.nav_context["angle_abnormal_count"] = 5
    node.start_heading_recalibration(8.0, -69.0, "heading error")
    assert node.heading_abnormal_start_time is None
    assert node.nav_context["angle_abnormal_count"] == 0


def test_successful_recalibration_discards_expired_move_timer():
    node, ns = _make_node()
    node.calculate_lateral_error.return_value = 0.05
    node.heading_abnormal_start_time = ns["time"].monotonic() - 15.3
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_generator=_completed_calibration(),
        is_angle_recalib=True,
        calib_retry_count=0,
    )
    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_MOVE
    assert node.heading_abnormal_start_time is None
    assert not node.heading_timed_out


def test_angle_recalibration_arms_post_calibration_hold_when_lateral_large():
    node, ns = _make_node()
    node.calculate_lateral_error.return_value = 0.30
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_generator=_completed_calibration(),
        is_angle_recalib=True,
        calib_retry_count=0,
    )

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["post_calib_bearing_hold_pending"] is True


def test_angle_recalibration_skips_post_calibration_hold_when_lateral_small():
    node, ns = _make_node()
    node.calculate_lateral_error.return_value = 0.05
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_generator=_completed_calibration(),
        is_angle_recalib=True,
        calib_retry_count=0,
    )

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["post_calib_bearing_hold_pending"] is False


def test_force_bearing_alignment_failure_pauses_without_retry():
    node, ns = _make_node()
    node.imu_yaw = 0.0
    node.calculate_bearing.return_value = 30.0
    node.calc_distance_to_waypoint.return_value = 1.0
    node.nav_context.update(
        force_bearing_mode=True,
        force_bearing_target=None,
        force_bearing_recalib_count=0,
        waypoint_recovery_active=False,
    )
    node._calibrate_with_boundary_retreat = Mock(
        side_effect=lambda *_: _failed_calibration()
    )
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert next(generator) == (0.0, 0.0)

    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "force_bearing_calib_failed"
    assert node.nav_context["pre_pause_state"] == ns["NavState"].WAYPOINT_MOVE
    assert "force_bearing_calib_failed" in ns["MANUAL_INTERVENTION_PAUSE_REASONS"]
    assert node.nav_running is False
    node.publish_stop_speed.assert_called()
    node._calibrate_with_boundary_retreat.assert_called_once()


def test_rtk_pause_keeps_calibration_target_for_resume():
    node, ns = _make_node()
    target = node.waypoints[0]
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_target_heading=None,
        calib_resume_target_heading=None,
        calibration_active=False,
        retreat_active=False,
    )
    node.enable_calib_position_correction = False
    del node._calibrate_with_boundary_retreat
    generator = node._calibrate_with_boundary_retreat(
        5.04, target, "第一个航点最终校准", ns["CalibOrigin"].WAYPOINT_FINAL
    )
    assert next(generator) == (3.0, 3.0)

    node.nav_context["nav_state"] = ns["NavState"].PAUSE
    generator.close()

    assert node.nav_context["calib_resume_target_heading"] == pytest.approx(5.04)
    assert node.nav_context["calib_target_heading"] is None
    assert node.nav_context["calib_origin"] is None


def test_normal_calibration_completion_clears_resume_target():
    node, ns = _make_node()
    node.nav_context.update(
        nav_state=ns["NavState"].WAYPOINT_CALIB,
        calib_target_heading=None,
        calib_resume_target_heading=None,
    )
    node.enable_calib_position_correction = False
    del node._calibrate_with_boundary_retreat
    generator = node._calibrate_with_boundary_retreat(
        5.04, node.waypoints[0], "第一个航点最终校准",
        ns["CalibOrigin"].WAYPOINT_FINAL,
    )

    assert list(generator) == [(3.0, 3.0), (0.0, 0.0)]
    assert node.nav_context["calib_resume_target_heading"] is None


def test_resume_uses_saved_calibration_target_not_noise_bearing():
    node, ns = _make_node()
    target = node.waypoints[0]
    node.nav_context.update(
        nav_state=ns["NavState"].PAUSE,
        pre_pause_state=ns["NavState"].WAYPOINT_CALIB,
        pause_reason="rtk_not_fixed",
        target_waypoint=target,
        calib_target_heading=None,
        calib_resume_target_heading=5.04,
        calibration_active=False,
        retreat_active=False,
    )
    node.rtk_solution_ready = True
    node.stanley_path_start = None
    node.stanley_path_direction = None
    node.current_waypoint_idx = 0
    node.cross_file_last_waypoint = None
    node.calc_distance_to_waypoint.return_value = 0.04
    node.calculate_path_bearing.return_value = -89.5  # 日志中的极小基线噪声方位

    generator = node.multi_waypoint_nav_generator(resume=True)
    next(generator)

    assert node.nav_context["calib_target_heading"] == pytest.approx(5.04)
    assert node.calibrate_heading_at_waypoint.call_args_list[0].args[0] == pytest.approx(5.04)
    assert node.nav_context["nav_state"] == ns["NavState"].WAYPOINT_CALIB


def test_resume_direction_rejects_noise_bearing_near_target():
    node, _ = _make_node()
    target = node.waypoints[0]
    node.stanley_path_start = None
    node.stanley_path_direction = None
    node.current_waypoint_idx = 0
    node.cross_file_last_waypoint = None
    node.current_gps = target[:2]
    node.calc_distance_to_waypoint.return_value = 0.04
    node.calculate_path_bearing.return_value = -89.5

    heading = node._get_resume_path_direction(target)

    assert heading == pytest.approx(node.get_path_heading(target))
    node.calculate_path_bearing.assert_not_called()

def test_reverse_projection_stops_at_cross_section_even_if_still_off_axis():
    node, ns = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.imu_yaw = 0.0
    node.calculate_bearing.return_value = 180.0
    assert node._select_waypoint_recovery_leg(1.0, 0.0, 0.0, 0.0)
    target = (0.0, 0.0)
    assert node._recovery_leg_speed((0.0, 0.8), target) == (15.6, -15.6)
    node.gps_update_sequence += 1
    assert node._recovery_leg_speed((0.2, -0.01), target) == (0.0, 0.0)
    assert node.nav_context["nav_state"] != ns["NavState"].PAUSE
    node.publish_stop_speed.assert_called()
    node._boundary_chassis_stopped.return_value = False
    node.gps_update_sequence += 1
    assert node._recovery_leg_speed((0.14, -0.002), target) == (0, 0)
    node._boundary_chassis_stopped.return_value = True
    for _ in range(3):
        assert node._recovery_leg_speed((0.14, -0.002), target) == (0, 0)
    assert node.nav_context["recovery_leg"]["replans"] == 0
    node.calculate_bearing.return_value = -89.0
    node.gps_update_sequence += 1
    ns["time"].monotonic = lambda: 30.0
    assert node._recovery_leg_speed((0.14, -0.002), target) == (0, 0)
    leg = node.nav_context["recovery_leg"]
    assert leg["start"] == (0.14, -0.002)
    assert leg["replans"] == 1 and leg["started"] == 10.0
    assert node.nav_context["waypoint_recovery_direction"] == 1
    ns["time"].monotonic = lambda: 101.0
    assert node._recovery_leg_speed((0.14, -0.002), target) == (0, 0)
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE


def test_recovery_rechecks_fence_after_braking():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.enable_geofence = True
    node.geofence_payload = {"areas": [{"boundary_utm": [(-1, -1), (1, -1), (1, 1), (-1, 1)]}]}
    node._pause_geofence_recovery_path_blocked = Mock()
    assert node._select_waypoint_recovery_leg(0.221, 0, 0, 0)
    assert node._recovery_leg_speed((0.143, -0.002), (0, 0)) == (0, 0)
    assert node.nav_context["recovery_leg"]["rebase_reason"] == "overshoot"
    node.gps_update_sequence += 1
    assert node._recovery_leg_speed((1.01, -0.002), (0, 0)) == (0, 0)
    node._pause_geofence_recovery_path_blocked.assert_called_once()
    assert node.nav_context["recovery_leg"]["replans"] == 0


def test_recovery_crossing_budget_is_shared_across_replans():
    node, ns = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.calculate_bearing.return_value = 180.0
    assert node._select_waypoint_recovery_leg(0.221, 0, 0, 0)
    for count, pos in enumerate([(0.143, -0.002), (-0.01, 0.15)], 1):
        for _ in range(3):
            node.gps_update_sequence += 1
            assert node._recovery_leg_speed(pos, (0, 0)) == (0, 0)
        assert node.nav_context["recovery_leg"]["replans"] == count
    assert node._recovery_leg_speed((0.15, -0.01), (0, 0)) == (0, 0)
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "waypoint_recovery_diverge"


def test_reverse_projection_counts_slow_regression_only_on_fresh_samples():
    node, ns = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.imu_yaw = 0.0
    node.calculate_bearing.return_value = 180.0
    assert node._select_waypoint_recovery_leg(1.0, 0.0, 0.0, 0.0)
    for y in (0.29, 0.35, 0.41, 0.46):
        node.gps_update_sequence += 1
        for _ in range(3):
            assert node._recovery_leg_speed((0.0, y), (0.0, 0.0)) == (15.6, -15.6)
    node.gps_update_sequence += 1
    assert node._recovery_leg_speed((0.0, 0.51), (0.0, 0.0)) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == ns["NavState"].PAUSE


def test_segment_turn_waits_for_new_stop_before_next_step():
    node, _ = _make_node()
    node.imu_yaw = 0.0
    node.calculate_bearing.return_value = 90.0
    assert node._select_waypoint_recovery_leg(0, 0, 0, 0.00001)
    def step():
        return node._recovery_leg_speed((0, 0), (0.00001, 0))
    for angle in (45, 90):
        node._boundary_chassis_stopped.return_value = False
        assert step() == (0, 0)
        node._boundary_chassis_stopped.return_value = True
        assert step() == (0, 0)
        assert node.nav_context["recovery_leg"]["turn_target"] == angle
        left, right = step()
        assert left == right < 0
        node.imu_yaw = angle
        assert step() == (0, 0)
        assert step() == (0, 0)
        node.gps_update_sequence += 1
        assert step() == (0, 0)
        assert node.nav_context["recovery_leg"]["replans"] == 0
    assert step() == (-15.6, 15.6)


def test_reverse_preview_uses_physical_wheel_signs_and_reentry_is_one_way():
    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon * 111320, lat * 111320)
    node.imu_yaw = 0
    node.current_gps = (0, 0.001 / 111320)
    node.geofence_payload = {"areas": [{"boundary_utm": [(-1, 0), (1, 0), (1, 1), (-1, 1)]}]}
    assert not node._recovery_motion_allowed(15.6, -15.6)
    assert node._recovery_motion_allowed(-15.6, 15.6)
    node.current_gps = (0, -0.1 / 111320)
    assert not node._recovery_motion_allowed(-15.6, 15.6)
    node.geofence_recovery_active = True
    node.geofence_recovery = {"target": (0, 0.5)}
    assert node._recovery_motion_allowed(-15.6, 15.6)
    assert not node._recovery_motion_allowed(15.6, -15.6)
    node.current_gps = (0, 0.1 / 111320)
    assert node._recovery_motion_allowed(-15.6, 15.6)
    node.current_gps = (0, -0.1 / 111320)
    assert not node._recovery_motion_allowed(-15.6, 15.6)


def test_projection_generator_waits_for_three_stopped_fixes_before_handoff():
    node, ns = _make_node()
    node.enable_geofence = True
    node.geofence_payload = {"areas": [{"boundary_utm": [(-2, -2), (2, -2), (2, 9), (-2, 9)]}]}
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    ns["utm_to_latlon"] = lambda point, zone: point[::-1]
    node.waypoints = [(0, 0, 0), (0, 7, 0)]
    node.nav_context.update(target_waypoint=node.waypoints[1], post_calib_recovery_trigger_samples=0)
    node.current_gps = (0.72, 2.0)
    node.stanley_path_start = (0, 0)
    node.stanley_path_direction = 0
    node.imu_yaw = 90
    node.calculate_bearing.return_value = -90
    node.calculate_lateral_error.return_value = 0.72
    node.calc_distance_to_waypoint.side_effect = lambda wp: math.dist(node.current_gps, wp[:2])
    node.stanley_steering_control = Mock()
    gen = node.multi_waypoint_nav_generator()
    assert next(gen) == next(gen) == (0, 0)
    assert not node.nav_context.get("waypoint_recovery_pending")
    node.gps_update_sequence += 1
    assert next(gen) == (0, 0)
    assert node.nav_context["waypoint_projection_pending"]
    assert next(gen) == (0, 0)
    assert node.nav_context["recovery_leg"]["target"] == pytest.approx((0, 2))
    assert next(gen) == (15.6, -15.6)
    node.current_gps = (0.04, 2)
    node._boundary_chassis_stopped.return_value = False
    assert next(gen) == (0, 0)
    node._boundary_chassis_stopped.return_value = True
    for seq in (3, 3, 4):
        node.gps_update_sequence = seq
        assert next(gen) == (0, 0)
        assert node.nav_context["waypoint_recovery_active"]
    node.gps_update_sequence = 5
    assert next(gen) == (0, 0)
    assert not node.nav_context["waypoint_recovery_active"]
    assert node.nav_context["recovery_leg"] is None
    assert node.nav_context["target_waypoint"] == (0, 7, 0)
    node.stanley_steering_control.assert_not_called()

@pytest.mark.parametrize("bearing,expected_sign", [(0, -1), (180, 1)])
def test_low_clearance_uses_mirrored_wheels_and_gate_cannot_replace_leg(bearing, expected_sign):
    node, _ = _make_node()
    node.enable_geofence = True
    node.geofence_payload = {"areas": [{"boundary_utm": [(-1, -1), (1, -1), (1, 1), (-1, 1)]}]}
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.current_gps = (0, 0)
    node.waypoints = [(0, 0, 0), (0, 0.8 * -expected_sign, 0)]
    node.nav_context["target_waypoint"] = node.waypoints[1]
    node.stanley_path_start = (0, 0)
    node.imu_yaw = 0
    node.calculate_bearing.return_value = bearing
    node.last_io_time = 10.0
    node._boundary_blocks_motion = Mock(return_value=False)
    target = node.waypoints[1][:2]
    assert node._start_waypoint_low_clearance_recovery((0, 0), target, *target[::-1], 0.8)
    node._auto_heading_gate_path_alignment_pending = True
    assert node._start_auto_heading_gate_path_alignment()
    assert not node._auto_heading_gate_path_alignment_pending
    left, right = next(node.multi_waypoint_nav_generator())
    assert left * expected_sign > 0
    assert left == -right
    assert not node.brush_active

def test_reverse_preview_blocks_both_chassis_protocols():
    node, ns = _make_node()
    class Command:
        RUN = 1

    ns.update(Vector3=SimpleNamespace, RtkMotionCommand=Command)
    node.get_clock = Mock()
    node.motor_speed_pub = Mock()
    node.motion_command_pub = Mock()
    node._boundary_motion_inhibited = Mock(return_value=False)
    node._boundary_blocks_motion = Mock(return_value=False)
    node._get_motion_brush_speed = Mock(return_value=0.0)
    node._motion_brush_action = Mock(return_value=0)
    node._boundary_stop_stamp_ns = None
    node._rtk_motion_hold = False
    node._rtk_motion_stale = Mock(return_value=False)
    node.enable_geofence = True
    node.nav_context["waypoint_recovery_active"] = True
    node.latlon_to_utm = lambda lat, lon: (lon * 111320, lat * 111320)
    node.imu_yaw = 0
    node.current_gps = (0, 0.001 / 111320)
    node.geofence_payload = {"areas": [{"boundary_utm": [(-1, 0), (1, 0), (1, 1), (-1, 1)]}]}
    ns["Navigation"]._publish_motor_speed(node, 15.6, -15.6)
    legacy = node.motor_speed_pub.publish.call_args.args[0]
    mixed = node.motion_command_pub.publish.call_args.args[0]
    assert (legacy.x, legacy.y, mixed.left_rpm, mixed.right_rpm) == (0, 0, 0, 0)
    node._boundary_blocks_motion.assert_called_once_with("BACKWARD")

@pytest.mark.parametrize("lon,lat,yaw,direct", [
    (111.4709336, 35.6822432, 1.6, False),
    (111.4711346, 35.6828339, 6.3, False),
    (111.4711362, 35.6828464, 7.9, True),
])
def test_010_field_positions_rejoin_within_fence(lon, lat, yaw, direct):
    """日志抽样，理想无滑移步进验证回线方向、围栏和接入点。"""
    import json
    from test_segment_direction_recovery import make_node

    node, ns = _make_node()
    geometry, _ = make_node()
    node.latlon_to_utm = geometry.latlon_to_utm
    node.calculate_bearing = geometry.calculate_bearing
    path = SOURCE_PATH.parent / "cleaning_path" / "010-test.txt"
    node.geofence_payload = json.loads(path.with_suffix(".fence.json").read_text(encoding="utf8"))
    node.enable_geofence = True
    node.waypoints = [tuple(map(float, line.split(",")[1:4]))
                      for line in path.read_text(encoding="utf8").splitlines() if line[:1].isdigit()]
    index = 28 if lat < 35.6823 else 34
    node.current_waypoint_idx = index
    node.stanley_path_start = node.waypoints[index - 1][:2]
    node.current_gps = (lon, lat)
    node.imu_yaw = yaw
    node.nav_context.update(waypoint_projection_pending=True, target_waypoint=node.waypoints[index])
    start = node.latlon_to_utm(lat, lon)
    end = node.latlon_to_utm(*node.waypoints[index][:2][::-1])
    plan = node._segment_recovery_plan(start, end)
    assert plan and (len(plan) == 2) == direct
    target = utm_to_latlon(plan[1], node.geofence_payload["utm_zone"])[::-1]
    assert node._select_waypoint_recovery_leg(lat, lon, *target[::-1])
    for _ in range(300):
        current = node.latlon_to_utm(*node.current_gps[::-1])
        if math.dist(current, plan[1]) < ns["RTK_WAYPOINT_TOLERANCE"]:
            break
        left, right = node._recovery_leg_speed(node.current_gps, target)
        assert node._recovery_motion_allowed(left, right)
        if left == right and left:
            node.imu_yaw = node.normalize_angle(node.imu_yaw - math.copysign(1, left))
        elif right != left:
            node.current_gps = ns["offset_latlon_by_heading"](
                *node.current_gps, node.imu_yaw, right * ns["WHEEL_RPM_TO_MPS"] * 0.1
            )
        node.gps_update_sequence += 1
    else:
        pytest.fail("未在模拟步数内回到接入点")

def test_large_offset_without_safe_segment_stops_before_turn():
    node, _ = _make_node()
    node.enable_geofence = True
    node.geofence_payload = {"areas": []}
    node.calculate_lateral_error.return_value = 1.2
    node._pause_geofence_recovery_path_blocked = Mock()
    node.stanley_steering_control = Mock()
    gen = node.multi_waypoint_nav_generator()
    assert next(gen) == (0, 0)
    assert next(gen) == (0, 0)
    node._pause_geofence_recovery_path_blocked.assert_called_once_with(
        "waypoint_recovery_outside_allowed_region"
    )
    node.stanley_steering_control.assert_not_called()
    assert not node.nav_context.get("waypoint_recovery_active")
