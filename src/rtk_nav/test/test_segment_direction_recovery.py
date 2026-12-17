import ast
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Dict, Generator, List, Optional, Tuple

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from rtk_nav.navigation_position_safety import ArrivalConfirmation, PositionJumpGuard


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def load_navigation():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    method_names = {
        "normalize_angle", "latlon_to_utm", "calculate_path_bearing",
        "calculate_bearing", "get_path_heading", "_get_resume_path_direction",
        "_is_bridge_area_name", "_is_bridge_entry_waypoint",
        "_bridge_arrival_tolerance", "get_cleaning_area_for_waypoint",
        "_select_bridge_drive_direction", "_is_bridge_approach_waypoint",
        "_get_bridge_approach_bearing", "_get_waypoint_calibration_heading",
        "_get_effective_path_heading", "_ensure_bridge_entry_direction",
        "_resolve_waypoint_control_heading",
        "_reset_waypoint_tracking", "_release_waypoint_recovery_brush_hold",
        "_should_recover_slip_by_target_bearing", "_start_slope_heading_recovery",
        "multi_waypoint_nav_generator", "_start_auto_heading_gate_path_alignment",
        "_confirm_waypoint_arrival",
        "move_to_first_waypoint",
    }
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    body = [item for item in tree.body if isinstance(item, ast.Assign)]
    body += [item for item in tree.body if isinstance(item, ast.AnnAssign)]
    body += [
        item for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name in {"NavState", "ControlMode", "CalibOrigin"}
    ]
    body += [
        item for item in tree.body
        if isinstance(item, ast.FunctionDef)
        and item.name == "select_geofence_recovery_heading"
    ]
    body.append(ast.ClassDef(
        name="Navigation", bases=[], keywords=[], decorator_list=[],
        body=[
            item for item in node_class.body
            if isinstance(item, ast.FunctionDef) and item.name in method_names
        ],
    ))
    namespace = {
        "CalibrationResult": SimpleNamespace(QUALITY_LOSS=object()),
        "math": math, "time": SimpleNamespace(monotonic=lambda: 10.0),
        "Dict": Dict, "Generator": Generator, "List": List,
        "Optional": Optional, "Tuple": Tuple,
        "rclpy": SimpleNamespace(ok=lambda: True),
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


def make_node():
    namespace = load_navigation()
    node = namespace["Navigation"]()
    node.waypoints = [(120.0, 30.0, 0.0), (120.00001, 30.0, 90.0)]
    node.waypoint_areas = ["", ""]
    node.current_waypoint_idx = 1
    node.current_gps = (120.0, 30.000001)
    node.imu_yaw = 88.5
    node.imu_calibration_offset = 0.0
    node.stanley_path_start = None
    node.stanley_path_direction = -6.269
    node.cross_file_last_waypoint = None
    node.last_waypoint_cache = (119.0, 29.0, 0.0)
    node.heading_abnormal_start_time = None
    node.heading_timed_out = False
    node.brush_active = False
    node.boundary_correct_locked = False
    node.enable_geofence = False
    node.blocked_directions = set()
    node._arrival_confirmation = ArrivalConfirmation()
    node._position_guard = PositionJumpGuard()
    node._position_sample_trusted = True
    node.gps_update_sequence = 1
    node.current_control_mode = namespace["ControlMode"].AUTO_CLEANING
    node._auto_heading_gate_path_alignment_pending = True
    node.nav_context = {
        "nav_state": namespace["NavState"].WAYPOINT_MOVE,
        "target_waypoint": node.waypoints[1],
        "last_distance": 0.0,
    }
    node.get_logger = lambda: SimpleNamespace(
        info=lambda *_: None, warn=lambda *_: None, error=lambda *_: None,
    )
    node.check_and_control_brush = lambda: None
    node.calc_distance_to_waypoint = lambda *_: 1.0
    node.check_control_mode = lambda: False
    node._update_post_calib_bearing_hold = lambda *_: False
    node.publish_nav_state = lambda *_: None
    node.publish_stop_speed = lambda: None
    def publish_stopped(left, right, **kwargs):
        assert (left, right) == (0, 0)
        node.publish_stop_speed()

    node._publish_motor_speed = publish_stopped
    node._clear_edge_turn_brush_reverse_hold = lambda: None
    node._evaluate_edge_turn_brush_off = lambda heading: False
    node._use_calibration_position_correction = lambda *_: False
    node.start_heading_recalibration = lambda direction, *_: node.nav_context.update(
        calib_target_heading=direction, calibration_active=True,
    )
    return node, namespace


def test_resume_close_to_target_keeps_cached_incoming_segment():
    node, _ = make_node()
    target = node.waypoints[1]
    node.stanley_path_start = node.waypoints[0][:2]
    node.stanley_path_direction = -159.7
    node.current_waypoint_idx = 1
    node.calc_distance_to_waypoint = lambda *_: 0.15

    heading = node._get_resume_path_direction(target)

    assert heading == pytest.approx(-159.7)


@pytest.mark.parametrize("cross_file", [False, True])
def test_resume_near_waypoint_32_rebuilds_incoming_segment(cross_file):
    node, _ = make_node()
    previous = (111.47095527, 35.68267577, 5.08)
    target = (111.47095616, 35.68268385, 275.12)
    node.current_gps = (111.4709548, 35.6826832)
    node.waypoints = [target] if cross_file else [previous, target]
    node.current_waypoint_idx = len(node.waypoints) - 1
    node.cross_file_last_waypoint = previous if cross_file else None
    node.stanley_path_start = node.stanley_path_direction = None
    node.calc_distance_to_waypoint = lambda *_: 0.14
    assert node._get_resume_path_direction(target) == pytest.approx(4.9, abs=0.15)


def test_bridge_close_approach_uses_segment_and_arrival_uses_calibration_heading():
    node, _ = make_node()
    node.get_cleaning_area_for_waypoint = lambda: "bridge-2-16-128-129-end"
    target = node.waypoints[1]
    node.nav_context["target_waypoint"] = target
    node.stanley_path_direction = -159.7

    approach_heading = node._resolve_waypoint_control_heading(-159.7, 0.5)
    assert approach_heading == pytest.approx(-159.7)

    # 0.10~0.20m 仍在进入航点的航段上，不得提前切到下一段航向；
    # 否则会在航点前转约110°再被拉回，形成反复校准。
    assert node._resolve_waypoint_control_heading(
        -159.7, 0.15
    ) == pytest.approx(-159.7)

    expected_calib = node._get_waypoint_calibration_heading(
        node.waypoints[1], node.current_waypoint_idx
    )
    assert node._resolve_waypoint_control_heading(-159.7, 0.09) == pytest.approx(
        expected_calib
    )
    # 一旦固定，距离/航段变化时复用缓存，避免同一航点反复切换方向。
    node.waypoints[1] = (120.0, 30.0, 45.0)
    assert node._resolve_waypoint_control_heading(-159.7, 0.09) == pytest.approx(
        expected_calib
    )


def test_bridge_close_approach_does_not_rotate_to_waypoint_heading():
    node, _ = make_node()
    node.get_cleaning_area_for_waypoint = lambda: "bridge-16-15-mid"
    target = (111.47115317, 35.6828256, 4.83)
    node.nav_context["target_waypoint"] = target
    node.current_gps = (111.4711581, 35.6828250)
    node.stanley_path_direction = -85.3

    heading = node._resolve_waypoint_control_heading(-85.3, 0.45)
    assert heading == pytest.approx(-85.3)
    # 到达前不得切到航点校准航向，否则会触发90°原地旋转。
    assert abs(node.normalize_angle(heading - 4.83)) > 45.0


def test_non_bridge_close_control_heading_keeps_path_direction():
    node, _ = make_node()
    node.get_cleaning_area_for_waypoint = lambda: "clearing"

    heading = node._resolve_waypoint_control_heading(-159.7, 0.5)

    assert heading == pytest.approx(-159.7)


def test_bridge_far_control_heading_keeps_path_direction():
    node, _ = make_node()
    node.get_cleaning_area_for_waypoint = lambda: "bridge-2-16-128-129-end"
    node.nav_context["target_waypoint"] = node.waypoints[1]

    heading = node._resolve_waypoint_control_heading(-159.7, 2.0)

    assert heading == pytest.approx(-159.7)


def test_resume_after_switch_does_not_rotate_back_to_previous_segment():
    node, namespace = make_node()

    assert next(node.multi_waypoint_nav_generator(resume=True)) == (0.0, 0.0)

    assert not node.nav_context.get("calibration_active", False)
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE


def test_auto_gate_alignment_after_switch_uses_new_segment_direction():
    node, namespace = make_node()

    assert node._start_auto_heading_gate_path_alignment()

    assert 91.0 < node.nav_context["calib_target_heading"] < 92.0
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_CALIB


def test_resume_retains_valid_segment_heading_when_robot_is_off_path():
    node, _ = make_node()
    node.stanley_path_start = node.waypoints[0][:2]
    node.stanley_path_direction = 88.5
    node.current_gps = (120.000009, 30.00001)

    assert next(node.multi_waypoint_nav_generator(resume=True)) == (0.0, 0.0)

    assert not node.nav_context.get("calibration_active", False)


@pytest.mark.parametrize(
    ("imu_yaw", "waypoint_areas", "backward"),
    [
        pytest.param(20.0, None, False, id="forward"),
        pytest.param(
            200.0, ["cleaning", "bridge-2-3"], True, id="bridge-backward"
        ),
    ],
)
def test_waypoint_recalibration_targets_effective_path_heading(
    imu_yaw, waypoint_areas, backward
):
    node, _ = make_node()
    node.imu_yaw = imu_yaw
    node.last_waypoint_cache = node.waypoints[0]
    if waypoint_areas is not None:
        node.waypoint_areas = waypoint_areas
    node.check_control_mode = lambda: True
    node.get_target_waypoint = lambda index: node.waypoints[index]
    node.calc_distance_to_waypoint = lambda *_: 2.0
    node._get_projection_ratio = lambda *_: 0.0
    node._waypoint_initial_recovery_needed = lambda *_: False
    node._record_waypoint_overshoot = lambda *_: False
    node.calculate_lateral_error = lambda *_: 0.0
    node._speed_for_lateral_error_growth = lambda speed, *_: speed

    path_direction = node.calculate_path_bearing(
        node.last_waypoint_cache[0], node.last_waypoint_cache[1],
        node.waypoints[1][0], node.waypoints[1][1],
    )
    if backward:
        assert node._ensure_bridge_entry_direction(path_direction) == "BACKWARD"
    control_heading = (
        node.normalize_angle(imu_yaw + 180.0) if backward else imu_yaw
    )
    assert abs(node.normalize_angle(path_direction - control_heading)) > 15.0

    recorded_targets = []
    node.start_heading_recalibration = (
        lambda target, *_: recorded_targets.append(target)
    )

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    expected_target = (
        node.normalize_angle(path_direction + 180.0)
        if backward else path_direction
    )
    assert recorded_targets == [pytest.approx(expected_target)]


def test_completed_turn_invalidates_both_path_cache_fields_before_next_tick():
    node, namespace = make_node()
    node.waypoints.append((120.00001, 30.00001, 0.0))
    node.calc_distance_to_waypoint = lambda *_: 0.04
    node.stanley_path_start = node.waypoints[0][:2]
    node.stanley_path_direction = 88.5
    node.check_control_mode = lambda: True
    node.get_target_waypoint = lambda index: node.waypoints[index]
    node._is_calibration_boundary_active = lambda: False
    node._reset_boundary_cycle_tracking = lambda: None
    node._persist_progress = lambda: None
    node._clear_retreat_context = lambda: None

    def completed_calibration():
        if False:
            yield
        return True

    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_CALIB,
        calib_generator=completed_calibration(),
    )

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    assert node.current_waypoint_idx == 2
    assert node.stanley_path_start is None
    assert node.stanley_path_direction is None
    assert node.nav_context["target_waypoint"] == node.waypoints[2]


@pytest.mark.parametrize("cross_file", [False, True])
def test_first_point_resume_uses_cross_file_anchor_or_current_position(cross_file):
    node, _ = make_node()
    node.current_waypoint_idx = 0
    node.waypoints = [(120.00001, 30.0, 90.0)]
    node.current_gps = (120.0, 30.0)
    node.nav_context["target_waypoint"] = node.waypoints[0]
    if cross_file:
        node.current_gps = (120.00001, 29.99999)
        node.cross_file_last_waypoint = (120.0, 30.0, 90.0)

    assert node._start_auto_heading_gate_path_alignment()

    assert 91.0 < node.nav_context["calib_target_heading"] < 92.0


def test_bridge_entry_is_only_the_first_waypoint_of_a_bridge_area():
    node, _ = make_node()
    node.waypoint_areas = ["cleaning", "bridge-2-3", "bridge-2-3", "cleaning"]

    assert node._is_bridge_area_name(" bridge-2-3 ")
    assert not node._is_bridge_area_name("cleaning")
    assert node._is_bridge_entry_waypoint(1)
    assert not node._is_bridge_entry_waypoint(2)
    assert not node._is_bridge_entry_waypoint(3)


def test_cleaning_endpoint_calibrates_for_reverse_bridge_approach():
    node, _ = make_node()
    node.waypoints = [
        (120.0, 30.0, 180.0),
        (120.00001, 30.0, 180.0),
    ]
    node.waypoint_areas = ["cleaning", "bridge-2-3"]
    node.current_waypoint_idx = 0
    node.imu_yaw = 200.0

    target_heading = node._get_waypoint_calibration_heading(node.waypoints[0])

    assert node.nav_context["bridge_entry_direction"] == "BACKWARD"
    assert target_heading == pytest.approx(-88.5, abs=0.1)


def test_reverse_direction_survives_tracking_reset_at_bridge_entry():
    node, _ = make_node()
    node.waypoints = [
        (120.0, 30.0, 180.0),
        (120.00001, 30.0, 180.0),
        (120.00002, 30.0, 180.0),
    ]
    node.waypoint_areas = ["cleaning", "bridge-2-3", "bridge-2-3"]
    node.current_waypoint_idx = 1
    node.nav_context["bridge_entry_direction"] = "BACKWARD"

    node._reset_waypoint_tracking()

    assert node.nav_context["bridge_entry_direction"] == "BACKWARD"


def test_bridge_approach_direction_stays_locked_during_calibration_retry():
    node, _ = make_node()
    node.waypoints = [
        (120.0, 30.0, 180.0),
        (120.00001, 30.0, 180.0),
    ]
    node.waypoint_areas = ["cleaning", "bridge-2-3"]
    node.current_waypoint_idx = 0
    node.imu_yaw = 200.0
    node._get_waypoint_calibration_heading(node.waypoints[0])

    node.imu_yaw = 20.0
    target_heading = node._get_waypoint_calibration_heading(node.waypoints[0])

    assert node.nav_context["bridge_entry_direction"] == "BACKWARD"
    assert target_heading == pytest.approx(-88.5, abs=0.1)


@pytest.mark.parametrize(
    ("imu_yaw", "path_bearing", "expected"),
    [
        (90.0, 0.0, "FORWARD"),
        (180.0, 0.0, "BACKWARD"),
    ],
)
def test_bridge_entry_uses_reverse_only_when_forward_turn_exceeds_90_degrees(
    imu_yaw, path_bearing, expected
):
    node, _ = make_node()
    node.imu_yaw = imu_yaw

    assert node._select_bridge_drive_direction(path_bearing) == expected
