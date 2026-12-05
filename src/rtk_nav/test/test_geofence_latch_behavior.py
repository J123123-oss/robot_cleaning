import ast
import math
import sys
from typing import Optional
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest

SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
sys.path.insert(0, str(Path(__file__).parents[1]))
from rtk_nav.geofence_geometry import point_allowed_with_clearance


def _load_methods(*names):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "RTKNavControlNode"
    )
    methods = [
        node for node in node_class.body
        if isinstance(node, ast.FunctionDef) and node.name in names
    ]
    constants = [
        node for node in tree.body
        if isinstance(node, ast.Assign)
        and any(
            isinstance(target, ast.Name)
            and target.id in {
                "GEOFENCE_PATH_MAX_RETRIES",
                "GEOFENCE_PATH_RETRY_DELAY_SEC",
                "GEOFENCE_PATH_BLOCKED_PAUSE_REASON",
                "GEOFENCE_PATH_BLOCKED_RETRY_SEC",
                "GEOFENCE_PATH_BLOCKED_RETRY_DELAYS_SEC",
                "GEOFENCE_PATH_BLOCKED_RETRY_MAX",
                "GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS",
                "GEOFENCE_AUTO_RECOVERY_DELAY_SEC",
                "GEOFENCE_AUTO_RECOVERY_MAX_WAIT_SEC",
                "GEOFENCE_AUTO_RECOVERY_REQUEST_RETRY_SEC",
                "GEOFENCE_AUTO_RECOVERY_PROGRESS_RESET_M",
                "ERROR_GEOFENCE_OUTSIDE",
                "BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M",
                "POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG",
                "GEOFENCE_PATH_BLOCKED_REASONS",
            }
            for target in node.targets
        )
    ]
    namespace = {
        "math": math,
        "time": SimpleNamespace(monotonic=lambda: 10.0),
        "NavState": SimpleNamespace(PAUSE="PAUSE", WAYPOINT_MOVE="WAYPOINT_MOVE"),
        "ControlMode": SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING"),
        "String": lambda: SimpleNamespace(data=""),
        "Int16": lambda: SimpleNamespace(data=0),
        "Optional": Optional,
        "point_allowed_with_clearance": point_allowed_with_clearance,
    }
    exec(compile(ast.Module(body=[*constants, *methods], type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace


def test_geofence_outside_count_consumes_each_position_sample_once():
    namespace = _load_methods("enforce_geofence")
    node = SimpleNamespace(
        enable_geofence=True,
        geofence_latched=False,
        geofence_payload={"areas": []},
        rtk_solution_ready=True,
        current_gps=(1.0, 2.0),
        _position_sample_trusted=True,
        _position_trusted_time=10.0,
        _fallback_age=lambda now, stamp: now - stamp,
        gps_update_sequence=10,
        geofence_last_checked_sequence=None,
        geofence_outside_count=0,
        geofence_confirm_frames=3,
        check_geofence_position=Mock(return_value=False),
        publish_stop_speed=Mock(),
        trip_geofence_stop=Mock(),
        get_logger=Mock(),
    )

    assert namespace["enforce_geofence"](node) is True
    assert node.geofence_outside_count == 1
    assert namespace["enforce_geofence"](node) is True
    assert node.geofence_outside_count == 1
    assert node.trip_geofence_stop.call_count == 0

    node.gps_update_sequence = 11
    namespace["enforce_geofence"](node)
    assert node.geofence_outside_count == 2
    node.gps_update_sequence = 12
    namespace["enforce_geofence"](node)
    node.trip_geofence_stop.assert_called_once_with("outside_allowed_region")


def test_candidate_recovery_path_failure_retries_before_latching():
    namespace = _load_methods("_pause_geofence_recovery_path_blocked")
    node = SimpleNamespace(
        geofence_latched=False,
        nav_running=True,
        multi_waypoint_generator=object(),
        nav_context={
            "nav_state": "WAYPOINT_MOVE",
            "pause_reason": None,
            "pre_pause_state": None,
            "brush_active": False,
        },
        brush_active=False,
        trip_geofence_stop=Mock(),
        publish_stop_speed=Mock(),
        publish_nav_state=Mock(),
        get_logger=Mock(),
        _reset_heading_abnormal_tracking=lambda: None,
    )

    assert namespace["_pause_geofence_recovery_path_blocked"](
        node, "waypoint_recovery_outside_allowed_region"
    ) is True
    assert node.geofence_latched is False
    assert node.nav_context["pause_reason"] == "geofence_recovery_path_blocked"
    assert node.nav_context["geofence_path_retry_count"] == 1
    assert node.trip_geofence_stop.call_count == 0

    assert namespace["_pause_geofence_recovery_path_blocked"](
        node, "waypoint_recovery_outside_allowed_region"
    ) is True
    assert node.nav_context["geofence_path_retry_count"] == 2
    assert node.trip_geofence_stop.call_count == 0

    assert namespace["_pause_geofence_recovery_path_blocked"](
        node, "waypoint_recovery_outside_allowed_region"
    ) is True
    assert namespace["_pause_geofence_recovery_path_blocked"](
        node, "waypoint_recovery_outside_allowed_region"
    ) is False
    node.trip_geofence_stop.assert_called_once_with(
        "waypoint_recovery_outside_allowed_region"
    )


def test_blocked_path_inside_allowed_region_stays_auto_paused_without_1024():
    namespace = _load_methods("_pause_geofence_recovery_path_blocked")
    node = SimpleNamespace(
        geofence_latched=False,
        nav_running=True,
        multi_waypoint_generator=object(),
        nav_context={
            "nav_state": "WAYPOINT_MOVE",
            "pause_reason": None,
            "pre_pause_state": None,
            "brush_active": False,
            "geofence_path_blocked_terminal": False,
        },
        brush_active=False,
        trip_geofence_stop=Mock(),
        publish_stop_speed=Mock(),
        publish_nav_state=Mock(),
        get_logger=Mock(),
        _geofence_position_inside_allowed_region=lambda: True,
        _geofence_blocked_geometry_key=lambda: ("blocked-key",),
        _reset_heading_abnormal_tracking=lambda: None,
    )

    for _ in range(4):
        result = namespace["_pause_geofence_recovery_path_blocked"](
            node, "post_calib_lateral_recovery_outside_allowed_region"
        )

    assert result is False
    assert node.trip_geofence_stop.call_count == 0
    assert node.nav_context["geofence_path_blocked_terminal"] is True
    assert node.nav_context["geofence_path_blocked_geometry_key"] == (
        "blocked-key",
    )
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["pause_reason"] == "geofence_recovery_path_blocked"


def test_path_retry_holds_until_blocked_geometry_changes():
    namespace = _load_methods("_service_geofence_path_retry")
    node = SimpleNamespace(
        nav_context={
            "pause_reason": "geofence_recovery_path_blocked",
            "geofence_path_blocked_terminal": False,
            "geofence_path_retry_until": 0.0,
            "geofence_path_retry_count": 1,
            "geofence_path_blocked_geometry_key": ("same",),
            "geofence_path_blocked_wait_log_time": 0.0,
            "pre_pause_state": "WAYPOINT_MOVE",
            "nav_state": "PAUSE",
        },
        publish_stop_speed=Mock(),
        multi_waypoint_generator=object(),
        nav_running=True,
        get_logger=Mock(),
        _geofence_blocked_geometry_key=lambda: ("same",),
        _motion_resume_gate=Mock(return_value="calibrate"),
        _gate_resume_or_start_calibration=Mock(return_value=True),
        _reset_heading_abnormal_tracking=lambda: None,
    )

    assert namespace["_service_geofence_path_retry"](node, 20.0) is True
    node.publish_stop_speed.assert_called()
    node._motion_resume_gate.assert_not_called()
    node._gate_resume_or_start_calibration.assert_not_called()
    assert node.nav_context["pause_reason"] == "geofence_recovery_path_blocked"

    # 人工移动后几何key变化，恢复原有门控与重规划流程。
    node._geofence_blocked_geometry_key = lambda: ("moved",)
    node._motion_resume_gate = Mock(return_value="ok")
    assert namespace["_service_geofence_path_retry"](node, 30.0) is False
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"


def test_recovery_path_reasons_use_recoverable_pause_path():
    source = SOURCE.read_text(encoding="utf-8")
    for reason in (
        "waypoint_recovery_outside_allowed_region",
        "slope_recovery_outside_allowed_region",
        "post_calib_lateral_recovery_outside_allowed_region",
    ):
        assert source.count(f'"{reason}"') >= 1
    assert "_pause_geofence_recovery_path_blocked" in source


def test_real_outside_stop_reenters_auto_recovery_without_forcing_hold():
    source = SOURCE.read_text(encoding="utf-8")
    assert 'reason == "outside_allowed_region"' in source
    assert "_begin_geofence_recovery(auto_trigger=True, reason=reason)" in source


def test_geofence_route_uses_a_safe_intermediate_in_concave_union():
    from rtk_nav.geofence_geometry import (
        find_safe_path,
        segment_allowed_by_payload,
        segment_allowed_with_clearance,
    )

    fence = {
        "areas": [
            {"boundary_utm": [[0, 0], [1, 0], [1, 2], [0, 2]]},
            {"boundary_utm": [[1, 1], [3, 1], [3, 2], [1, 2]]},
        ],
        "bridges": [],
    }

    path = find_safe_path((0.5, 0.5), (2.5, 1.5), fence, clearance_m=0.05)

    assert path is not None
    assert len(path) > 2
    assert all(
        segment_allowed_with_clearance(start, end, fence, 0.05)
        for start, end in zip(path, path[1:])
    )


def test_utm_zone_letter_s_is_northern_for_intermediate_waypoints():
    from rtk_nav.geofence_geometry import utm_to_latlon

    lat, lon = utm_to_latlon((542681.2234, 3948871.0980), (49, "S"))

    assert lat == pytest.approx(35.6833, abs=0.001)
    assert lon == pytest.approx(111.4713, abs=0.001)


def test_route_search_keeps_clearance_from_fence_edges():
    from rtk_nav.geofence_geometry import find_safe_path

    fence = {
        "areas": [{"boundary_utm": [[0, 0], [10, 0], [10, 10], [0, 10]]}],
        "bridges": [],
    }

    assert find_safe_path((0.1, 5), (9.9, 5), fence, clearance_m=0.2) is None
    path = find_safe_path((0.3, 5), (9.7, 5), fence, clearance_m=0.2)

    assert path == [(0.3, 5), (9.7, 5)]


def test_fence_stop_can_rearm_auto_without_manual_command():
    namespace = _load_methods(
        "_schedule_geofence_auto_recovery",
        "_service_geofence_auto_recovery",
    )
    node = SimpleNamespace(
        geofence_latched=True,
        geofence_payload={"areas": [{}]},
        waypoints=[(1.0, 2.0, 0.0)],
        current_control_mode="NORMAL",
        last_state="HOLD",
        nav_context={
            "geofence_auto_recovery_attempts": 0,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_due": 0.0,
            "geofence_auto_recovery_started": None,
            "geofence_auto_recovery_request_sent": False,
        },
        geofence_auto_recovery_request_pub=Mock(),
        _boundary_chassis_stopped=Mock(return_value=True),
        publish_stop_speed=Mock(),
        get_logger=Mock(),
    )

    namespace["_schedule_geofence_auto_recovery"](
        node, "outside_allowed_region", now=10.0
    )
    assert node.nav_context["geofence_auto_recovery_pending"] is True

    assert namespace["_service_geofence_auto_recovery"](node, 10.5) is True
    node.geofence_auto_recovery_request_pub.publish.assert_not_called()

    assert namespace["_service_geofence_auto_recovery"](node, 11.1) is True
    message = node.geofence_auto_recovery_request_pub.publish.call_args.args[0]
    assert message.data == "AUTO_CLEANING"
    assert node.nav_context["geofence_auto_recovery_attempts"] == 1


def test_fence_auto_recovery_is_bounded():
    namespace = _load_methods("_schedule_geofence_auto_recovery")
    node = SimpleNamespace(
        geofence_latched=True,
        nav_context={
            "geofence_auto_recovery_attempts": 3,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_due": 0.0,
        },
        keyboard_control_pub=Mock(),
        publish_stop_speed=Mock(),
        get_logger=Mock(),
    )

    namespace["_schedule_geofence_auto_recovery"](
        node, "outside_allowed_region", now=10.0
    )

    assert node.nav_context["geofence_auto_recovery_pending"] is False
    hold_message = node.keyboard_control_pub.publish.call_args.args[0]
    assert hold_message.data == "h"


def test_auto_recovery_waits_for_hardware_stop_feedback():
    namespace = _load_methods(
        "_schedule_geofence_auto_recovery",
        "_service_geofence_auto_recovery",
    )
    node = SimpleNamespace(
        geofence_latched=True,
        geofence_payload={"areas": [{}]},
        waypoints=[(1.0, 2.0, 0.0)],
        current_control_mode="NORMAL",
        last_state="HOLD",
        web_control_active=False,
        rc_control=False,
        nav_context={
            "geofence_auto_recovery_attempts": 0,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_due": 10.0,
            "geofence_auto_recovery_started": 10.0,
            "geofence_auto_recovery_request_sent": False,
            "geofence_auto_recovery_request_last_sent": 0.0,
        },
        geofence_auto_recovery_request_pub=Mock(),
        _boundary_chassis_stopped=Mock(return_value=False),
        publish_stop_speed=Mock(),
        get_logger=Mock(),
    )

    namespace["_schedule_geofence_auto_recovery"](
        node, "outside_allowed_region", now=10.0
    )
    assert namespace["_service_geofence_auto_recovery"](node, 11.1) is True
    node.geofence_auto_recovery_request_pub.publish.assert_not_called()


def test_recovery_budget_resets_only_after_forward_progress_inside_fence():
    namespace = _load_methods(
        "_service_geofence_auto_recovery_progress",
        "_reset_geofence_auto_recovery_budget",
    )
    node = SimpleNamespace(
        geofence_latched=False,
        current_control_mode="AUTO_CLEANING",
        current_gps=(1.2, 0.0),
        gps_update_sequence=2,
        _position_sample_trusted=True,
        current_waypoint_idx=0,
        waypoints=[(2.0, 0.0, 0.0)],
        geofence_payload={
            "areas": [{
                "boundary_utm": [[-1, -1], [3, -1], [3, 1], [-1, 1]]
            }]
        },
        geofence_recovery_clearance_m=0.15,
        nav_context={
            "geofence_auto_recovery_attempts": 2,
            "geofence_auto_recovery_progress_origin": (0.0, 0.0),
            "geofence_auto_recovery_progress_sequence": 1,
            "geofence_auto_recovery_stop_issued": True,
            "geofence_auto_recovery_request_sent": True,
            "geofence_auto_recovery_request_last_sent": 5.0,
            "geofence_auto_recovery_exhausted_logged": True,
            "geofence_recovery_requires_motion": True,
        },
        latlon_to_utm=lambda lat, lon: (lon, lat),
        check_geofence_position=Mock(return_value=True),
        get_logger=Mock(),
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_service_geofence_auto_recovery_progress"](node)

    assert node.nav_context["geofence_auto_recovery_attempts"] == 0
    assert node.nav_context["geofence_auto_recovery_stop_issued"] is False
    assert node.nav_context["geofence_auto_recovery_request_sent"] is False
    assert node.nav_context["geofence_auto_recovery_exhausted_logged"] is False
    assert node.nav_context["geofence_recovery_requires_motion"] is False


def test_lateral_drift_does_not_reset_recovery_budget():
    namespace = _load_methods(
        "_service_geofence_auto_recovery_progress",
        "_reset_geofence_auto_recovery_budget",
    )
    node = SimpleNamespace(
        geofence_latched=False,
        current_control_mode="AUTO_CLEANING",
        current_gps=(0.0, 1.2),
        gps_update_sequence=2,
        _position_sample_trusted=True,
        current_waypoint_idx=0,
        waypoints=[(2.0, 0.0, 0.0)],
        geofence_payload={
            "areas": [{
                "boundary_utm": [[-1, -1], [3, -1], [3, 1], [-1, 1]]
            }]
        },
        geofence_recovery_clearance_m=0.15,
        nav_context={
            "geofence_auto_recovery_attempts": 2,
            "geofence_auto_recovery_progress_origin": (0.0, 0.0),
            "geofence_auto_recovery_progress_sequence": 1,
        },
        latlon_to_utm=lambda lat, lon: (lon, lat),
        check_geofence_position=Mock(return_value=True),
        get_logger=Mock(),
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_service_geofence_auto_recovery_progress"](node)

    assert node.nav_context["geofence_auto_recovery_attempts"] == 2


def test_lost_auto_recovery_request_is_retried_without_new_attempt():
    namespace = _load_methods("_service_geofence_auto_recovery")
    node = SimpleNamespace(
        geofence_latched=True,
        current_control_mode="NORMAL",
        last_state="HOLD",
        web_control_active=False,
        rc_control=False,
        nav_context={
            "geofence_auto_recovery_attempts": 1,
            "geofence_auto_recovery_pending": True,
            "geofence_auto_recovery_due": 0.0,
            "geofence_auto_recovery_started": 10.0,
            "geofence_auto_recovery_request_sent": True,
            "geofence_auto_recovery_request_last_sent": 10.0,
        },
        geofence_auto_recovery_request_pub=Mock(),
        _boundary_chassis_stopped=Mock(return_value=True),
        publish_stop_speed=Mock(),
        get_logger=Mock(),
    )

    namespace["_service_geofence_auto_recovery"](node, 11.1)

    node.geofence_auto_recovery_request_pub.publish.assert_called_once()
    assert node.nav_context["geofence_auto_recovery_attempts"] == 1


def test_exhausted_recovery_log_is_emitted_once_per_episode():
    namespace = _load_methods("_schedule_geofence_auto_recovery")
    node = SimpleNamespace(
        geofence_latched=True,
        nav_context={
            "geofence_auto_recovery_attempts": 3,
            "geofence_auto_recovery_pending": False,
        },
        keyboard_control_pub=Mock(),
        publish_stop_speed=Mock(),
        get_logger=Mock(),
    )

    for _ in range(5):
        assert namespace["_schedule_geofence_auto_recovery"](
            node, "outside_allowed_region", now=10.0
        ) is False

    assert node.get_logger().error.call_count == 1
    assert node.keyboard_control_pub.publish.call_count == 1
    assert node.nav_context["geofence_auto_recovery_exhausted_logged"] is True


def test_manual_auto_reentry_resets_recovery_budget():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = SimpleNamespace(
        geofence_latched=True,
        geofence_recovery_active=False,
        geofence_recovery=None,
        gps_update_sequence=5,
        brush_active=True,
        _arrival_confirmation=Mock(),
        publish_geofence_recovery_ready=Mock(),
        publish_stop_speed=Mock(),
        _auto_heading_gate_pending=False,
        get_logger=Mock(),
        nav_context={
            "geofence_auto_recovery_attempts": 3,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_started": 1.0,
            "geofence_auto_recovery_request_sent": False,
            "geofence_auto_recovery_request_last_sent": 0.0,
            "geofence_auto_recovery_exhausted_logged": True,
        },
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](node)

    assert node.geofence_recovery_active is True
    assert node.nav_context["geofence_auto_recovery_attempts"] == 0
    assert node.nav_context["geofence_auto_recovery_started"] is None
    assert node.nav_context["geofence_auto_recovery_exhausted_logged"] is False


def test_auto_reentry_keeps_recovery_budget():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = SimpleNamespace(
        geofence_latched=True,
        geofence_recovery_active=False,
        geofence_recovery=None,
        gps_update_sequence=5,
        brush_active=True,
        _arrival_confirmation=Mock(),
        publish_geofence_recovery_ready=Mock(),
        publish_stop_speed=Mock(),
        _auto_heading_gate_pending=False,
        get_logger=Mock(),
        nav_context={
            "geofence_auto_recovery_attempts": 2,
            "geofence_auto_recovery_pending": True,
            "geofence_auto_recovery_started": 1.0,
            "geofence_auto_recovery_request_sent": True,
            "geofence_auto_recovery_request_last_sent": 10.0,
        },
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](node)

    assert node.geofence_recovery_active is True
    assert node.nav_context["geofence_auto_recovery_attempts"] == 2
    assert node.nav_context["geofence_auto_recovery_request_sent"] is False


def test_begin_recovery_rejects_inflight_auto_after_budget_exhausted():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = SimpleNamespace(
        geofence_latched=True,
        geofence_recovery_active=False,
        geofence_recovery=None,
        gps_update_sequence=5,
        brush_active=True,
        _arrival_confirmation=Mock(),
        publish_geofence_recovery_ready=Mock(),
        publish_stop_speed=Mock(),
        keyboard_control_pub=Mock(),
        get_logger=Mock(),
        nav_context={
            "geofence_auto_recovery_attempts": 3,
            "geofence_auto_recovery_pending": True,
            "geofence_auto_recovery_started": 1.0,
            "geofence_auto_recovery_request_sent": True,
            "geofence_auto_recovery_request_last_sent": 10.0,
            "geofence_auto_recovery_terminal": True,
        },
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](node)

    assert node.geofence_recovery_active is False
    assert node.nav_context["geofence_auto_recovery_attempts"] == 3
    hold_message = node.keyboard_control_pub.publish.call_args.args[0]
    assert hold_message.data == "h"


def test_inside_recovery_clearance_requires_depth_inside_allowed_area():
    namespace = _load_methods("_geofence_position_inside_recovery_clearance")
    node = SimpleNamespace(
        geofence_payload={
            "areas": [{
                "boundary_utm": [[0, 0], [10, 0], [10, 10], [0, 10]]
            }]
        },
        current_gps=(5.0, 5.0),
        geofence_recovery_target_clearance_m=0.5,
        geofence_entry_pending=False,
        geofence_entry_payload=None,
        latlon_to_utm=lambda lat, lon: (lon, lat),
        _point_in_bridge_corridor=lambda point, payload, clearance: False,
    )

    assert namespace["_geofence_position_inside_recovery_clearance"](node) is True

    node.current_gps = (0.1, 5.0)
    assert namespace["_geofence_position_inside_recovery_clearance"](node) is False


def test_trip_inside_allowed_area_skips_auto_recovery_and_holds():
    namespace = _load_methods("trip_geofence_stop")
    node = SimpleNamespace(
        geofence_latched=False,
        geofence_recovery_active=False,
        geofence_recovery=None,
        _publish_geofence_recovery_active=Mock(),
        publish_geofence_recovery_ready=Mock(),
        nav_running=True,
        multi_waypoint_generator=object(),
        nav_context={
            "nav_state": "WAYPOINT_MOVE",
            "pause_reason": None,
            "pre_pause_state": None,
        },
        publish_stop_speed=Mock(),
        publish_nav_state=Mock(),
        current_control_mode="AUTO_CLEANING",
        keyboard_control_pub=Mock(),
        geofence_fault_pub=Mock(),
        get_logger=Mock(),
        _geofence_position_inside_recovery_clearance=Mock(return_value=True),
        _begin_geofence_recovery=Mock(),
        _schedule_geofence_auto_recovery=Mock(),
    )

    namespace["trip_geofence_stop"](
        node, "waypoint_recovery_outside_allowed_region"
    )

    assert node.geofence_latched is True
    assert node.nav_context["geofence_auto_recovery_terminal"] is True
    assert node.nav_context["geofence_auto_resume_allowed"] is False
    node._schedule_geofence_auto_recovery.assert_not_called()
    hold_message = node.keyboard_control_pub.publish.call_args.args[0]
    assert hold_message.data == "h"


def test_trip_outside_allowed_area_still_schedules_auto_recovery():
    namespace = _load_methods("trip_geofence_stop")
    node = SimpleNamespace(
        geofence_latched=False,
        geofence_recovery_active=False,
        geofence_recovery=None,
        _publish_geofence_recovery_active=Mock(),
        publish_geofence_recovery_ready=Mock(),
        nav_running=True,
        multi_waypoint_generator=object(),
        nav_context={
            "nav_state": "WAYPOINT_MOVE",
            "pause_reason": None,
            "pre_pause_state": None,
        },
        publish_stop_speed=Mock(),
        publish_nav_state=Mock(),
        current_control_mode="AUTO_CLEANING",
        keyboard_control_pub=Mock(),
        geofence_fault_pub=Mock(),
        get_logger=Mock(),
        _geofence_position_inside_recovery_clearance=Mock(return_value=False),
        _begin_geofence_recovery=Mock(),
        _schedule_geofence_auto_recovery=Mock(),
    )

    namespace["trip_geofence_stop"](node, "outside_allowed_region")

    assert node.geofence_latched is True
    assert "geofence_auto_recovery_terminal" not in node.nav_context
    node._begin_geofence_recovery.assert_called_once_with(
        auto_trigger=True, reason="outside_allowed_region"
    )


def _trip_node(nav_context=None):
    return SimpleNamespace(
        geofence_latched=True,
        geofence_recovery_active=False,
        geofence_recovery=None,
        _publish_geofence_recovery_active=Mock(),
        publish_geofence_recovery_ready=Mock(),
        nav_running=True,
        multi_waypoint_generator=object(),
        nav_context={
            "nav_state": "WAYPOINT_MOVE",
            "pause_reason": None,
            "pre_pause_state": None,
            **(nav_context or {}),
        },
        publish_stop_speed=Mock(),
        publish_nav_state=Mock(),
        current_control_mode="AUTO_CLEANING",
        keyboard_control_pub=Mock(),
        geofence_fault_pub=Mock(),
        get_logger=Mock(),
        _geofence_position_inside_recovery_clearance=Mock(return_value=False),
        _begin_geofence_recovery=Mock(),
        _schedule_geofence_auto_recovery=Mock(),
    )


def test_outside_trip_keeps_auto_for_each_recovery_attempt():
    namespace = _load_methods("trip_geofence_stop")
    node = _trip_node({"geofence_auto_recovery_attempts": 1})

    namespace["trip_geofence_stop"](node, "outside_allowed_region")

    assert node.nav_context["geofence_auto_resume_allowed"] is True
    node._begin_geofence_recovery.assert_called_once_with(
        auto_trigger=True, reason="outside_allowed_region"
    )
    node._schedule_geofence_auto_recovery.assert_not_called()
    node.keyboard_control_pub.publish.assert_not_called()


def test_outside_trip_holds_when_recovery_budget_exhausted():
    namespace = _load_methods("trip_geofence_stop")
    node = _trip_node({"geofence_auto_recovery_attempts": 3})

    namespace["trip_geofence_stop"](node, "outside_allowed_region")

    assert node.nav_context["geofence_auto_resume_allowed"] is False
    node._begin_geofence_recovery.assert_not_called()
    node._schedule_geofence_auto_recovery.assert_called_once_with(
        "outside_allowed_region"
    )
    hold_message = node.keyboard_control_pub.publish.call_args.args[0]
    assert hold_message.data == "h"


def test_begin_recovery_increments_attempts_and_skips_auto_heading_gate():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = SimpleNamespace(
        geofence_latched=True,
        geofence_recovery_active=False,
        geofence_recovery=None,
        gps_update_sequence=5,
        brush_active=True,
        _arrival_confirmation=Mock(),
        publish_geofence_recovery_ready=Mock(),
        publish_stop_speed=Mock(),
        keyboard_control_pub=Mock(),
        get_logger=Mock(),
        _auto_heading_gate_pending=True,
        _auto_heading_gate_start_time=1.0,
        nav_context={
            "geofence_auto_recovery_attempts": 1,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_request_sent": False,
            "geofence_auto_recovery_request_last_sent": 0.0,
        },
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](node, auto_trigger=True)

    assert node.geofence_recovery_active is True
    assert node.nav_context["geofence_auto_recovery_attempts"] == 2
    assert node._auto_heading_gate_pending is False


def _begin_node(inside_clearance):
    return SimpleNamespace(
        geofence_latched=True,
        geofence_recovery_active=False,
        geofence_recovery=None,
        gps_update_sequence=5,
        brush_active=True,
        _arrival_confirmation=Mock(),
        publish_geofence_recovery_ready=Mock(),
        publish_stop_speed=Mock(),
        keyboard_control_pub=Mock(),
        get_logger=Mock(),
        _auto_heading_gate_pending=False,
        _geofence_position_inside_recovery_clearance=Mock(
            return_value=inside_clearance
        ),
        nav_context={
            "geofence_auto_recovery_attempts": 0,
            "geofence_auto_recovery_request_sent": False,
            "geofence_auto_recovery_request_last_sent": 0.0,
        },
    )


def test_begin_recovery_requires_motion_when_started_outside():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = _begin_node(inside_clearance=False)
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](
        node, auto_trigger=True, reason="outside_allowed_region"
    )

    assert node.geofence_recovery["require_motion"] is True
    assert node.geofence_recovery["motion_confirmed"] is False


def test_begin_recovery_allows_confirm_when_already_safely_inside():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = _begin_node(inside_clearance=True)
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](
        node, auto_trigger=True, reason="outside_allowed_region"
    )

    assert node.geofence_recovery["require_motion"] is False


def test_retry_keeps_require_motion_from_nav_context():
    namespace = _load_methods(
        "_begin_geofence_recovery",
        "_reset_geofence_auto_recovery_budget",
    )
    node = _begin_node(inside_clearance=True)
    node.nav_context["geofence_recovery_requires_motion"] = True
    node.nav_context["geofence_auto_recovery_reason"] = (
        "recovery_motion_inhibited"
    )
    node._reset_geofence_auto_recovery_budget = MethodType(
        namespace["_reset_geofence_auto_recovery_budget"], node
    )

    namespace["_begin_geofence_recovery"](node, auto_trigger=True)

    assert node.geofence_recovery["require_motion"] is True


def test_path_blocked_terminal_retries_after_interval():
    namespace = _load_methods("_service_geofence_path_retry")
    node = SimpleNamespace(
        nav_context={
            "pause_reason": "geofence_recovery_path_blocked",
            "geofence_path_blocked_terminal": True,
            "geofence_path_blocked_next_retry": 20.0,
            "geofence_path_blocked_auto_retries": 1,
            "geofence_path_retry_count": 4,
            "geofence_path_blocked_reason": (
                "post_calib_lateral_recovery_outside_allowed_region"
            ),
            "pre_pause_state": "WAYPOINT_MOVE",
            "nav_state": "PAUSE",
        },
        publish_stop_speed=Mock(),
        multi_waypoint_generator=object(),
        nav_running=True,
        get_logger=Mock(),
        _motion_resume_gate=lambda now: "ok",
        _reset_heading_abnormal_tracking=lambda: None,
    )

    assert namespace["_service_geofence_path_retry"](node, 15.0) is True
    assert node.nav_context["geofence_path_blocked_terminal"] is True

    assert namespace["_service_geofence_path_retry"](node, 21.0) is False
    assert node.nav_context["geofence_path_blocked_terminal"] is False
    assert node.nav_context["geofence_path_retry_count"] == 0
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["geofence_path_blocked_next_retry"] == 0.0
    assert node.nav_context["geofence_path_blocked_auto_retries"] == 1


def test_path_blocked_terminal_stops_after_retry_budget():
    namespace = _load_methods("_service_geofence_path_retry")
    node = SimpleNamespace(
        nav_context={
            "pause_reason": "geofence_recovery_path_blocked",
            "geofence_path_blocked_terminal": True,
            "geofence_path_blocked_next_retry": float("inf"),
            "geofence_path_blocked_auto_retries": 3,
            "geofence_path_retry_count": 4,
        },
        publish_stop_speed=Mock(),
        multi_waypoint_generator=object(),
        nav_running=True,
        get_logger=Mock(),
    )

    assert namespace["_service_geofence_path_retry"](node, 100.0) is True
    assert node.nav_context["geofence_path_blocked_terminal"] is True
    node.publish_stop_speed.assert_called_once()


def test_manual_auto_clears_path_blocked_terminal():
    namespace = _load_methods("_clear_geofence_path_blocked_terminal")
    node = SimpleNamespace(
        nav_context={
            "pause_reason": "geofence_recovery_path_blocked",
            "geofence_path_blocked_terminal": True,
            "geofence_path_blocked_next_retry": 30.0,
            "geofence_path_retry_count": 4,
            "geofence_path_blocked_reason": (
                "post_calib_lateral_recovery_outside_allowed_region"
            ),
            "pre_pause_state": "WAYPOINT_MOVE",
            "nav_state": "PAUSE",
        },
        multi_waypoint_generator=object(),
        nav_running=True,
    )

    namespace["_clear_geofence_path_blocked_terminal"](node)

    assert node.nav_context["geofence_path_blocked_terminal"] is False
    assert node.nav_context["geofence_path_retry_count"] == 0
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_running is False


def test_clear_geofence_path_retry_clears_backoff_counters():
    namespace = _load_methods("_clear_geofence_path_retry")
    node = SimpleNamespace(
        nav_context={
            "geofence_path_retry_count": 4,
            "geofence_path_retry_until": 100.0,
            "geofence_path_blocked_reason": (
                "post_calib_lateral_recovery_outside_allowed_region"
            ),
            "geofence_path_blocked_terminal": True,
            "geofence_path_blocked_next_retry": 30.0,
            "geofence_path_blocked_auto_retries": 2,
        }
    )

    namespace["_clear_geofence_path_retry"](node)

    assert node.nav_context["geofence_path_retry_count"] == 0
    assert node.nav_context["geofence_path_retry_until"] == 0.0
    assert node.nav_context["geofence_path_blocked_reason"] is None
    assert node.nav_context["geofence_path_blocked_terminal"] is False
    assert node.nav_context["geofence_path_blocked_next_retry"] == 0.0
    assert node.nav_context["geofence_path_blocked_auto_retries"] == 0
