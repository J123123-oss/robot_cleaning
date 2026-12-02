import ast
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
sys.path.insert(0, str(Path(__file__).parents[1]))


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
            }
            for target in node.targets
        )
    ]
    namespace = {
        "math": math,
        "time": SimpleNamespace(monotonic=lambda: 10.0),
        "NavState": SimpleNamespace(PAUSE="PAUSE", WAYPOINT_MOVE="WAYPOINT_MOVE"),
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


def test_recovery_path_reasons_use_recoverable_pause_path():
    source = SOURCE.read_text(encoding="utf-8")
    for reason in (
        "waypoint_recovery_outside_allowed_region",
        "slope_recovery_outside_allowed_region",
        "post_calib_lateral_recovery_outside_allowed_region",
    ):
        assert source.count(f'"{reason}"') >= 1
    assert "_pause_geofence_recovery_path_blocked" in source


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
