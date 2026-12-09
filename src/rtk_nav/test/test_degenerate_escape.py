"""退化退让：起点落在余量带内时，先短距离退出再重新规划。

2026-12-09 15:36 现场：停机点围栏余量只有 0.09m，任何候选段在第一个采样点
就过不了 0.15m 余量判定，24 个方向全被拒，节点空转 83 秒。这里锁定
"0.30~0.50m 短退让 + 该段用更小余量 + 终点恢复常规余量" 的行为。
"""

import ast
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).parents[1]
SOURCE = ROOT / "rtk_nav" / "rtk_nav.py"
FENCE = ROOT / "rtk_nav" / "cleaning_path" / "010-Silo-Slope.fence.json"

sys.path.insert(0, str(ROOT))
from rtk_nav.geofence_geometry import (  # noqa: E402
    load_geofence_payload,
    point_allowed_by_payload,
    point_allowed_with_clearance,
    segment_allowed_with_clearance,
    utm_to_latlon,
)

METHOD_NAMES = {
    "_degenerate_clearance_distance",
    "_degenerate_clearance_shortfall",
    "_degenerate_escape_bearings",
    "_plan_degenerate_escape",
    "_clear_degenerate_escape",
    "_degenerate_escape_due",
    "_start_degenerate_escape",
    "_finish_degenerate_escape",
    "_abort_degenerate_escape",
    "_service_degenerate_escape",
    "latlon_to_utm",
    "get_heading_error",
    "normalize_angle",
}

# 15:36:47 现场停机点
STOP_LON, STOP_LAT = 111.4711056, 35.6825694
# 同一处向内约 0.9m 的对照点（余量足够）
REF_LON, REF_LAT = 111.4710612, 35.6825650


def _load():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    consts = {}
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)):
            try:
                consts[node.targets[0].id] = ast.literal_eval(node.value)
            except (ValueError, SyntaxError):
                pass
    classes = [
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name in {"NavState"}
    ]
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    methods = [
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name in METHOD_NAMES
    ]
    module = ast.Module(body=classes + methods, type_ignores=[])
    ast.fix_missing_locations(module)
    namespace = dict(consts)
    namespace.update({
        "math": math,
        "time": time,
        "utilities": None,
        "point_allowed_by_payload": point_allowed_by_payload,
        "point_allowed_with_clearance": point_allowed_with_clearance,
        "segment_allowed_with_clearance": segment_allowed_with_clearance,
        "utm_to_latlon": utm_to_latlon,
        "Tuple": tuple,
        "Optional": object,
    })
    exec(compile(module, str(SOURCE), "exec"), namespace)
    return namespace


def _make_node(lon=STOP_LON, lat=STOP_LAT):
    namespace = _load()
    node = SimpleNamespace()
    for name in METHOD_NAMES:
        setattr(node, name, namespace[name].__get__(node))
    node.geofence_payload = load_geofence_payload(str(FENCE))
    node.geofence_recovery_clearance_m = 0.15
    node.enable_geofence = True
    node.current_gps = (lon, lat)
    node.imu_yaw = -34.5
    node.stanley_path_direction = -35.0
    node.last_gps_status = 4
    node.last_orientation_status = 4
    node.rtk_solution_ready = True
    node._position_sample_trusted = True
    node.nav_context = {
        "target_waypoint": (111.47098062, 35.68271607, 5.17),
        "nav_state": "PAUSE",
        "pause_reason": "geofence_recovery_path_blocked",
        "pre_pause_state": "WAYPOINT_MOVE",
        "geofence_path_blocked_geometry_key": ("key",),
        "geofence_path_retry_count": 1,
        "geofence_path_retry_until": 0.0,
        "degenerate_escape_active": False,
        "degenerate_escape_target": None,
        "degenerate_escape_bearing": None,
        "degenerate_escape_leg_m": None,
        "degenerate_escape_start_pos": None,
        "degenerate_escape_deadline": None,
        "degenerate_escape_attempts": 0,
    }
    node.brush_active = False
    node.multi_waypoint_generator = object()
    node.nav_running = True
    node.get_logger = Mock(return_value=Mock())
    node._boundary_io_timed_out = lambda now: False
    node._is_calibration_boundary_active = lambda: False
    node._publish_motor_speed = Mock()
    node.publish_stop_speed = Mock()
    return node


def _clearance(node, lon, lat):
    point = node.latlon_to_utm(lat, lon)
    return node._degenerate_clearance_distance(point, node.geofence_payload)


# ---------------------------------------------------------------- 规划
def test_stop_point_is_inside_clearance_band():
    node = _make_node()
    shortfall = node._degenerate_clearance_shortfall()
    assert shortfall is not None
    assert 0.0 <= shortfall < 0.15


def test_plan_exists_and_restores_clearance():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    assert plan is not None
    assert 0.30 <= plan["distance"] <= 0.50
    lon, lat = plan["latlon"]
    assert _clearance(node, lon, lat) >= 0.15
    start = node.latlon_to_utm(STOP_LAT, STOP_LON)
    target = node.latlon_to_utm(lat, lon)
    assert segment_allowed_with_clearance(
        start, target, node.geofence_payload, 0.05
    )


def test_plan_prefers_shortest_leg():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    assert plan["distance"] <= 0.40


def test_plan_none_when_already_clear():
    node = _make_node(lon=REF_LON, lat=REF_LAT)
    assert node._degenerate_clearance_shortfall() is None
    assert node._plan_degenerate_escape() is None


def test_escape_bearings_start_with_segment_backward():
    node = _make_node()
    bearings = node._degenerate_escape_bearings()
    assert bearings[0] == pytest.approx((node.stanley_path_direction + 180.0) % 360.0)
    assert len(bearings) > 6


def test_escape_bearings_fall_back_to_chassis_reverse():
    node = _make_node()
    node.stanley_path_direction = None
    node.nav_context["target_waypoint"] = None
    node.imu_yaw = 90.0
    bearings = node._degenerate_escape_bearings()
    assert bearings[0] == pytest.approx(270.0)


# ---------------------------------------------------------------- 准入
def test_due_requires_degenerate_start():
    node = _make_node(lon=REF_LON, lat=REF_LAT)
    assert node._degenerate_escape_due(100.0) is False


def test_due_blocks_when_attempts_exhausted():
    node = _make_node()
    node.nav_context["degenerate_escape_attempts"] = 2
    assert node._degenerate_escape_due(100.0) is False


def test_due_blocks_without_fixed_solution():
    node = _make_node()
    node.rtk_solution_ready = False
    assert node._degenerate_escape_due(100.0) is False


def test_due_blocks_on_io_timeout():
    node = _make_node()
    node._boundary_io_timed_out = lambda now: True
    assert node._degenerate_escape_due(100.0) is False


def test_due_allowed_in_field_case():
    node = _make_node()
    assert node._degenerate_escape_due(100.0) is True


# ---------------------------------------------------------------- 状态机
def test_start_sets_escape_state_and_leaves_pause():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    shortfall = node._degenerate_clearance_shortfall()
    assert node._start_degenerate_escape(plan, 100.0, shortfall) is True
    assert node.nav_context["degenerate_escape_active"] is True
    assert node.nav_context["degenerate_escape_attempts"] == 1
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["degenerate_escape_target"] is not None


def test_finish_clears_pause_and_replans():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    node._start_degenerate_escape(plan, 100.0, node._degenerate_clearance_shortfall())
    node._finish_degenerate_escape()
    assert node.nav_context["degenerate_escape_active"] is False
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["geofence_path_blocked_geometry_key"] is None
    assert node.nav_context["geofence_path_retry_count"] == 0
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.multi_waypoint_generator is None
    assert node.nav_running is False
    node.publish_stop_speed.assert_called()


def test_abort_restores_pause_and_stops():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    node._start_degenerate_escape(plan, 100.0, node._degenerate_clearance_shortfall())
    node._abort_degenerate_escape("测试中止")
    assert node.nav_context["degenerate_escape_active"] is False
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["pause_reason"] == "geofence_recovery_path_blocked"
    node.publish_stop_speed.assert_called()


def test_service_rotates_first_then_drives():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    node._start_degenerate_escape(plan, 100.0, node._degenerate_clearance_shortfall())
    node.nav_context["degenerate_escape_deadline"] = 200.0
    # 航向与退让方位差很大：只旋转，不前进
    node.get_heading_error = lambda target: 60.0
    node._distance_between_lonlat = lambda a, b: plan["distance"]
    assert node._service_degenerate_escape(101.0) is True
    left, right = node._publish_motor_speed.call_args[0]
    assert left == pytest.approx(8.0) and right == pytest.approx(8.0)
    # 对准后退让直行
    node._publish_motor_speed.reset_mock()
    node.get_heading_error = lambda target: 0.0
    assert node._service_degenerate_escape(102.0) is True
    left, right = node._publish_motor_speed.call_args[0]
    assert left < 0 < right


def test_service_finishes_on_arrival():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    node._start_degenerate_escape(plan, 100.0, node._degenerate_clearance_shortfall())
    node.nav_context["degenerate_escape_deadline"] = 200.0
    node.get_heading_error = lambda target: 0.0
    node._distance_between_lonlat = lambda a, b: 0.01
    assert node._service_degenerate_escape(101.0) is True
    assert node.nav_context["pause_reason"] is None


def test_service_aborts_on_boundary_trigger():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    node._start_degenerate_escape(plan, 100.0, node._degenerate_clearance_shortfall())
    node._is_calibration_boundary_active = lambda: True
    assert node._service_degenerate_escape(101.0) is True
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["degenerate_escape_active"] is False


def test_service_aborts_on_timeout():
    node = _make_node()
    plan = node._plan_degenerate_escape()
    node._start_degenerate_escape(plan, 100.0, node._degenerate_clearance_shortfall())
    node._distance_between_lonlat = lambda a, b: 5.0
    assert node._service_degenerate_escape(1000.0) is True
    assert node.nav_context["nav_state"] == "PAUSE"
