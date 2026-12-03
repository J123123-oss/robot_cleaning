"""手动 LOADING 先到进仓前置点，再接近真实进仓点，与 RTK 清扫结束返仓一致。"""

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Optional, Tuple
from unittest.mock import Mock

import pytest


PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE = PACKAGE_ROOT / "motor_control" / "motor_control.py"
RTK_SOURCE = PACKAGE_ROOT.parent / "rtk_nav" / "rtk_nav" / "rtk_nav.py"
LAUNCH_SOURCE = PACKAGE_ROOT.parent / "rtk_nav" / "launch" / "run.launch.py"

LOADING_GPS = (111.47168251297174, 35.68282245312608, -86.0)
METHODS = {
    "handle_loading_step",
    "_handle_loading_step_inner",
    "_loading_nav_direction",
    "_loading_nav_drive_heading",
    "_load_loading_approach_distance",
    "_build_loading_approach_point",
    "_loading_nav_target",
    "_loading_nav_arrive_threshold",
    "_reset_loading_nav_align",
    "haversine_distance",
    "bearing_to_target",
}


def _module_level(tree, names):
    keep = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in names:
            keep.append(node)
        elif isinstance(node, ast.Assign):
            targets = {t.id for t in node.targets if isinstance(t, ast.Name)}
            if targets & names:
                keep.append(node)
    return keep


def _load(clock):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node_class = next(
        n for n in tree.body
        if isinstance(n, ast.ClassDef) and n.name == "MotorControlNode"
    )
    body = _module_level(tree, {
        "offset_latlon_by_heading", "EARTH_RADIUS_M", "WHEEL_RADIUS",
        "WHEEL_RPM_TO_MPS", "LOADING_GPS_MAX_DIST", "NAV_LOW_DISTANCE",
        "NAV_SPEED_BASE", "NAV_ARRIVE_THRESHOLD", "NAV_REALIGN_DIST",
        "NAV_DRIVE_KP", "NAV_DRIVE_MAX_CORR", "NAV_DRIVE_DEADZONE",
        "LOADING_APPROACH_ARRIVE_THRESHOLD",
        "LOADING_APPROACH_ALIGN_ACCEPT_DEG",
    })
    body.append(ast.ClassDef(
        name="Node", bases=[], keywords=[], decorator_list=[],
        body=[n for n in node_class.body
              if isinstance(n, ast.FunctionDef) and n.name in METHODS],
    ))
    scope = {"math": math, "time": clock, "Tuple": Tuple, "Optional": Optional}
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE), "exec"), scope)
    return scope


def _make_node(distance_m=2.0, start=None):
    clock = SimpleNamespace(now=100.0)
    clock.time = lambda: clock.now
    clock.monotonic = lambda: clock.now
    scope = _load(clock)
    node = scope["Node"]()
    node.get_logger = Mock(return_value=Mock())
    node.loading_gps = list(LOADING_GPS)
    node.loading_turn_target_deg = -86.0
    node.loading_approach_distance_m = node._load_loading_approach_distance(distance_m)
    node.loading_approach_point = None
    node._loading_approach_pending = False
    node.loading_phase = None
    node.current_status = "LOADING"
    node.is_in_bin_process = True
    node.bin_process_paused = False
    node.loading_skip_dock_check = True
    node.loading_timeout_error = False
    node._loading_gps_rejected_logged = False
    node._dock_sensor_blocked_logged_loading = False
    node.loading_nav_timeout = 120.0
    node._nav_align_timeout = 60.0
    node.yaw_diff_min = 0.3
    node.imu_yaw_deg = -86.0
    node._nav_use_backward = False
    node.set_motors_speed = Mock()
    node.fail_loading_process = Mock()
    node.get_speed_correction = Mock(return_value=0.0)
    node.get_adaptive_turn_speed = Mock(return_value=10.0)
    node.get_heading_error = lambda target: (
        (target - node.imu_yaw_deg + 180.0) % 360.0 - 180.0
    )
    node._handoff_to_magnetic_loading_if_ready = Mock(return_value=False)
    if start is None:
        # 进仓点正东约 5 m（前置点在进仓点以西 2 m，-86° 航向）
        start = scope["offset_latlon_by_heading"](
            LOADING_GPS[0], LOADING_GPS[1], 90.0, 5.0
        )
    node.current_lon, node.current_lat = start
    return node, scope, clock


def _approach_point(scope, distance_m=2.0):
    return scope["offset_latlon_by_heading"](*LOADING_GPS, distance_m)


def test_approach_point_matches_rtk_nav_offset():
    node, scope, _ = _make_node()

    point = node._build_loading_approach_point()

    rtk_tree = ast.parse(RTK_SOURCE.read_text(encoding="utf-8"))
    rtk_fn = next(n for n in rtk_tree.body
                  if isinstance(n, ast.FunctionDef)
                  and n.name == "offset_latlon_by_heading")
    rtk_scope = {"math": math, "Tuple": Tuple, "EARTH_RADIUS_M": 6378137.0}
    exec(compile(ast.Module(body=[rtk_fn], type_ignores=[]), "rtk", "exec"), rtk_scope)
    expected = rtk_scope["offset_latlon_by_heading"](*LOADING_GPS, 2.0)
    assert point == pytest.approx(expected, abs=1e-12)
    assert node.haversine_distance(
        *point, LOADING_GPS[0], LOADING_GPS[1]
    ) == pytest.approx(2.0, abs=0.01)


def test_manual_loading_targets_approach_point_first():
    node, scope, _ = _make_node()

    node._handle_loading_step_inner()

    assert node.loading_phase == "LOADING_NAV_TO_GPS"
    assert node._loading_approach_pending is True
    assert node._loading_nav_target() == pytest.approx(_approach_point(scope))
    assert node._nav_sub_phase == "ALIGN"


def test_manual_loading_bearing_points_to_approach_point():
    node, scope, _ = _make_node()
    node._handle_loading_step_inner()
    node.bearing_to_target = Mock(wraps=node.bearing_to_target)

    node.handle_loading_step()

    lon, lat = _approach_point(scope)
    node.bearing_to_target.assert_called_with(
        node.current_lon, node.current_lat, lon, lat
    )


def test_arriving_at_approach_point_switches_to_real_loading_point():
    node, scope, clock = _make_node()
    node._handle_loading_step_inner()
    node._nav_sub_phase = "DRIVE"
    node._nav_realign_done = True
    node.current_lon, node.current_lat = scope["offset_latlon_by_heading"](
        *_approach_point(scope), 0.0, 0.05
    )
    clock.now = 130.0

    node.handle_loading_step()

    assert node.loading_phase == "LOADING_NAV_TO_GPS"
    assert node._loading_approach_pending is False
    assert node._loading_nav_target() == pytest.approx(LOADING_GPS[:2])
    assert node._nav_sub_phase == "ALIGN"
    assert node._nav_align_start_time == 130.0
    assert node._nav_drive_heading is None
    # 距真实进仓点约 2 m，>1 m，仍需近点重对准
    assert node._nav_realign_done is False
    node.set_motors_speed.assert_called_with(0.0, 0.0)


def test_real_point_leg_aligns_backward_with_dock_heading():
    node, scope, _ = _make_node()
    node._handle_loading_step_inner()
    node.current_lon, node.current_lat = _approach_point(scope)
    node.handle_loading_step()  # 到达前置点

    node.handle_loading_step()  # 真实进仓点 ALIGN

    # 前置点位于进仓点 -86° 方向，倒车即可沿进仓航向进入
    assert node._nav_use_backward is True
    node.fail_loading_process.assert_not_called()


def test_approach_threshold_does_not_end_loading_at_approach_point():
    node, scope, _ = _make_node()
    node._handle_loading_step_inner()
    node.current_lon, node.current_lat = _approach_point(scope)

    node.handle_loading_step()

    assert node.loading_phase != "LOADING_TURN"


def test_rtk_return_already_at_approach_point_skips_approach_leg():
    node, scope, _ = _make_node(start=None)
    node.current_lon, node.current_lat = scope["offset_latlon_by_heading"](
        *_approach_point(scope), 0.0, 0.05
    )

    node._handle_loading_step_inner()

    assert node.loading_phase == "LOADING_NAV_TO_GPS"
    assert node._loading_approach_pending is False
    assert node._loading_nav_target() == pytest.approx(LOADING_GPS[:2])


@pytest.mark.parametrize("value", [0.0, -1.0, "bad", float("nan"), None])
def test_disabled_or_invalid_distance_goes_directly_to_loading_point(value):
    node, _, _ = _make_node(distance_m=value)

    node._handle_loading_step_inner()

    assert node.loading_approach_distance_m == 0.0
    assert node.loading_approach_point is None
    assert node._loading_approach_pending is False
    assert node._loading_nav_target() == pytest.approx(LOADING_GPS[:2])


def test_shared_timeout_covers_approach_leg():
    node, _, clock = _make_node()
    node._handle_loading_step_inner()
    clock.now = 100.0 + 121.0

    node.handle_loading_step()

    node.fail_loading_process.assert_called_once()
    assert "进仓前置点超时" in node.fail_loading_process.call_args.args[0]


def test_launch_passes_same_approach_distance_to_motor_control():
    source = LAUNCH_SOURCE.read_text(encoding="utf-8")

    assert source.count("'loading_approach_distance_m': ParameterValue(") == 2
    assert source.count("LaunchConfiguration('loading_approach_distance_m')") == 2


def test_motor_control_declares_approach_distance_parameter():
    source = SOURCE.read_text(encoding="utf-8")

    assert 'self.declare_parameter("loading_approach_distance_m", 0.0)' in source


def _prepare_drive_node(distance_m, heading_offset_deg, stale_heading):
    node, scope, clock = _make_node()
    node._handle_loading_step_inner()
    node._nav_sub_phase = "DRIVE"
    node._nav_realign_done = True
    node._nav_use_backward = False
    node.current_lon, node.current_lat = scope["offset_latlon_by_heading"](
        *_approach_point(scope), 90.0, distance_m
    )
    bearing = node.bearing_to_target(
        node.current_lon, node.current_lat, *_approach_point(scope)
    )
    drive_heading = node._loading_nav_drive_heading(bearing)
    node._nav_drive_heading = stale_heading
    node.imu_yaw_deg = (drive_heading + heading_offset_deg + 180.0) % 360.0 - 180.0
    return node, scope, clock


def test_close_approach_tracks_current_bearing_instead_of_locked_heading():
    node, _, _ = _prepare_drive_node(0.6, 0.0, stale_heading=180.0)

    node.handle_loading_step()

    left, right = node.set_motors_speed.call_args.args
    # 使用当前方位追踪时航向差为0，左右对称；沿用旧锁定航向会明显差速。
    assert left == pytest.approx(-right, abs=1e-6)


def test_close_approach_caps_correction_relative_to_forward_speed():
    node, scope, _ = _prepare_drive_node(0.6, 60.0, stale_heading=0.0)

    node.handle_loading_step()

    left, right = node.set_motors_speed.call_args.args
    move_speed = (right - left) / 2.0
    correction = -(left + right) / 2.0
    assert abs(correction) <= 0.5 * move_speed + 1e-6
    assert abs(correction) < scope["NAV_DRIVE_MAX_CORR"]


def test_approach_align_timeout_accepts_small_residual():
    node, scope, clock = _make_node()
    node._handle_loading_step_inner()
    bearing = node.bearing_to_target(
        node.current_lon, node.current_lat, *_approach_point(scope)
    )
    drive_heading = node._loading_nav_drive_heading(bearing)
    node.imu_yaw_deg = (drive_heading + 4.0 + 180.0) % 360.0 - 180.0
    clock.now += 61.0

    node.handle_loading_step()

    assert node._nav_sub_phase == "DRIVE"
    node.fail_loading_process.assert_not_called()
    node.set_motors_speed.assert_called_with(0.0, 0.0)


def test_approach_align_timeout_still_fails_for_large_residual():
    node, scope, clock = _make_node()
    node._handle_loading_step_inner()
    bearing = node.bearing_to_target(
        node.current_lon, node.current_lat, *_approach_point(scope)
    )
    drive_heading = node._loading_nav_drive_heading(bearing)
    node.imu_yaw_deg = (drive_heading + 20.0 + 180.0) % 360.0 - 180.0
    clock.now += 61.0

    node.handle_loading_step()

    node.fail_loading_process.assert_called_once()
    assert "航向对准超时" in node.fail_loading_process.call_args.args[0]


def test_approach_arrival_uses_relaxed_close_threshold():
    node, scope, _ = _make_node()
    node._handle_loading_step_inner()
    node._nav_sub_phase = "DRIVE"
    node._nav_realign_done = True
    node.current_lon, node.current_lat = scope["offset_latlon_by_heading"](
        *_approach_point(scope), 90.0, 0.15
    )

    node.handle_loading_step()

    assert node._loading_approach_pending is False
    assert node._loading_nav_target() == pytest.approx(LOADING_GPS[:2])
