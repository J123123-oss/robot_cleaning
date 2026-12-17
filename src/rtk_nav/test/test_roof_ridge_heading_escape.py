import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Generator, Optional, Tuple

import pytest


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def load_navigation(method_names):
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name == "RTKNavControlNode"
    )
    body = [
        item
        for item in tree.body
        if isinstance(item, (ast.Assign, ast.AnnAssign))
    ]
    body += [
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name in {"ControlMode", "NavState", "CalibOrigin", "CalibrationResult"}
    ]
    body.append(
        ast.ClassDef(
            name="Navigation",
            bases=[],
            keywords=[],
            decorator_list=[],
            body=[
                item
                for item in node_class.body
                if isinstance(item, ast.FunctionDef)
                and item.name in method_names
            ],
        )
    )
    namespace = {
        "math": math,
        "time": time,
        "Optional": Optional,
        "Tuple": Tuple,
        "Generator": Generator,
        "rclpy": SimpleNamespace(ok=lambda: True),
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


def make_direction_node():
    namespace = load_navigation(
        {
            "normalize_angle",
            "calculate_bearing",
            "get_heading_error",
            "_select_roof_escape_direction",
            "_roof_heading_progress",
        }
    )
    node = namespace["Navigation"]()
    node.current_gps = (120.0, 30.0)
    node.imu_yaw = 0.0
    node.imu_calibration_offset = 0.0
    return node


class FakeClockTime:
    def __init__(self, seconds=0.0):
        self.seconds = seconds

    @property
    def nanoseconds(self):
        return int(self.seconds * 1e9)

    def __sub__(self, other):
        return FakeClockTime(self.seconds - other.seconds)


class FakeClock:
    def __init__(self):
        self.current = FakeClockTime()

    def now(self):
        return FakeClockTime(self.current.seconds)

    def advance(self, seconds):
        self.current.seconds += seconds


class FakeLogger:
    def debug(self, *args, **kwargs):
        pass

    def info(self, *args, **kwargs):
        pass

    def warn(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


def make_calibration_node():
    namespace = load_navigation(
        {
            "normalize_angle",
            "calculate_bearing",
            "get_heading_error",
            "get_adaptive_turn_speed",
            "get_speed_correction",
            "_select_roof_escape_direction",
            "_roof_heading_progress",
            "_roof_ridge_straight_escape_allowed",
            "_distance_between_lonlat",
            "_roof_ridge_turning_per_feedback",
            "calibrate_heading_at_waypoint",
        }
    )
    node = namespace["Navigation"]()
    node.current_gps = (120.0, 30.0)
    node.imu_yaw = 0.0
    node.imu_calibration_offset = 0.0
    node.last_wtrtk_time = time.monotonic()
    node.last_orientation_status = 4
    node.rtk_solution_ready = True
    node._position_sample_trusted = True
    node._position_trusted_time = time.monotonic()
    node._fallback_age = lambda now, stamp: now - stamp
    node._boundary_io_timed_out = lambda now: False
    node._boundary_chassis_stopped = lambda: True
    # 默认无实测轮速反馈（陈旧），不豁免卡滞判定；需要验证“确实在转动”
    # 豁免分支的用例按需覆盖这两个属性。
    node._boundary_drive_stamp_ns = None
    node._boundary_drive_velocity = (float("nan"), float("nan"))
    node.current_control_mode = namespace["ControlMode"].AUTO_CLEANING
    node.last_yaw_error = 0.0
    node.clock = FakeClock()
    node.get_clock = lambda: node.clock
    node.get_logger = lambda: FakeLogger()
    node.clear_rtk_error_bits = lambda *args: None
    node.set_rtk_error_bits = lambda *args: None
    node.nav_context = {}
    node.roof_ridge_straight_speed = namespace["ROOF_RIDGE_STRAIGHT_SPEED"]
    node.linear_speed_base = namespace["LINEAR_SPEED_BASE"]
    node.straight_duration = namespace["ROOF_RIDGE_STRAIGHT_DURATION"]
    node.escape_turn_speed = namespace["ROOF_RIDGE_ESCAPE_TURN_SPEED"]
    node.calib_turn_min_speed = namespace["CALIB_TURN_MIN_SPEED"]
    node.wheel_rpm_to_mps = namespace["WHEEL_RPM_TO_MPS"]
    return node


def next_output(generator, node, advance=0.0):
    node.clock.advance(advance)
    return next(generator)


def fail_turn_and_enter_next_attempt(generator, node):
    assert next_output(generator, node, 3.01) == (0.0, 0.0)
    straight_output = next_output(generator, node, 0.31)
    node.current_gps = (120.0, node.current_gps[1] + 0.000002)
    assert straight_output == pytest.approx(
        (-node.roof_ridge_straight_speed, node.roof_ridge_straight_speed)
    )
    assert next_output(generator, node, node.straight_duration + 0.01) == (0.0, 0.0)
    return next_output(generator, node, 0.31)


def test_target_point_on_right_selects_right_escape_direction():
    node = make_direction_node()

    assert node._select_roof_escape_direction(
        (120.0001, 30.0, 90.0), 90.0
    ) == "RIGHT"


def test_target_point_on_left_selects_left_escape_direction():
    node = make_direction_node()

    assert node._select_roof_escape_direction(
        (119.9999, 30.0, -90.0), -90.0
    ) == "LEFT"


def test_heading_progress_unwraps_plus_minus_180_boundary():
    node = make_direction_node()

    assert node._roof_heading_progress(-179.0, 179.0) == pytest.approx(2.0)


def test_stalled_turn_stops_then_drives_forward_before_retrying_same_direction():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )

    initial_output = next(generator)
    assert initial_output[0] < 0 and initial_output[1] < 0
    retry_output = fail_turn_and_enter_next_attempt(generator, node)

    assert retry_output[0] < 0 and retry_output[1] < 0


def test_wrong_way_heading_change_does_not_reset_stall_window():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )

    next(generator)
    node.imu_yaw = -8.0
    assert next_output(generator, node, 2.0)[0] < 0
    assert next_output(generator, node, 1.01) == (0.0, 0.0)


def test_fifth_failed_preferred_attempt_switches_to_opposite_direction():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    next(generator)

    retry_output = None
    for _ in range(5):
        retry_output = fail_turn_and_enter_next_attempt(generator, node)
        assert retry_output[0] < 0 and retry_output[1] < 0

    opposite_output = fail_turn_and_enter_next_attempt(generator, node)
    assert opposite_output[0] > 0 and opposite_output[1] > 0


def _stall_normal_turn_and_start_straight(generator, node):
    next(generator)
    assert next_output(generator, node, 3.01) == (0.0, 0.0)
    assert next_output(generator, node, 0.31) == pytest.approx(
        (-node.roof_ridge_straight_speed, node.roof_ridge_straight_speed)
    )


def test_straight_escape_speed_matches_normal_driving_speed():
    node = make_calibration_node()

    assert node.roof_ridge_straight_speed == pytest.approx(
        node.linear_speed_base
    )


def test_straight_escape_away_from_target_switches_direction_and_straight():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    _stall_normal_turn_and_start_straight(generator, node)

    node.imu_yaw = -20.0
    assert next_output(generator, node, node.straight_duration + 0.01) == (0.0, 0.0)
    opposite_turn = next_output(generator, node, 0.31)
    assert opposite_turn[0] > 0 and opposite_turn[1] > 0

    node.imu_yaw = -20.0
    assert next_output(generator, node, 3.01) == (0.0, 0.0)
    reverse_straight = next_output(generator, node, 0.31)
    assert reverse_straight == pytest.approx(
        (node.roof_ridge_straight_speed, -node.roof_ridge_straight_speed)
    )


def test_straight_escape_reaching_target_returns_to_normal_turn():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    _stall_normal_turn_and_start_straight(generator, node)

    node.imu_yaw = 95.0
    assert next_output(generator, node, node.straight_duration + 0.01) == (0.0, 0.0)
    normal_turn = next_output(generator, node, 0.31)
    assert normal_turn[0] > 0 and normal_turn[1] > 0


def test_residual_error_within_accept_tolerance_does_not_trigger_escape():
    # 剩余误差 1.5° 落在超时放行阈值(2°)内：物理上不可能再转出 2° 进展
    # 而不越过 1° 容差，不应判定屋脊卡滞进入直行脱困。
    node = make_calibration_node()
    node.imu_yaw = 88.5
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )

    initial_output = next(generator)
    assert initial_output[0] < 0 and initial_output[1] < 0
    # 窗口到期不应触发直行脱困（±行驶速度），应继续原地转向或零速等待。
    retry_output = next_output(generator, node, 3.01)
    assert retry_output != pytest.approx(
        (-node.roof_ridge_straight_speed, node.roof_ridge_straight_speed)
    )
    assert retry_output != pytest.approx(
        (node.roof_ridge_straight_speed, -node.roof_ridge_straight_speed)
    )


def test_live_wheel_feedback_defers_first_window():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    next(generator)

    node.clock.advance(3.01)
    node._boundary_drive_stamp_ns = node.clock.now().nanoseconds
    node._boundary_drive_velocity = (0.0, 0.12)
    retry_output = next(generator)

    assert retry_output != pytest.approx(
        (-node.roof_ridge_straight_speed, node.roof_ridge_straight_speed)
    )
    assert retry_output != pytest.approx(
        (node.roof_ridge_straight_speed, -node.roof_ridge_straight_speed)
    )


def test_stale_wheel_feedback_does_not_defer_escape():
    # 反馈过期（超过 BOUNDARY_DRIVE_FEEDBACK_MAX_AGE）时不能用来豁免卡滞
    # 判定，仍应按原有逻辑进入直行脱困。
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    next(generator)

    node._boundary_drive_stamp_ns = node.clock.now().nanoseconds
    node._boundary_drive_velocity = (0.0, 0.12)
    node.clock.advance(3.01)
    retry_output = next(generator)

    assert retry_output == (0.0, 0.0)
    straight_output = next_output(generator, node, 0.31)
    assert straight_output == pytest.approx(
        (-node.roof_ridge_straight_speed, node.roof_ridge_straight_speed)
    )


def test_both_directions_worsening_stops_escape():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    _stall_normal_turn_and_start_straight(generator, node)

    node.imu_yaw = -20.0
    assert next_output(generator, node, node.straight_duration + 0.01) == (0.0, 0.0)
    assert next_output(generator, node, 0.31)[0] > 0

    node.imu_yaw = -20.0
    assert next_output(generator, node, 3.01) == (0.0, 0.0)
    assert next_output(generator, node, 0.31) == pytest.approx(
        (node.roof_ridge_straight_speed, -node.roof_ridge_straight_speed)
    )

    node.imu_yaw = -40.0
    assert next_output(generator, node, node.straight_duration + 0.01) == (0.0, 0.0)
    with pytest.raises(StopIteration):
        next(generator)


def test_escape_turn_uses_fast_turn_speed():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    next(generator)

    retry_output = fail_turn_and_enter_next_attempt(generator, node)

    assert retry_output == pytest.approx(
        (-node.escape_turn_speed, -node.escape_turn_speed)
    )


def test_small_error_normal_turn_uses_low_speed_floor():
    node = make_calibration_node()
    node.imu_yaw = 88.5
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )

    output = next(generator)

    assert output[0] == pytest.approx(output[1])
    assert abs(output[0]) >= node.calib_turn_min_speed
    assert abs(output[0]) < 6.684508


def test_normal_calibration_floor_stays_below_escape_turn_floor():
    node = make_calibration_node()

    assert node.calib_turn_min_speed == pytest.approx(3.342254)
    assert node.escape_turn_speed > node.calib_turn_min_speed


def test_fence_blocked_straight_escape_continues_escape_turn():
    node = make_calibration_node()
    node._roof_ridge_straight_escape_allowed = lambda sign: False
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    next(generator)
    assert next_output(generator, node, 3.01) == (0.0, 0.0)

    output = next_output(generator, node, 0.31)

    assert output == pytest.approx(
        (-node.escape_turn_speed, -node.escape_turn_speed)
    )


def test_small_residual_after_settle_accepts_without_straight_escape():
    node = make_calibration_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (120.0001, 30.0, 90.0)
    )
    next(generator)
    assert next_output(generator, node, 3.01) == (0.0, 0.0)

    node.imu_yaw = 89.0
    assert next_output(generator, node, 0.31) == (0.0, 0.0)
    with pytest.raises(StopIteration):
        next(generator)


def test_straight_escape_displacement_is_bounded():
    node = make_calibration_node()

    distance = (
        node.roof_ridge_straight_speed * node.wheel_rpm_to_mps
        * node.straight_duration
    )

    assert distance <= 0.6


def test_wheel_spin_only_defers_once_and_requires_stop():
    node = make_calibration_node()
    gen = node.calibrate_heading_at_waypoint(90.0, (120.0001, 30.0, 90.0))
    next(gen)
    node._boundary_drive_velocity = (0.0, -0.812)
    for _ in range(2):
        node.clock.advance(3.01)
        node._boundary_drive_stamp_ns = node.clock.now().nanoseconds
        assert next(gen) == (0.0, 0.0)
    node._boundary_chassis_stopped = lambda: False
    assert next_output(gen, node, 0.31) == (0.0, 0.0)
    node._boundary_chassis_stopped = lambda: True
    assert next(gen) == (-node.roof_ridge_straight_speed, node.roof_ridge_straight_speed)


def test_progress_across_windows_restores_one_deferral():
    node = make_calibration_node()
    gen = node.calibrate_heading_at_waypoint(90.0, (120.0001, 30.0, 90.0))
    next(gen)
    node._boundary_drive_velocity = (0.0, 0.812)
    for yaw in (1.2, 2.2, 2.3):
        node.imu_yaw = yaw
        node.clock.advance(3.01)
        node._boundary_drive_stamp_ns = node.clock.now().nanoseconds
        next(gen)
        left, right = next_output(gen, node, 0.31)
        assert left < 0 and right < 0


def test_two_blocked_drives_end_attempt():
    node = make_calibration_node()
    gen = node.calibrate_heading_at_waypoint(90.0, (120.0001, 30.0, 90.0))
    _stall_normal_turn_and_start_straight(gen, node)
    assert next_output(gen, node, 1.51) == (0.0, 0.0)
    assert next_output(gen, node, 0.31)[0] < 0
    assert next_output(gen, node, 3.01) == (0.0, 0.0)
    assert next_output(gen, node, 0.31)[1] > 0
    assert next_output(gen, node, 1.51) == (0.0, 0.0)
    with pytest.raises(StopIteration) as result:
        next(gen)
    assert result.value.value is False


def test_late_stall_has_independent_bounded_escape_budget():
    node = make_calibration_node()
    gen = node.calibrate_heading_at_waypoint(90.0, (120.0001, 30.0, 90.0))
    next(gen)
    for i in range(1, 14):
        node.imu_yaw = i * 2.5
        next_output(gen, node, 2.6)
    assert next_output(gen, node, 3.01) == (0.0, 0.0)
    assert next_output(gen, node, 0.31)[1] > 0
    assert next_output(gen, node, 35.0) == (0.0, 0.0)
    with pytest.raises(StopIteration) as result:
        next(gen)
    assert result.value.value is False


def test_stale_heading_cannot_start_escape_even_with_fixed_status():
    node = make_calibration_node()
    gen = node.calibrate_heading_at_waypoint(90.0, (120.0001, 30.0, 90.0))
    next(gen)
    node.last_wtrtk_time = time.monotonic() - 3.6
    assert next_output(gen, node, 3.01) == (0.0, 0.0)
    assert node.nav_context["calib_rtk_quality_interrupted"]
    with pytest.raises(StopIteration) as result:
        next(gen)
    assert result.value.value is node.calibrate_heading_at_waypoint.__globals__["CalibrationResult"].QUALITY_LOSS
