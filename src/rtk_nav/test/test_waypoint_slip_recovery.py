"""航点途中打滑专项校准回归。

触发条件：连续航向异常 + 横向偏差 >= 0.15m + 确有运动 + 双 Fixed。
恢复动作：分段转向 + 沿航向回位；完成后不切换航点，由校准后横向回线
执行 0.15m 放行门限。预算耗尽或运动/反馈异常时进入明确暂停。
"""

import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Optional
from unittest.mock import Mock

import pytest

PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE_PATH = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"

METHOD_NAMES = {
    "_use_calibration_position_correction",
    "_calibration_position_drift",
    "_slip_recovery_motion_evidence",
    "_should_start_waypoint_slip_recovery",
    "_record_waypoint_slip_failure",
    "_pause_waypoint_slip_recovery",
    "_mark_waypoint_slip_io_pause",
    "_start_waypoint_slip_recovery",
    "_update_waypoint_slip_displacement",
    "_slip_recovery_feedback_mismatch",
    "_calibrate_slip_with_motion_checks",
    "_create_calibration_generator",
    "_reset_heading_abnormal_tracking",
    "_slip_recovery_envelope_allowed",
    "_motion_resume_gate",
    "_resume_feedback_still_moving",
    "_body_heading_for_drive_direction",
    "_log_resume_feedback_stale_allowed",
    "_log_resume_gate_blocked",
    "_gate_resume_or_start_calibration",
    "_update_traction_watchdog",
}


def load_navigation():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    body = [
        item for item in tree.body if isinstance(item, (ast.Assign, ast.AnnAssign))
    ]
    body += [
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name in {"ControlMode", "NavState", "CalibOrigin"}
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
                and item.name in METHOD_NAMES
            ],
        )
    )
    namespace = {
        "math": math,
        "time": time,
        "Optional": Optional,
        "point_allowed_with_clearance": lambda *args: True,
        "segment_allowed_with_clearance": lambda *args: True,
        "offset_latlon_by_heading": lambda lon, lat, heading, distance: (
            lon, lat
        ),
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


class FakeLogger:
    def __init__(self):
        self.infos = []
        self.warnings = []
        self.errors = []

    def info(self, *args, **kwargs):
        self.infos.append(" ".join(str(arg) for arg in args))

    def warn(self, *args, **kwargs):
        self.warnings.append(" ".join(str(arg) for arg in args))

    def error(self, *args, **kwargs):
        self.errors.append(" ".join(str(arg) for arg in args))

    def debug(self, *args, **kwargs):
        pass


def make_node():
    namespace = load_navigation()
    node = namespace["Navigation"]()
    node.nav_context = {
        "target_waypoint": (120.1, 30.1, 90.0),
        "waypoint_slip_recovery_active": False,
        "waypoint_slip_recovery_retry_count": 0,
        "waypoint_slip_recovery_deadline": None,
        "waypoint_slip_recovery_trigger_gps": None,
        "waypoint_slip_recovery_segment_start": None,
        "waypoint_slip_recovery_segment_direction": None,
        "waypoint_slip_recovery_max_displacement": 0.0,
        "waypoint_slip_recovery_motion_observed": False,
        "waypoint_slip_feedback_missing_count": 0,
        "waypoint_slip_failure_reason": None,
        "waypoint_recovery_active": False,
        "force_bearing_mode": False,
        "is_angle_recalib": False,
        "calib_origin": None,
        "pre_pause_state": None,
        "pause_reason": None,
        "nav_state": namespace["NavState"].WAYPOINT_MOVE,
        "traction_loss_since": None,
    }
    node.current_waypoint_idx = 5
    node.current_gps = (120.0, 30.0)
    node.stanley_path_start = (120.0, 30.0)
    node.stanley_path_direction = 90.0
    node.imu_yaw = 90.0
    node._position_sample_trusted = True
    node._position_trusted_time = time.monotonic()
    node.rtk_solution_ready = True
    node.last_gps_status = 4
    node.last_orientation_status = 4
    node.last_odom_time = time.monotonic()
    node.odom_linear_velocity_mps = 0.20
    node.last_io_time = time.monotonic()
    node.enable_geofence = False
    node.enable_calib_position_correction = True
    node.brush_active = False
    node.nav_running = True
    node._boundary_drive_stamp_ns = 0
    node._boundary_drive_velocity = (0.0, 0.0)
    node._boundary_drive_receive_monotonic = None
    node._boundary_stop_monotonic = None
    node.last_state = "HOLD"
    node._ensure_bridge_entry_direction = lambda bearing: "FORWARD"
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=0)
    )
    node.calc_distance_to_waypoint = Mock(return_value=0.0)
    node.calculate_lateral_error = Mock(return_value=0.0)
    node.normalize_angle = lambda angle: (angle + 180.0) % 360.0 - 180.0
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node._is_bridge_entry_waypoint = lambda: False
    node._is_bridge_approach_waypoint = lambda: False
    node._boundary_io_timed_out = lambda now: False
    node._fallback_age = lambda now, stamp: (
        float("inf") if stamp is None else max(0.0, now - stamp)
    )
    node._reset_boundary_cycle_tracking = Mock()
    node.publish_stop_speed = Mock()
    node.publish_nav_state = Mock()
    node.set_rtk_error_bits = Mock()
    node.logger = FakeLogger()
    node.get_logger = lambda: node.logger
    node.calibrate_heading_at_waypoint = Mock(
        side_effect=lambda *args, **kwargs: _calibration_generator([])
    )
    return node, namespace


def _calibration_generator(frames, result=True):
    def generator():
        for frame in frames:
            yield frame
        return result

    return generator()


def should_trigger(node, lateral=0.20, distance=10.0, direction="FORWARD"):
    return node._should_start_waypoint_slip_recovery(
        lateral, distance, direction, 120.0, 30.0, 120.1, 30.1
    )


def test_trigger_requires_lateral_error_and_real_motion():
    node, _ = make_node()

    assert should_trigger(node) is True

    node.odom_linear_velocity_mps = 0.0
    assert should_trigger(node) is False
    node.odom_linear_velocity_mps = 0.20

    assert should_trigger(node, lateral=0.10) is False
    assert should_trigger(node, direction="BACKWARD") is False


def test_static_rtk_jitter_does_not_trigger():
    node, _ = make_node()
    node.odom_linear_velocity_mps = 0.0
    node.last_odom_time = time.monotonic()
    node._boundary_drive_stamp_ns = None

    assert should_trigger(node) is False


def test_slip_origin_enables_position_correction_but_heading_recovery_does_not():
    node, namespace = make_node()
    calib = namespace["CalibOrigin"]

    assert node._use_calibration_position_correction(
        calib.WAYPOINT_SLIP_RECOVERY
    ) is True
    assert node._use_calibration_position_correction(
        calib.HEADING_RECOVERY
    ) is False
    assert node._use_calibration_position_correction(
        calib.FORCE_BEARING
    ) is False


def test_slip_start_uses_segmented_calibration_and_keeps_waypoint():
    node, namespace = make_node()
    node._start_waypoint_slip_recovery(90.0, 0.30, 10.0, 120.0, 30.0)

    assert node.nav_context["calib_origin"] == (
        namespace["CalibOrigin"].WAYPOINT_SLIP_RECOVERY
    )
    assert node.nav_context["waypoint_slip_recovery_active"] is True
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_CALIB
    assert node.current_waypoint_idx == 5
    generator = node.nav_context["calib_generator"]
    assert generator is not None
    try:
        next(generator)  # 包装器首次推进时才创建内部分段校准
    except StopIteration:
        pass
    call = node.calibrate_heading_at_waypoint.call_args
    assert call.kwargs["enable_position_correction"] is True


def test_no_motion_after_calibration_cannot_succeed():
    node, _ = make_node()
    node.nav_context["waypoint_slip_recovery_active"] = True
    node.nav_context["waypoint_slip_recovery_trigger_gps"] = (120.0, 30.0)
    node.calc_distance_to_waypoint.return_value = 0.0

    wrapper = node._calibrate_slip_with_motion_checks(90.0, (120.1, 30.1, 90.0))
    assert next(wrapper) == (0.0, 0.0)
    with pytest.raises(StopIteration) as finished:
        next(wrapper)

    assert finished.value.value is False
    assert node.nav_context["waypoint_slip_failure_reason"] == (
        "waypoint_slip_no_motion"
    )


def test_motion_evidence_allows_success():
    node, _ = make_node()
    node.nav_context["waypoint_slip_recovery_active"] = True
    node.nav_context["waypoint_slip_recovery_trigger_gps"] = (120.0, 30.0)
    node.nav_context["waypoint_slip_recovery_motion_observed"] = True
    node.calc_distance_to_waypoint.return_value = 0.0

    wrapper = node._calibrate_slip_with_motion_checks(90.0, (120.1, 30.1, 90.0))
    with pytest.raises(StopIteration) as finished:
        next(wrapper)

    assert finished.value.value is True


def test_translation_feedback_opposite_to_command_is_mismatch():
    node, _ = make_node()
    node._boundary_drive_stamp_ns = 0
    node._boundary_drive_velocity = (-0.20, 0.0)
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=0)
    )

    assert node._slip_recovery_feedback_mismatch(-10.0, 10.0) is True
    assert node._slip_recovery_feedback_mismatch(10.0, -10.0) is False
    # 同号为原地转向，不做线性方向校验。
    assert node._slip_recovery_feedback_mismatch(10.0, 10.0) is False


def test_retry_budget_exhausted_pauses_with_manual_reason():
    node, namespace = make_node()
    node.nav_context["waypoint_slip_recovery_retry_count"] = 3

    assert node._start_waypoint_slip_recovery(
        90.0, 0.30, 10.0, 120.0, 30.0
    ) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "waypoint_slip_diverged"
    assert (
        "waypoint_slip_diverged"
        in namespace["MANUAL_INTERVENTION_PAUSE_REASONS"]
    )
    assert node.publish_stop_speed.called


def test_io_pause_reason_is_recorded_for_slip_recovery():
    node, namespace = make_node()
    node.nav_context["waypoint_slip_recovery_active"] = True

    node._mark_waypoint_slip_io_pause()

    assert node.nav_context["pause_reason"] == "waypoint_slip_io_blocked"
    assert node.nav_context["waypoint_slip_failure_reason"] == (
        "waypoint_slip_io_blocked"
    )
    assert node.nav_context["waypoint_slip_recovery_active"] is False
    assert (
        "waypoint_slip_io_blocked"
        in namespace["MANUAL_INTERVENTION_PAUSE_REASONS"]
    )


def test_trigger_precedes_slope_recovery_and_completion_keeps_segment():
    source = SOURCE_PATH.read_text(encoding="utf-8")

    trigger_pos = source.index(
        "if self._should_start_waypoint_slip_recovery(",
        source.index("if self.nav_context[\"angle_abnormal_count\"] >= ANGLE_ABNORMAL_COUNT:"),
    )
    slope_pos = source.index(
        "handled = self._start_slope_heading_recovery(",
        trigger_pos,
    )
    assert trigger_pos < slope_pos

    branch_start = source.index("elif is_slip_recovery:")
    branch_end = source.index("else:", branch_start)
    branch = source[branch_start:branch_end]
    assert "current_waypoint_idx += 1" not in branch
    assert "post_calib_bearing_hold_pending" in branch
    assert "stanley_path_direction = None" in branch


def test_motion_evidence_accepts_prior_segment_displacement():
    node, _ = make_node()
    node.odom_linear_velocity_mps = 0.0
    node._boundary_drive_velocity = (0.0, 0.0)
    node.calc_distance_to_waypoint.return_value = 0.20

    assert node._slip_recovery_motion_evidence(time.monotonic()) is True


def test_slip_envelope_checks_local_corridor_not_full_target_path():
    node, _ = make_node()
    node.enable_geofence = True
    node.geofence_payload = {"areas": []}
    assert node._slip_recovery_envelope_allowed(120.0, 30.0) is True

    globals_dict = node._slip_recovery_envelope_allowed.__func__.__globals__
    globals_dict["segment_allowed_with_clearance"] = lambda *args: False
    assert node._slip_recovery_envelope_allowed(120.0, 30.0) is False


def test_traction_watchdog_pauses_on_zero_wheel_feedback():
    node, namespace = make_node()
    node._boundary_drive_stamp_ns = 0
    node._boundary_drive_velocity = (0.0, 0.0)
    node.nav_context["traction_loss_since"] = time.monotonic() - 2.0

    assert node._update_traction_watchdog(-60.0, 73.0) is True

    assert node.nav_context["pause_reason"] == "traction_lost"
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert "traction_lost" in namespace["MANUAL_INTERVENTION_PAUSE_REASONS"]
    assert node.publish_stop_speed.called


def test_traction_watchdog_resets_when_wheels_move():
    node, _ = make_node()
    node._boundary_drive_stamp_ns = 0
    node._boundary_drive_velocity = (0.20, 0.0)
    node.nav_context["traction_loss_since"] = time.monotonic() - 2.0

    assert node._update_traction_watchdog(-60.0, 73.0) is False
    assert node.nav_context["traction_loss_since"] is None


def test_resume_gate_requires_heading_and_lateral_convergence():
    node, _ = make_node()
    node._boundary_drive_receive_monotonic = time.monotonic()
    node.calculate_lateral_error.return_value = 0.0
    node.imu_yaw = 90.0
    assert node._motion_resume_gate(time.monotonic()) == "ok"

    node.imu_yaw = 0.0
    assert node._motion_resume_gate(time.monotonic()) == "calibrate"

    node.imu_yaw = 90.0
    # 横向放行阈值现在是 POST_CALIB_RELEASE_LATERAL_M=0.5m，0.30m 属可放行范围。
    node.calculate_lateral_error.return_value = 0.60
    assert node._motion_resume_gate(time.monotonic()) == "calibrate"


def test_resume_gate_uses_feedback_receive_time_not_header_stamp():
    node, _ = make_node()
    node.calculate_lateral_error.return_value = 0.0
    node.last_state = "HOLD"
    node._boundary_stop_monotonic = time.monotonic() - 10.0

    # header 时间戳比接收时刻旧约 0.35s 属正常运行状态，不应阻断恢复。
    node._boundary_drive_stamp_ns = int(time.monotonic() * 1e9) - 350_000_000
    node._boundary_drive_receive_monotonic = time.monotonic()
    assert node._motion_resume_gate(time.monotonic()) == "ok"

    # 反馈停发但底盘保持 HOLD：按已停车放行，避免静止时电机不再刷新
    # 采样戳造成恢复门控永久阻断。
    node._boundary_drive_receive_monotonic = time.monotonic() - 6.0
    assert node._motion_resume_gate(time.monotonic()) == "ok"

    # 反馈停发时不再以底盘状态作为阻塞依据：HOLD 与手动模式都放行。
    node.last_state = "NORMAL"
    assert node._motion_resume_gate(time.monotonic()) == "ok"

    # 新鲜反馈且明确仍在运动时仍阻断，等待自行停稳。
    node.last_state = "HOLD"
    node._boundary_drive_receive_monotonic = time.monotonic()
    node._boundary_drive_velocity = (0.2, 0.0)
    assert node._motion_resume_gate(time.monotonic()) == "blocked"

    # 低速残留（0.02m/s）不再视为未停稳，允许人工放行后恢复。
    node._boundary_drive_velocity = (0.02, 0.0)
    assert node._motion_resume_gate(time.monotonic()) == "ok"

    # 从未收到反馈也不再阻断。
    node._boundary_drive_velocity = (0.0, 0.0)
    node._boundary_drive_receive_monotonic = None
    assert node._motion_resume_gate(time.monotonic()) == "ok"


def test_force_bearing_recovery_alignment_is_relaxed_and_rate_limited():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    assert "FORCE_BEARING_RECOVERY_ALIGN_DEG" in source
    assert (
        'declare_parameter(\n            "force_bearing_recovery_alignment_deg",'
        in source
    )
    block = source[source.index(
        "alignment_heading = self._body_heading_for_drive_direction("
    ):][:3200]
    leg = source[source.index("def _recovery_leg_speed("):source.index("def _record_waypoint_overshoot(")]
    assert "force_bearing_recovery_alignment_deg" in leg
    assert "FORCE_BEARING_ALIGN_COOLDOWN_SEC" in block
    assert "FORCE_BEARING_ALIGN_MIN_PROGRESS_M" in block
    assert "FORCE_BEARING_ALIGN_RESET_PROGRESS_M" in block
    assert "force_bearing_recalib_count" in block


def test_traction_protection_can_be_disabled_at_runtime():
    node, _ = make_node()
    node.enable_traction_protection = False
    node.nav_context["traction_loss_since"] = time.monotonic() - 5.0

    assert node._update_traction_watchdog(-60.0, 73.0) is False
    assert node.nav_context["traction_loss_since"] is None

    source = SOURCE_PATH.read_text(encoding="utf-8")
    assert 'declare_parameter("enable_traction_protection", False)' in source


def test_bridge_recovery_heading_guard_returns_for_rebuild_not_complete():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    start = source.index(
        'if self.nav_context.pop("bridge_recovery_heading_guard", False):'
    )
    end = source.index(
        "if abs(heading_err) > HEADING_ABNORMAL_THRESHOLD:", start
    )
    guard = source[start:end]
    assert "yield (0.0, 0.0)" in guard
    assert "return" in guard

    stop_iteration = source[source.index("except StopIteration:"):]
    stop_iteration = stop_iteration[:stop_iteration.index("except Exception")]
    assert "NavState.WAYPOINT_CALIB" in stop_iteration
    assert stop_iteration.index("NavState.WAYPOINT_CALIB") < (
        stop_iteration.index("finish_navigation_task()")
    )


def test_path_blocked_resume_gate_and_traction_watchdog_are_wired():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    retry_block = source[
        source.index("def _service_geofence_path_retry"):
        source.index("def _pause_geofence_recovery_path_blocked")
    ]
    assert "_motion_resume_gate" in retry_block
    assert "_gate_resume_or_start_calibration" in retry_block
    assert "_reset_heading_abnormal_tracking" in retry_block

    pause_block = source[
        source.index("def _pause_geofence_recovery_path_blocked"):][:500]
    assert "_reset_heading_abnormal_tracking" in pause_block

    navigation = source[source.index("def multi_waypoint_nav_generator"):]
    assert "_update_traction_watchdog" in navigation
