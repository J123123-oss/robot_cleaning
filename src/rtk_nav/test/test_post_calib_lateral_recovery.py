"""校准后横向回线的成功/失败判定回归。

现场航点 8：航向校准误差 0.35°，但横向偏差仍有 +0.566m；旧逻辑在回线
超时/达到距离时无条件打印“恢复正常路径跟踪”，随后 Stanley 大差速画弧
并触发围栏 1024。这里锁定新的放行条件：回线必须真正收敛，否则停车暂停。
"""

import ast
import json
import math
import time
from pathlib import Path

import pytest
from unittest.mock import Mock

PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE_PATH = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"

METHOD_NAMES = {
    "normalize_angle",
    "calculate_bearing",
    "_activate_post_calib_bearing_hold",
    "_clear_post_calib_bearing_hold",
    "_clear_post_calib_bearing_startup_state",
    "_clear_post_calib_lateral_recovery",
    "_fail_post_calib_lateral_recovery",
    "_log_post_calib_recovery_truncated",
    "_post_calib_recovery_heartbeat_text",
    "_post_calib_recovery_motion_stalled",
    "_post_calib_feedback_fresh",
    "_resume_feedback_still_moving",
    "_pause_post_calib_feedback_wait",
    "_service_post_calib_feedback_wait",
    "_accumulate_post_calib_recovery_odom",
    "_waypoint_low_clearance_recovery_allowed",
    "_service_post_calib_internal_retry",
    "_pending_post_calib_plan_fallback",
    "_calib_restricted_entry_safe",
    "_start_post_calib_restricted_entry",
    "_post_calib_brush_held_off",
    "_update_post_calib_bearing_hold",
    "_update_post_calib_lateral_recovery",
    "_post_calib_retrigger_allowed",
    "_post_calib_trigger_confirmed",
    "_post_calib_recovery_handoff_allowed",
    "_handoff_post_calib_recovery",
    "_classify_post_calib_lateral_recovery",
    "_start_post_calib_large_slip_calibration",
    "_pause_post_calib_invalid_lateral_error",
    "_distance_between_lonlat",
    "_segment_recovery_clearance_levels",
    "_point_clearance_level",
    "_post_calib_anchor_return_target",
    "_start_post_calib_anchor_return",
    "_run_post_calib_anchor_return",
    "_finish_post_calib_anchor_return",
    "_parse_post_calib_trigger_metadata",
    "_post_calib_lateral_recovery_trigger_for_current_area",
    "_post_calib_lateral_recovery_effective_trigger",
    "_reset_waypoint_tracking",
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
        and item.name in {"ControlMode", "NavState", "CalibOrigin", "RetreatResult"}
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
    namespace = {"math": math, "time": time, "json": json}
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


class FakeTime:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds


def test_recovery_hands_off_within_release_gate_instead_of_failing():
    namespace = load_navigation()
    node = namespace["Navigation"]()
    node.nav_context = {}
    node.current_gps = (120.0, 30.0)
    node.get_logger = lambda: Mock()

    assert node._post_calib_recovery_handoff_allowed(0.214, 0.53)
    assert not node._post_calib_recovery_handoff_allowed(0.4, 0.2)
    assert not node._post_calib_recovery_handoff_allowed(None, 0.5)
    # 通道 2：够不到放行门限但明显改善的滑移也允许交接（0.60 上限、0.05 改善量）。
    assert node._post_calib_recovery_handoff_allowed(0.60, 0.90)
    assert not node._post_calib_recovery_handoff_allowed(0.61, 0.90)
    assert not node._post_calib_recovery_handoff_allowed(0.55, 0.58)

    node.nav_context = {"post_calib_recovery_retry_count": 0}
    assert node._handoff_post_calib_recovery(
        0.214, 0.85, 6.0, "回线超时6.0s未精确收敛"
    ) is False
    assert node.nav_context["post_calib_recovery_phase"] == "SUCCESS"
    assert node.nav_context["post_calib_brush_hold_off"] is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False


def test_recovery_runs_when_bearing_only_startup_protection_is_disabled():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    assert 'declare_parameter("enable_post_calib_bearing_hold", False)' in source
    assert "enable_post_calib_bearing_hold" in source
    assert "_update_post_calib_lateral_recovery" in source


def test_clearing_startup_hold_does_not_clear_lateral_recovery():
    node, _namespace = make_node()
    node.nav_context["post_calib_lateral_recovery_active"] = True

    node._clear_post_calib_bearing_startup_state()

    assert node.nav_context["post_calib_bearing_hold_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_active"] is True


def test_lateral_recovery_can_compute_bearing_without_startup_hold():
    node, namespace = make_node()
    node.enable_post_calib_bearing_hold = False
    node.nav_context["post_calib_bearing_hold_active"] = False
    node.stanley_path_start = (120.0, 30.0)
    node.post_calib_lateral_recovery_trigger_m = 0.3
    node.calculate_lateral_error = lambda *_args: 0.4
    node.calculate_bearing = lambda *_args: 90.0
    node._post_calib_recovery_motion_stalled = lambda *_args: False
    node._accumulate_post_calib_recovery_odom = lambda *_args: None
    node._post_calib_trigger_confirmed = lambda *_args: True
    node._post_calib_retrigger_allowed = lambda *_args: True
    node._position_sample_trusted = False
    node._is_bridge_entry_waypoint = lambda: False
    node._is_bridge_approach_waypoint = lambda: False
    node.nav_context["target_waypoint"] = (120.0, 30.001, 90.0)
    node.current_waypoint_idx = 1
    node.enable_geofence = False
    node.nav_context["post_calib_recovery_trigger_samples"] = 2
    node.nav_context["post_calib_recovery_trigger_waypoint_idx"] = 1
    node.gps_update_sequence = 3

    assert node._update_post_calib_bearing_hold(
        30.0, 120.0, 30.001, 120.0, 9.0, "FORWARD"
    ) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    assert node.nav_context["post_calib_bearing_hold_target"] < 90.0


def test_control_output_keeps_recovery_active_when_startup_hold_is_disabled():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    block = source[
        source.index("post_calib_lateral_recovery = self.nav_context.get("):
        source.index("effective_direction = self._resolve_waypoint_control_heading")
    ]
    assert "post_calib_control = post_calib_bearing or post_calib_lateral_recovery" in block
    assert "if post_calib_control:" in block



def test_launch_exposes_bearing_only_startup_protection_switch():
    launch_source = (PACKAGE_ROOT / "launch" / "run.launch.py").read_text(
        encoding="utf-8"
    )
    assert '"enable_post_calib_bearing_hold"' in launch_source
    assert "LaunchConfiguration('enable_post_calib_bearing_hold')" in launch_source


class FakeClock:
    def now(self):
        return FakeTime(time.time_ns())


class FakeLogger:
    def __init__(self):
        self.infos = []
        self.errors = []

    def info(self, *args, **kwargs):
        self.infos.append(" ".join(str(arg) for arg in args))

    def warn(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        self.errors.append(" ".join(str(arg) for arg in args))

    def debug(self, *args, **kwargs):
        pass


def make_node(lateral_error=0.0):
    namespace = load_navigation()
    node = namespace["Navigation"]()
    node.enable_post_calib_bearing_hold = True
    node.nav_context = {
        "post_calib_bearing_hold_pending": False,
        "post_calib_bearing_hold_active": True,
        "post_calib_bearing_hold_start_time": None,
        "post_calib_bearing_hold_start_distance": 10.0,
        "post_calib_bearing_hold_target": None,
        "post_calib_lateral_recovery_active": False,
        "post_calib_lateral_recovery_limited_active": False,
        "post_calib_lateral_recovery_start_time": None,
        "post_calib_lateral_recovery_motion_start_time": None,
        "post_calib_lateral_recovery_start_distance": None,
        "post_calib_lateral_recovery_correction_deg": 0.0,
        "post_calib_lateral_recovery_lateral_error": None,
        "post_calib_lateral_recovery_max_heading_deg": 20.0,
        "post_calib_lateral_recovery_failed": False,
        "post_calib_lateral_recovery_initial_error": None,
        "post_calib_lateral_recovery_samples": 0,
        "post_calib_lateral_recovery_sample_seq": None,
        "post_calib_lateral_recovery_stall_since": None,
        "post_calib_lateral_recovery_moved_m": 0.0,
        "post_calib_recovery_phase": "IDLE",
        "post_calib_recovery_retry_count": 0,
        "post_calib_recovery_terminal": False,
        "post_calib_recovery_attempt_id": 0,
        "post_calib_recovery_start_position": None,
        "post_calib_recovery_last_position": None,
        "post_calib_recovery_retry_due": 0.0,
        "post_calib_recovery_wait_logged": False,
        "post_calib_recovery_last_failure": None,
        "post_calib_brush_resume_pending": False,
        "post_calib_brush_resume_position": None,
        "post_calib_brush_hold_off": False,
        "geofence_post_calib_plan_state": None,
        "geofence_post_calib_plan_failure_key": None,
        "geofence_post_calib_plan_result": None,
        "pause_reason": None,
        "nav_state": namespace["NavState"].WAYPOINT_MOVE,
    }
    node.stanley_path_start = (0.0, 0.0)
    node.gps_update_sequence = 1
    node._position_sample_trusted = True
    node.current_gps = None
    node.current_waypoint_idx = 0
    node.brush_active = False
    node._last_motor_left = 0.0
    node._last_motor_right = 0.0
    node._boundary_drive_stamp_ns = None
    node._boundary_drive_receive_monotonic = time.monotonic()
    node._boundary_drive_velocity = (0.0, 0.0)
    node.get_clock = lambda: FakeClock()
    node.nav_running = True
    node.lateral_error = lateral_error
    node.post_calib_lateral_recovery_trigger_m = 0.3
    node.calculate_lateral_error = lambda pos, start, end: node.lateral_error
    node.calculate_bearing = Mock(return_value=45.0)
    node._is_bridge_entry_waypoint = lambda: False
    node._is_bridge_approach_waypoint = lambda: False
    node.logger = FakeLogger()
    node.get_logger = lambda: node.logger
    node.publish_nav_state = Mock()
    node.publish_stop_speed = Mock()
    node.set_rtk_error_bits = Mock()
    node._boundary_chassis_stopped = Mock(return_value=False)
    node._start_post_calib_internal_retry = Mock()
    node._get_waypoint_calibration_heading = Mock(return_value=90.0)
    node._create_calibration_generator = Mock(return_value=iter(()))
    return node, namespace


def update(node, distance=10.0, direction="FORWARD"):
    return node._update_post_calib_bearing_hold(
        0.0,
        0.0,
        1.0,
        1.0,
        distance,
        direction,
    )


def start_recovery(node, lateral=0.566, distance=10.0):
    node.lateral_error = lateral
    assert update(node, distance=distance) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    return node.nav_context["post_calib_lateral_recovery_start_time"]


def test_defaults_use_half_meter_trigger_and_release_gate():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    constants = {}
    for item in tree.body:
        if (
            isinstance(item, ast.Assign)
            and len(item.targets) == 1
            and isinstance(item.targets[0], ast.Name)
            and isinstance(item.value, ast.Constant)
        ):
            constants[item.targets[0].id] = item.value.value

    assert constants["CALIB_SEGMENT_TURN_DEG"] == 45.0
    assert constants["CALIB_POSITION_CORRECTION_TRIGGER_M"] == 0.12
    assert constants["POST_CALIB_RELEASE_LATERAL_M"] == 0.5
    assert constants["POST_CALIB_LATERAL_RECOVERY_TRIGGER_M"] == 0.5
    assert constants["POST_CALIB_LATERAL_RECOVERY_MIN_SAMPLES"] == 3


def test_layered_recovery_tiers_use_small_medium_and_large_slip_boundaries():
    node, namespace = make_node()

    assert node._classify_post_calib_lateral_recovery(0.35) == "STANLEY"
    assert node._classify_post_calib_lateral_recovery(0.3501) == "RECOVERY"
    assert node._classify_post_calib_lateral_recovery(0.60) == "RECOVERY"
    assert node._classify_post_calib_lateral_recovery(0.6001) == "LARGE_RECOVERY"
    assert namespace["POST_CALIB_SMALL_SLIP_MAX_M"] == pytest.approx(0.35)
    assert namespace["POST_CALIB_LARGE_SLIP_MIN_M"] == pytest.approx(0.60)


def test_layered_recovery_rejects_non_finite_lateral_error():
    node, _ = make_node()

    assert node._classify_post_calib_lateral_recovery(float("nan")) == "PAUSE"
    assert node._classify_post_calib_lateral_recovery(float("inf")) == "PAUSE"


def test_large_slip_starts_one_segmented_recalibration_before_recovery():
    node, namespace = make_node(lateral_error=0.61)
    node.nav_context["post_calib_bearing_hold_active"] = True
    node.nav_context["post_calib_large_slip_recalibration_done"] = False
    node.nav_context["target_waypoint"] = (1.0, 1.0, 90.0)
    node._create_calibration_generator = Mock(return_value=iter(()))

    assert node._start_post_calib_large_slip_calibration(
        (1.0, 1.0, 90.0)
    ) is True
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_CALIB
    assert node.nav_context["is_angle_recalib"] is True
    assert node.nav_context["calib_origin"] == namespace["CalibOrigin"].WAYPOINT_FINAL
    assert node.nav_context["post_calib_large_slip_recalibration_done"] is True
    assert node.nav_context["post_calib_bearing_hold_active"] is False
    node._create_calibration_generator.assert_called_once()


def test_large_slip_update_routes_to_calibration_before_recovery():
    node, namespace = make_node(lateral_error=0.61)
    node.nav_context["post_calib_bearing_hold_active"] = True
    node.nav_context["target_waypoint"] = (1.0, 1.0, 90.0)

    assert update(node) is True
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_CALIB
    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_large_slip_recalibration_done"] is True
    assert node.publish_stop_speed.called


def test_non_finite_lateral_error_enters_pause_and_stops():
    node, namespace = make_node(lateral_error=float("nan"))

    assert node._pause_post_calib_invalid_lateral_error() is False
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_invalid_lateral_error"
    )
    assert node.publish_stop_speed.called


def test_small_slip_is_handed_to_stanley_without_recovery():
    node, _ = make_node(lateral_error=0.30)

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert not any("反向补偿回清扫线" in message for message in node.logger.infos)


def test_medium_slip_enters_recovery_and_large_slip_is_marked():
    node, _ = make_node(lateral_error=0.40)

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    assert node.nav_context["post_calib_lateral_recovery_tier"] == "RECOVERY"

    assert node._classify_post_calib_lateral_recovery(0.61) == "LARGE_RECOVERY"


def test_segmented_position_correction_is_evaluated_before_layered_recovery():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    correction = source.index("POSITION_CORRECTION")
    tier = source.index("_classify_post_calib_lateral_recovery")
    assert correction < tier


def test_calib_drift_tolerance_stays_loose_and_guards_both_gates():
    """CALIB_POSITION_DRIFT_TOLERANCE 同时是"能否跳过最终回位"和"硬失败"门限。

    2026-12-10 现场 49 次"跳过最终回位"的 drift 在 0.00~0.34m：收到 0.25/0.30
    会让其中 11/9 次（22%/18%）改为先平移回位、再因仍超差报 128 停车；而平移
    回位只沿航向纠偏，横向残差本来就"留待后续航段处理"，收紧换不来横向精度
    （12 月记录：正是因为收紧会在斜坡上无限重转，才把放行交给
    POST_CALIB_RELEASE_LATERAL_M）。这里锁住 1.0、并锁住它被两处共用。
    """
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    constants = {
        item.targets[0].id: item.value.value
        for item in tree.body
        if isinstance(item, ast.Assign)
        and len(item.targets) == 1
        and isinstance(item.targets[0], ast.Name)
        and isinstance(item.value, ast.Constant)
    }
    assert constants["CALIB_POSITION_DRIFT_TOLERANCE"] == 1.0
    source = SOURCE_PATH.read_text(encoding="utf-8")
    assert source.count("drift > CALIB_POSITION_DRIFT_TOLERANCE") == 2
def test_lateral_error_within_release_gate_does_not_start_recovery():
    node, _ = make_node()
    node.lateral_error = 0.148

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_brush_hold_off"] is False


def test_lateral_error_above_release_gate_starts_recovery():
    node, _ = make_node()
    node.lateral_error = 0.566

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    assert any(
        "超过触发阈值0.35m" in message for message in node.logger.infos
    )


def test_recovery_trigger_requires_two_fresh_samples_above_threshold():
    node, _ = make_node()
    node.nav_context.update({
        "post_calib_recovery_trigger_waypoint_idx": None,
        "post_calib_recovery_trigger_sample_seq": None,
        "post_calib_recovery_trigger_samples": 0,
    })
    node.lateral_error = 0.51

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False

    node.gps_update_sequence += 1
    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True


def test_recovery_trigger_counter_resets_only_below_small_slip_boundary():
    node, _ = make_node()
    node.nav_context.update({
        "post_calib_recovery_trigger_waypoint_idx": None,
        "post_calib_recovery_trigger_sample_seq": None,
        "post_calib_recovery_trigger_samples": 0,
    })
    node.lateral_error = 0.51
    assert update(node) is True
    node.lateral_error = 0.34
    node.gps_update_sequence += 1
    assert update(node) is True
    node.lateral_error = 0.40
    node.gps_update_sequence += 1
    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    node.gps_update_sequence += 1
    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True


def test_active_recovery_is_not_retriggered_every_control_cycle():
    node, _ = make_node()
    start_recovery(node, lateral=0.56)
    attempt_id = node.nav_context["post_calib_recovery_attempt_id"]
    start_time = node.nav_context["post_calib_lateral_recovery_start_time"]
    start_distance = node.nav_context[
        "post_calib_lateral_recovery_start_distance"
    ]
    info_count = len(node.logger.infos)

    for _ in range(5):
        assert update(node, distance=9.5) is True

    assert node.nav_context["post_calib_recovery_attempt_id"] == attempt_id
    assert node.nav_context["post_calib_lateral_recovery_start_time"] == start_time
    assert node.nav_context[
        "post_calib_lateral_recovery_start_distance"
    ] == start_distance
    assert len(node.logger.infos) == info_count


def test_recovery_timeout_without_convergence_enters_pause():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566)
    over = namespace["POST_CALIB_LATERAL_RECOVERY_TIMEOUT"] + 1.0
    node.nav_context["post_calib_lateral_recovery_start_time"] = (
        time.monotonic() - over
    )
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
        time.monotonic() - over
    )
    node.gps_update_sequence += 1

    assert update(node) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )
    assert node.nav_context["post_calib_lateral_recovery_failed"] is True
    assert node.nav_context["post_calib_recovery_phase"] == "PAUSE_RETRY"
    assert node.nav_context["post_calib_recovery_terminal"] is False
    assert node.nav_context["post_calib_recovery_retry_count"] == 1
    assert node.nav_context["post_calib_bearing_hold_active"] is False
    assert node.publish_stop_speed.called
    assert not node.set_rtk_error_bits.called
    assert any("未达到放行阈值0.50m" in message for message in node.logger.errors)
    assert not any("恢复正常路径跟踪" in message for message in node.logger.infos)


def test_planning_pending_time_is_excluded_from_motion_timeout():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566)
    timeout = namespace["POST_CALIB_LATERAL_RECOVERY_TIMEOUT"]
    # 规划尚未返回：motion_start=None，未到运动超时不应失败。
    node.nav_context["post_calib_lateral_recovery_start_time"] = (
        time.monotonic() - (timeout - 1.0)
    )
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = None

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True

    # 规划返回、开始运动后超过超时时间才失败。
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
        time.monotonic() - (timeout + 1.0)
    )
    assert update(node) is False


def test_stale_sample_stamp_with_fresh_receive_still_counts_as_motion():
    """采样戳比接收时刻旧 0.42s、但实测速度非零：仍算有运动。"""
    node, namespace = make_node()
    node._last_motor_left = 12.0
    node._last_motor_right = -12.0
    node._boundary_drive_stamp_ns = (
        node.get_clock().now().nanoseconds
        - int((namespace["POST_CALIB_LATERAL_RECOVERY_FEEDBACK_MAX_AGE_SEC"] + 0.1) * 1e9)
    )
    node._boundary_drive_receive_monotonic = time.monotonic()
    node._boundary_drive_velocity = (0.314, -0.066)

    assert node._post_calib_recovery_motion_stalled(
        time.monotonic(), 0.0
    ) is False
    assert node.nav_context["post_calib_lateral_recovery_stall_since"] is None


def test_stopped_feedback_is_not_treated_as_no_motion():
    """反馈停发不再直接判无运动，由回线超时与距离上限兜底。"""
    node, _ = make_node()
    node._last_motor_left = 12.0
    node._last_motor_right = -12.0
    node._boundary_drive_receive_monotonic = time.monotonic() - 5.0
    node._boundary_drive_velocity = (0.0, 0.0)

    assert node._post_calib_recovery_motion_stalled(
        time.monotonic(), 0.0
    ) is False
    assert node.nav_context["post_calib_lateral_recovery_stall_since"] is None


def test_fresh_zero_feedback_still_uses_stall_timer():
    node, namespace = make_node()
    node._last_motor_left = 12.0
    node._last_motor_right = -12.0
    node._boundary_drive_stamp_ns = node.get_clock().now().nanoseconds
    node._boundary_drive_velocity = (0.0, 0.0)
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
        time.monotonic() - 5.0
    )

    assert node._post_calib_recovery_motion_stalled(
        time.monotonic(), 0.0
    ) is False
    assert node.nav_context["post_calib_lateral_recovery_stall_since"] is not None
    # 模拟这段停顿期间反馈仍在持续到达（零速），超过 STALL_SEC 才判停顿。
    later = time.monotonic() + namespace["POST_CALIB_LATERAL_RECOVERY_STALL_SEC"] + 0.01
    node._boundary_drive_receive_monotonic = later - 0.05
    assert node._post_calib_recovery_motion_stalled(later, 0.0) is True


def test_stale_feedback_wait_recovers_without_consuming_retry():
    """底盘反馈短时断流等待恢复，不进入回线失败重试或终态。"""
    node, namespace = make_node()
    now = time.monotonic()
    node.nav_context.update({
        "nav_state": namespace["NavState"].PAUSE,
        "pause_reason": "post_calib_recovery_feedback_stale",
        "post_calib_recovery_feedback_wait_since": now - 1.0,
        "post_calib_recovery_retry_count": 0,
        "post_calib_recovery_phase": "FEEDBACK_WAIT",
        "post_calib_lateral_recovery_active": True,
    })
    node._boundary_drive_receive_monotonic = now - 0.5
    node._boundary_chassis_stopped.return_value = False

    assert node._service_post_calib_feedback_wait(now) is True
    assert node.nav_context["post_calib_recovery_retry_count"] == 0
    assert node.nav_context["post_calib_recovery_phase"] == "FEEDBACK_WAIT"

    node._boundary_drive_receive_monotonic = now
    assert node._service_post_calib_feedback_wait(now + 0.01) is True
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["post_calib_recovery_phase"] == "RUNNING"
    assert node.nav_context["post_calib_recovery_retry_count"] == 0
    assert node.nav_running is False


def test_stale_feedback_wait_expires_without_holding():
    """反馈等待超过 10 秒只暂停并报告，不能伪装成回线失败锁存。"""
    node, namespace = make_node()
    now = time.monotonic()
    node.nav_context.update({
        "nav_state": namespace["NavState"].PAUSE,
        "pause_reason": "post_calib_recovery_feedback_stale",
        "post_calib_recovery_feedback_wait_since": now - 11.0,
        "post_calib_recovery_retry_count": 0,
        "post_calib_recovery_phase": "FEEDBACK_WAIT",
        "post_calib_lateral_recovery_active": True,
    })
    node._boundary_drive_receive_monotonic = now - 11.0
    node._boundary_chassis_stopped.return_value = True

    assert node._service_post_calib_feedback_wait(now) is True
    assert node.nav_context["post_calib_recovery_retry_count"] == 0
    assert node.nav_context["post_calib_recovery_terminal"] is False
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert any("反馈等待超过" in message for message in node.logger.errors)


def test_planning_timeout_has_distinct_reason():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566)
    node.nav_context["post_calib_lateral_recovery_start_time"] = (
        time.monotonic() - 11.0
    )
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = None

    assert update(node) is False
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert any("回线规划" in message for message in node.logger.errors)


def test_recovery_distance_exhausted_without_convergence_enters_pause():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566, distance=10.0)

    # 回线距离按到目标距离的减少量计算，已达到 2m 上限但横向误差未收敛。
    assert update(node, distance=8.0) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )
    assert any("仍未收敛" in message for message in node.logger.errors)


def test_handoff_allows_release_lateral_error_without_further_improvement():
    """误差已在 0.50m 放行门限内时，回线超时应交给 Stanley。"""
    node, _ = make_node()
    assert node._post_calib_recovery_handoff_allowed(0.37, 0.56) is True


def test_recovery_worsening_lateral_error_enters_pause():
    node, namespace = make_node()
    start_recovery(node, lateral=0.56)
    node.lateral_error = 0.80
    node.gps_update_sequence += 1

    assert update(node) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )
    assert any("持续恶化" in message for message in node.logger.errors)


def test_recovery_success_requires_three_new_trusted_samples():
    node, _ = make_node()
    start_recovery(node, lateral=0.56)
    node.lateral_error = 0.05

    # 第 1、2 个新样本仍不足以确认收敛。
    for _ in range(2):
        node.gps_update_sequence += 1
        assert update(node) is True
        assert node.nav_context["post_calib_lateral_recovery_active"] is True

    node.gps_update_sequence += 1
    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_failed"] is False
    assert node.nav_context["post_calib_recovery_phase"] == "SUCCESS"
    assert node.nav_context["post_calib_brush_resume_pending"] is True
    assert node.nav_context["post_calib_brush_hold_off"] is True
    assert any("横向回线完成" in message for message in node.logger.infos)
    assert any("横向误差收敛，恢复WAYPOINT_MOVE" in message for message in node.logger.infos)


def test_recovery_sample_counter_ignores_repeated_rtk_sequence():
    node, _ = make_node()
    start_recovery(node, lateral=0.56)
    node.lateral_error = 0.05

    assert update(node) is True  # 同一 gps_update_sequence 不累计
    assert node.nav_context["post_calib_lateral_recovery_samples"] == 0
    assert node.nav_context["post_calib_lateral_recovery_active"] is True


def test_near_target_hold_end_within_shared_handoff_gate_keeps_running():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566, distance=10.0)

    assert update(node, distance=1.2) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["post_calib_recovery_phase"] == "SUCCESS"
    assert any("0.60m交接门限" in message for message in node.logger.infos)


def test_near_target_hold_end_above_shared_handoff_gate_enters_pause():
    node, namespace = make_node()
    start_recovery(node, lateral=0.59, distance=10.0)
    node.lateral_error = 0.61

    assert update(node, distance=1.2) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )
    assert any("超过0.60m交接门限" in message for message in node.logger.errors)


def test_near_target_hold_end_with_small_lateral_error_keeps_running():
    node, namespace = make_node()
    start_recovery(node, lateral=0.56, distance=10.0)
    node.lateral_error = 0.10

    assert update(node, distance=1.2) is False

    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE
    assert node.nav_context["post_calib_bearing_hold_active"] is False
    assert node.nav_context["post_calib_lateral_recovery_failed"] is False
    assert not node.publish_stop_speed.called


def test_call_site_stops_before_stanley_when_recovery_failed():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    start = source.index(
        'post_calib_bearing = self._update_post_calib_bearing_hold('
    )
    block = source[start:start + 1200]
    assert 'pop(\n                    "post_calib_lateral_recovery_failed", False\n                )' in block
    assert "current_nav_state = NavState.PAUSE" in block
    assert "yield (0.0, 0.0)" in block
    assert "continue" in block

    stanley_start = source.index(
        "left_speed, right_speed = self.stanley_steering_control(",
        source.index("stanley_path_direction = path_direction"),
    )
    stanley_block = source[stanley_start:stanley_start + 700]
    assert "path_direction=stanley_path_direction" in stanley_block
    assert "velocity=stanley_base_speed" in stanley_block


def test_recovery_stall_without_motion_fails_first_attempt():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566)
    assert node.brush_active is False
    assert node.nav_context["brush_active"] is False

    node._last_motor_left = 15.6
    node._last_motor_right = -15.6
    node._boundary_drive_stamp_ns = time.time_ns()
    node._boundary_drive_velocity = (0.0, 0.54)
    node.nav_context["post_calib_lateral_recovery_stall_since"] = (
        time.monotonic() - 2.0
    )
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
        time.monotonic() - 5.0
    )

    assert update(node) is False
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )
    assert node.nav_context["post_calib_recovery_phase"] == "PAUSE_RETRY"
    assert node.nav_context["post_calib_recovery_retry_count"] == 1
    assert node.brush_active is False
    assert any("无有效运动" in message for message in node.logger.errors)
    assert any("cmd=(+15.6,-15.6)" in message for message in node.logger.errors)


def test_second_stall_failure_is_terminal_and_holds_once():
    node, namespace = make_node()
    start_recovery(node, lateral=0.566)
    node.nav_context["post_calib_recovery_retry_count"] = 1

    node._last_motor_left = 15.6
    node._last_motor_right = -15.6
    node._boundary_drive_stamp_ns = time.time_ns()
    node._boundary_drive_velocity = (0.0, 0.54)
    node.nav_context["post_calib_lateral_recovery_stall_since"] = (
        time.monotonic() - 2.0
    )
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
        time.monotonic() - 5.0
    )

    assert update(node) is False
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == (
        "post_calib_lateral_recovery_failed"
    )
    assert node.nav_context["post_calib_recovery_phase"] == "TERMINAL"
    assert node.nav_context["post_calib_recovery_terminal"] is True
    assert node.nav_context["post_calib_recovery_retry_count"] == 2
    assert node.nav_context["post_calib_recovery_last_failure"] == "NO_MOTION"
    assert node.brush_active is False
    assert node.set_rtk_error_bits.called
    assert any("重试耗尽" in message for message in node.logger.errors)
    assert any("128" in message for message in node.logger.errors)


def test_activation_preserves_retry_budget():
    node, _ = make_node()
    node.nav_context["post_calib_recovery_retry_count"] = 1
    node._activate_post_calib_bearing_hold()
    assert node.nav_context["post_calib_recovery_retry_count"] == 1


def test_repeated_activation_keeps_active_lateral_recovery_for_same_waypoint():
    node, _ = make_node()
    node.current_waypoint_idx = 3
    node.nav_context["post_calib_bearing_hold_waypoint"] = 3
    node.nav_context["post_calib_lateral_recovery_active"] = True
    node.nav_context["post_calib_bearing_hold_pending"] = True

    node._activate_post_calib_bearing_hold()

    assert node.nav_context["post_calib_lateral_recovery_active"] is True
    assert node.nav_context["post_calib_bearing_hold_pending"] is False

    node.current_waypoint_idx = 4
    node._activate_post_calib_bearing_hold()
    assert node.nav_context["post_calib_lateral_recovery_active"] is False


def test_near_point_allows_jitter_band_before_failing():
    node, _ = make_node()
    start_recovery(node, lateral=0.56, distance=10.0)
    node.lateral_error = 0.501
    assert update(node, distance=1.4) is False
    assert not node.nav_context["post_calib_recovery_terminal"]
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["post_calib_lateral_recovery_active"] is False


def test_low_clearance_recovery_requires_inside_segment_and_one_attempt():
    namespace = load_navigation()
    namespace["point_allowed_by_payload"] = lambda point, payload: True
    namespace["segment_allowed_by_payload"] = lambda start, end, payload: True
    node = namespace["Navigation"]()
    node.enable_geofence = True
    node.geofence_payload = {"areas": [], "bridges": []}
    node.current_waypoint_idx = 3
    node.nav_context = {"waypoint_low_clearance_attempt_waypoint": None}

    assert node._waypoint_low_clearance_recovery_allowed(
        (0.0, 0.0), (1.0, 0.0), 0.8
    ) is True
    assert node._waypoint_low_clearance_recovery_allowed(
        (0.0, 0.0), (1.0, 0.0), 1.2
    ) is False

    node.nav_context["waypoint_low_clearance_attempt_waypoint"] = 3
    assert node._waypoint_low_clearance_recovery_allowed(
        (0.0, 0.0), (1.0, 0.0), 0.8
    ) is False

    node.nav_context["waypoint_low_clearance_attempt_waypoint"] = None
    namespace["segment_allowed_by_payload"] = (
        lambda start, end, payload: False
    )
    assert node._waypoint_low_clearance_recovery_allowed(
        (0.0, 0.0), (1.0, 0.0), 0.8
    ) is False


def test_gps_travel_without_wheel_motion_still_counts_as_stall():
    node, namespace = make_node()
    start_recovery(node, lateral=0.56)
    node._last_motor_left = 15.6
    node._last_motor_right = -15.6
    node._boundary_drive_stamp_ns = time.time_ns()
    node._boundary_drive_velocity = (0.0, 0.0)
    node.nav_context["post_calib_lateral_recovery_moved_m"] = 0.695
    node.nav_context["post_calib_lateral_recovery_odom_m"] = 0.0
    node.nav_context["post_calib_lateral_recovery_stall_since"] = (
        time.monotonic() - 2.0
    )
    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
        time.monotonic() - 5.0
    )

    assert update(node) is False
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["post_calib_recovery_last_failure"] == "NO_MOTION"


def test_brush_held_off_while_recovery_active_or_failed():
    node, _ = make_node()
    assert node._post_calib_brush_held_off() is False
    node.nav_context["post_calib_lateral_recovery_active"] = True
    assert node._post_calib_brush_held_off() is True
    node.nav_context["post_calib_lateral_recovery_active"] = False
    node.nav_context["post_calib_lateral_recovery_failed"] = True
    assert node._post_calib_brush_held_off() is True
    node.nav_context["post_calib_lateral_recovery_failed"] = False
    node.nav_context["post_calib_brush_hold_off"] = True
    assert node._post_calib_brush_held_off() is True


def test_recovery_heartbeat_reports_command_feedback_and_moved():
    node, _ = make_node()
    node.nav_context["post_calib_lateral_recovery_moved_m"] = 0.01
    node._last_motor_left = 15.6
    node._last_motor_right = -15.6
    node._boundary_drive_velocity = (0.0, 0.54)
    text = node._post_calib_recovery_heartbeat_text()
    assert "recover_moved=0.010m" in text
    assert "recover_odom=" in text
    assert "recover_cmd=(+15.6,-15.6)" in text
    assert "recover_fb=v+0.000/w+0.540" in text


def test_internal_retry_does_not_wait_for_stale_stop_feedback():
    node, _ = make_node()
    node.nav_context.update({
        "post_calib_recovery_phase": "PAUSE_RETRY",
        "pause_reason": "post_calib_lateral_recovery_failed",
        "post_calib_recovery_terminal": False,
        "post_calib_recovery_retry_due": 0.0,
        "post_calib_recovery_wait_logged": False,
    })

    assert node._service_post_calib_internal_retry(time.monotonic()) is True
    assert node.publish_stop_speed.called
    node._start_post_calib_internal_retry.assert_called_once()
    assert not any("等待底盘停稳后重新规划" in message for message in node.logger.infos)


def test_internal_retry_does_not_start_when_terminal():
    node, _ = make_node()
    node.nav_context.update({
        "post_calib_recovery_phase": "PAUSE_RETRY",
        "pause_reason": "post_calib_lateral_recovery_failed",
        "post_calib_recovery_terminal": True,
        "post_calib_recovery_retry_due": 0.0,
    })
    node._boundary_chassis_stopped.return_value = True

    assert node._service_post_calib_internal_retry(time.monotonic()) is False
    node._start_post_calib_internal_retry.assert_not_called()


def test_terminal_pause_keeps_auto_resume_disabled_until_manual_confirm():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    publish_state = source[
        source.index("def publish_nav_state"):
        source.index("def publish_nav_context")
    ]
    assert "internal_retry_pause" in publish_state
    assert "post_calib_recovery_terminal" in publish_state
    assert "post_calib_recovery_retry_count" in publish_state
    confirm = source[
        source.index("def manual_intervention_ack_callback"):
        source.index("def _resume_manual_intervention_pause")
    ]
    assert "post_calib_recovery_terminal" in confirm
    assert "post_calib_recovery_retry_count" in confirm
    assert "POST_CALIB_RECOVERY_PHASE_IDLE" in confirm


def test_first_failure_keeps_auto_and_second_failure_switches_hold():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    fail = source[
        source.index("def _fail_post_calib_lateral_recovery"):
        source.index("def _service_post_calib_internal_retry")
    ]
    assert "POST_CALIB_RECOVERY_PHASE_PAUSE_RETRY" in fail
    assert "POST_CALIB_RECOVERY_PHASE_TERMINAL" in fail
    assert "self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)" in fail
    assert "保持AUTO/PAUSE" in fail
    assert "重试耗尽，切换HOLD并锁存128" in fail
    hold_callback = source[
        source.index("def state_callback"):
        source.index("def route_change_callback")
    ]
    assert "回线失败不再由HOLD自动放行AUTO" in hold_callback
    assert "保持终态等待人工AUTO" in hold_callback
    assert 'self.nav_context["operator_auto_accepted"] = True' in source


def test_restricted_entry_requires_safe_short_segment():
    node, namespace = make_node()
    node.enable_geofence = True
    node.geofence_payload = object()
    node.geofence_recovery_clearance_m = 0.2
    node.current_gps = (111.47, 35.68)
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    allowed = Mock(return_value=True)
    namespace["segment_allowed_with_clearance"] = allowed
    namespace["offset_latlon_by_heading"] = Mock(
        return_value=(111.47001, 35.68)
    )

    assert node._calib_restricted_entry_safe((111.471, 35.68, 180.0)) is True
    allowed.return_value = False
    assert node._calib_restricted_entry_safe((111.471, 35.68, 180.0)) is False


def test_start_restricted_entry_clears_correction_and_reuses_brush_resume():
    node, namespace = make_node()
    node.enable_geofence = True
    node.geofence_payload = object()
    node.geofence_recovery_clearance_m = 0.2
    node.current_gps = (111.47, 35.68)
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    namespace["segment_allowed_with_clearance"] = Mock(return_value=True)
    namespace["offset_latlon_by_heading"] = Mock(
        return_value=(111.47001, 35.68)
    )
    node.nav_context["post_calib_lateral_recovery_active"] = True
    node.nav_context["post_calib_brush_hold_off"] = True

    assert node._start_post_calib_restricted_entry((111.471, 35.68, 90.0)) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False
    assert node.nav_context["post_calib_recovery_blocked_straight_active"] is True
    assert node.nav_context["post_calib_bearing_hold_target"] == 90.0
    assert node.nav_context["post_calib_brush_resume_pending"] is True
    assert node.nav_context["post_calib_brush_resume_position"] == (111.47, 35.68)


def test_blocked_straight_suppresses_recovery_until_release():
    node, _ = make_node()
    node.nav_context["post_calib_recovery_blocked_straight_active"] = True
    node.nav_context["post_calib_recovery_blocked_straight_waypoint"] = 0
    node.lateral_error = 0.56

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False

    # 横向误差回到放行门限内，解除抑制。
    node.lateral_error = 0.10
    assert update(node) is True
    assert node.nav_context["post_calib_recovery_blocked_straight_active"] is False

    # 再次超过门限时允许重新触发回线。
    node.lateral_error = 0.56
    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is True


def test_prebias_fence_rejection_keeps_heading_and_enters_restricted_entry():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    marker = source.index("取消预偏置，保留航向校准结果")
    block = source[marker - 700:marker + 1600]
    assert "_calib_restricted_entry_safe" in block
    assert "skip_realign = True" in block
    assert "calib_slip_compensation_active" in block
    assert "calib_prebias_waypoint" in block
    unsafe_start = source.index("且无安全直线接入路径")
    unsafe = source[unsafe_start - 600:unsafe_start + 500]
    assert "_pause_waypoint_calibration" in unsafe
    assert '"calib_slip_compensation_failed"' in unsafe


def test_post_calib_plan_key_is_coarse_and_cache_is_reused():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    key_block = source[
        source.index("def _geofence_post_calib_plan_key"):
        source.index("def _service_post_calib_lateral_recovery")
    ]
    # 位置按0.30m、补偿角按5°分桶，定位抖动不再每帧改变key。
    assert "POST_CALIB_PLAN_START_BUCKET_M" in key_block
    assert "/ 5.0" in key_block
    service = source[
        source.index("def _service_post_calib_lateral_recovery"):
        source.index("def _pause_geofence_recovery_path_blocked")
    ]
    cache_block = service[
        service.index("cached_result = "):
        service.index('if self.nav_context.get("geofence_post_calib_plan_failure_key")')
    ]
    # 同 key 结果直接复用；跨分桶时 pending 也可复用最近的安全结果。
    assert 'cached_result.get("key") == key' in cache_block
    assert "not future.done()" in service
    assert 'cached_result.get("sequence")' not in cache_block
    assert "_pending_post_calib_plan_fallback()" in service


def test_pending_plan_fallback_reuses_recent_safe_result_across_new_key():
    node, namespace = make_node()
    value = ("limited", -75.0, -3.0, 1.0)
    node.nav_context["geofence_post_calib_plan_result"] = {
        "key": ("old",),
        "time": time.monotonic(),
        "value": value,
    }

    assert node._pending_post_calib_plan_fallback() == value

    node.nav_context["geofence_post_calib_plan_result"]["time"] = (
        time.monotonic() - namespace["POST_CALIB_PLAN_REUSE_MAX_AGE_SEC"] - 0.01
    )
    assert node._pending_post_calib_plan_fallback() == (
        "pending", None, None, None
    )


def test_anchor_return_target_requires_short_inside_segment_and_single_attempt():
    node, namespace = make_node()
    namespace["point_allowed_by_payload"] = lambda point, payload: True
    namespace["segment_allowed_by_payload"] = lambda start, end, payload: True
    node.enable_geofence = True
    node.geofence_payload = {"areas": [], "bridges": []}
    node.geofence_recovery_clearance_m = 0.15
    node.latlon_to_utm = lambda lat, lon: (lon * 100000.0, lat * 100000.0)
    node._point_clearance_level = lambda point, payload: 0.20
    node.waypoints = [
        (120.0, 30.0, 0.0),
        (120.000004, 30.0, 0.0),
    ]
    node.current_waypoint_idx = 1
    node.current_gps = (120.000004, 30.0)

    target = node._post_calib_anchor_return_target()
    assert target == (120.0, 30.0, 0.0)

    node._start_post_calib_anchor_return(target)
    assert node.nav_context["post_calib_anchor_return_idx"] == 1
    assert node._post_calib_anchor_return_target() is None

    node.nav_context["post_calib_anchor_return_idx"] = None
    node.current_gps = (120.00002, 30.0)
    assert node._post_calib_anchor_return_target() is None

    node.current_gps = (120.000004, 30.0)
    node._point_clearance_level = lambda point, payload: 0.05
    assert node._post_calib_anchor_return_target() is None

    node._point_clearance_level = lambda point, payload: 0.20
    namespace["segment_allowed_by_payload"] = (
        lambda start, end, payload: False
    )
    assert node._post_calib_anchor_return_target() is None


def test_finish_anchor_return_clears_terminal_and_prepares_brush_resume():
    node, _ = make_node()
    node.current_gps = (120.0, 30.0)
    node.nav_context.update({
        "post_calib_recovery_terminal": True,
        "post_calib_recovery_retry_count": 2,
        "post_calib_recovery_phase": "TERMINAL",
        "post_calib_lateral_recovery_failed": True,
        "post_calib_brush_hold_off": True,
        "retreat_enabled": True,
        "calibration_active": True,
    })

    node._finish_post_calib_anchor_return()

    assert node.nav_context["post_calib_recovery_terminal"] is False
    assert node.nav_context["post_calib_recovery_retry_count"] == 0
    assert node.nav_context["post_calib_recovery_phase"] == "IDLE"
    assert node.nav_context["post_calib_lateral_recovery_failed"] is False
    assert node.nav_context["post_calib_brush_hold_off"] is True
    assert node.nav_context["post_calib_brush_resume_pending"] is True
    assert node.nav_context["post_calib_brush_resume_position"] == (120.0, 30.0)
    assert node.brush_active is False
    assert node.nav_context["retreat_enabled"] is False


def test_anchor_return_uses_analytic_checks_without_planner_executor():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    helper = source[
        source.index("def _post_calib_anchor_return_target"):
        source.index("def _start_post_calib_anchor_return")
    ]
    assert "segment_allowed_by_payload(" in helper
    assert "_point_clearance_level(" in helper
    assert "evaluate_post_calib_recovery" not in helper
    assert ".submit(" not in helper
    assert source.count("_run_post_calib_anchor_return(") >= 2
    assert "_post_calib_anchor_return_target()" in source


def test_run_anchor_return_yields_retreat_speeds_and_stops_outside_fence():
    node, namespace = make_node()
    node.enable_geofence = False
    node.current_gps = (120.0, 30.0)

    def fake_retreat(anchor, **kwargs):
        yield (-8.0, 8.0)
        yield (0.0, 0.0)
        return namespace["RetreatResult"].SUCCESS

    node._retreat_to_waypoint = fake_retreat
    generator = node._run_post_calib_anchor_return((120.0, 30.0, 0.0))
    assert next(generator) == (-8.0, 8.0)
    assert next(generator) == (0.0, 0.0)
    try:
        next(generator)
    except StopIteration as stop:
        assert stop.value == namespace["RetreatResult"].SUCCESS
    else:
        raise AssertionError("anchor return generator did not finish")

    node.enable_geofence = True
    node.geofence_payload = {"areas": [], "bridges": []}
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    namespace["point_allowed_by_payload"] = lambda point, payload: False
    node._retreat_to_waypoint = fake_retreat
    generator = node._run_post_calib_anchor_return((120.0, 30.0, 0.0))
    try:
        next(generator)
    except StopIteration as stop:
        assert stop.value == namespace["RetreatResult"].P1_NO_SAFE_CANDIDATE
    else:
        raise AssertionError("outside-fence anchor return did not stop")


def test_area_trigger_override_uses_current_or_previous_segment_area():
    node, _ = make_node()
    node.post_calib_lateral_recovery_trigger_m = 0.3
    node.post_calib_lateral_recovery_trigger_areas = {"bridge": 0.5}
    node.waypoints = [(120.0, 30.0, 0.0), (120.0001, 30.0, 0.0)]
    node.waypoint_areas = ["bridge", "open"]
    node.current_cleaning_area = "open"

    node.current_waypoint_idx = 0
    assert node._post_calib_lateral_recovery_trigger_for_current_area() == 0.5

    node.current_waypoint_idx = 1
    assert node._post_calib_lateral_recovery_trigger_for_current_area() == 0.5

    node.waypoint_areas = ["open", "open"]
    assert node._post_calib_lateral_recovery_trigger_for_current_area() == 0.3

    node.post_calib_lateral_recovery_trigger_areas = {}
    assert node._post_calib_lateral_recovery_trigger_for_current_area() == 0.3


def test_parse_post_calib_trigger_metadata_validates_area_values():
    node, _ = make_node()
    assert node._parse_post_calib_trigger_metadata(
        '{"areas":{"bridge-16-15-end":0.5}}'
    ) == {"bridge-16-15-end": 0.5}

    for invalid in (
        '{"areas":{"bridge":-0.1}}',
        '{"areas":{"bridge":"slow"}}',
        '{"areas":[]}',
        "[]",
    ):
        try:
            node._parse_post_calib_trigger_metadata(invalid)
        except ValueError:
            continue
        raise AssertionError(f"invalid trigger metadata accepted: {invalid}")


def test_effective_trigger_only_raises_above_layered_boundary():
    node, _ = make_node()

    node.post_calib_lateral_recovery_trigger_m = 0.3
    assert node._post_calib_lateral_recovery_effective_trigger() == pytest.approx(
        0.35
    )

    node.post_calib_lateral_recovery_trigger_m = 0.6
    assert node._post_calib_lateral_recovery_effective_trigger() == pytest.approx(
        0.6
    )

    node.post_calib_lateral_recovery_trigger_m = float("nan")
    assert node._post_calib_lateral_recovery_effective_trigger() == pytest.approx(
        0.5
    )


def test_area_trigger_keeps_medium_slip_on_stanley_tracking():
    """现场把窄廊阈值配到 0.6 时，0.40m 校准残差不得触发受控回线。"""
    node, _ = make_node(lateral_error=0.40)
    node.post_calib_lateral_recovery_trigger_m = 0.6

    assert update(node) is True
    assert node.nav_context["post_calib_lateral_recovery_active"] is False


def test_stall_detection_waits_for_start_grace_and_motion_start():
    node, _ = make_node()
    node._last_motor_left = -60.0
    node._last_motor_right = 60.0
    node.nav_context["post_calib_lateral_recovery_odom_m"] = 0.0
    now = time.monotonic()
    node._boundary_drive_receive_monotonic = now

    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = None
    assert node._post_calib_recovery_motion_stalled(now + 2.0, 0.0) is False

    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = now - 1.0
    assert node._post_calib_recovery_motion_stalled(now + 2.0, 0.0) is False
    assert node.nav_context["post_calib_lateral_recovery_stall_since"] is None

    node.nav_context["post_calib_lateral_recovery_motion_start_time"] = now - 10.0
    node.nav_context["post_calib_lateral_recovery_stall_since"] = now - 5.0
    assert node._post_calib_recovery_motion_stalled(now, 0.0) is True


def test_waypoint_switch_clears_bridge_straight_window():
    node, _ = make_node()
    node.nav_context.update({
        "bridge_recovery_heading_guard": True,
        "bridge_recovery_straight_armed": True,
        "bridge_recovery_straight_start_distance": 120.0,
        "bridge_recovery_straight_start_time": 1.0,
    })

    node._reset_waypoint_tracking()

    assert node.nav_context["bridge_recovery_heading_guard"] is False
    assert node.nav_context["bridge_recovery_straight_armed"] is False
    assert node.nav_context["bridge_recovery_straight_start_distance"] is None
    assert node.nav_context["bridge_recovery_straight_start_time"] is None
