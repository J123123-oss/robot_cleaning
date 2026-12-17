import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Generator, Optional, Tuple
from unittest.mock import Mock

import pytest


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def calibration_node():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    source_class = next(item for item in tree.body if isinstance(item, ast.ClassDef)
                        and item.name == "RTKNavControlNode")
    methods = [item for item in source_class.body if isinstance(item, ast.FunctionDef)
               and item.name in {
                   "calibrate_heading_at_waypoint", "_select_roof_escape_direction",
                   "_roof_ridge_turning_per_feedback",
               }]
    node_class = ast.ClassDef("CalibrationNode", [], [], methods, [])
    constants = [item for item in tree.body if isinstance(item, ast.Assign)]
    enums = [item for item in tree.body if isinstance(item, ast.ClassDef)
             and item.name == "ControlMode"]
    scope = {"math": math, "time": time, "Generator": Generator, "Optional": Optional, "Tuple": Tuple,
             "rclpy": SimpleNamespace(ok=lambda: True)}
    class QualityLoss:
        def __bool__(self):
            return False
    scope["CalibrationResult"] = SimpleNamespace(QUALITY_LOSS=QualityLoss())
    exec(compile(ast.fix_missing_locations(ast.Module(constants + enums + [node_class], [])),
                 str(SOURCE), "exec"), scope)
    node = scope["CalibrationNode"]()
    node.clear_rtk_error_bits = Mock()
    node.set_rtk_error_bits = Mock()
    node.get_logger = Mock()
    node.get_heading_error = Mock(return_value=3.0)
    node.get_adaptive_turn_speed = Mock(return_value=5.0)
    node.get_speed_correction = Mock(return_value=0.0)
    node.last_wtrtk_time = time.monotonic()
    node.last_orientation_status = 4
    node.imu_yaw = 0.0
    node.current_gps = None
    node.nav_context = {}
    node.current_control_mode = scope["ControlMode"].AUTO_CLEANING
    node.normalize_angle = lambda angle: (angle + 180.0) % 360.0 - 180.0
    clock = SimpleNamespace(seconds=0.0)
    class Instant:
        def __sub__(self, other):
            return SimpleNamespace(nanoseconds=int((clock.seconds - other.seconds) * 1e9))
        def __init__(self):
            self.seconds = clock.seconds
    node.get_clock = lambda: SimpleNamespace(now=Instant)
    return node, clock


def test_timeout_with_three_degrees_error_is_failure():
    node, clock = calibration_node()
    generator = node.calibrate_heading_at_waypoint(90.0)
    assert next(generator) != (0.0, 0.0)
    clock.seconds = 41.0
    assert next(generator) == (0.0, 0.0)
    try:
        next(generator)
    except StopIteration as finished:
        assert not finished.value
    else:
        assert False, "calibration did not terminate on timeout"


def test_waypoint_timeout_does_not_automatically_retry():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node_class = next(item for item in tree.body if isinstance(item, ast.ClassDef)
                      and item.name == "RTKNavControlNode")
    method = next(item for item in node_class.body if isinstance(item, ast.FunctionDef)
                  and item.name == "multi_waypoint_nav_generator")
    source = ast.unparse(method)
    assert "or not calib_result" in source
    assert "第{retry_count}/{CALIB_STUCK_MAX_RETRIES}次自动重试" not in source


def test_stale_heading_never_completes_calibration():
    node, _ = calibration_node()
    # RTK_DATA_TIMEOUT 已调整为 10s，11s 未更新才视为过期。
    node.last_wtrtk_time = time.monotonic() - 11.0
    node.get_heading_error.return_value = 0.0
    generator = node.calibrate_heading_at_waypoint(90.0)
    assert next(generator) == (0.0, 0.0)
    try:
        next(generator)
    except StopIteration as finished:
        assert not finished.value
    else:
        assert False, "stale heading was accepted or generated motion"


def test_single_nonfixed_orientation_frame_pauses_then_resumes_calibration():
    node, _ = calibration_node()
    node.last_orientation_status = 5
    generator = node.calibrate_heading_at_waypoint(90.0)
    assert next(generator) == (0.0, 0.0)
    assert not node.nav_context.get("calib_rtk_quality_interrupted")
    node.last_orientation_status = 4
    assert next(generator) != (0.0, 0.0)
    assert not node.nav_context.get("calib_rtk_quality_interrupted")


def test_sustained_nonfixed_orientation_aborts_after_debounce(monkeypatch):
    now = [1000.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    node, _ = calibration_node()
    node.last_wtrtk_time = now[0]
    node.last_orientation_status = 5
    generator = node.calibrate_heading_at_waypoint(90.0)
    assert next(generator) == (0.0, 0.0)
    now[0] += 2.9
    assert next(generator) == (0.0, 0.0)
    now[0] += 0.2
    assert next(generator) == (0.0, 0.0)
    with pytest.raises(StopIteration) as result:
        next(generator)
    assert (result.value.value is
            node.calibrate_heading_at_waypoint.__globals__["CalibrationResult"].QUALITY_LOSS)
    assert node.nav_context["calib_rtk_quality_interrupted"]


def _finish(generator):
    try:
        next(generator)
    except StopIteration as finished:
        return finished.value
    raise AssertionError("calibration did not terminate on timeout")


def test_timeout_with_three_degrees_error_reports_heading_not_reached():
    node, clock = calibration_node()
    generator = node.calibrate_heading_at_waypoint(90.0)
    next(generator)
    clock.seconds = 41.0
    assert next(generator) == (0.0, 0.0)
    assert _finish(generator) is False
    node.set_rtk_error_bits.assert_called_once_with(2048)


def test_timeout_with_residual_error_within_two_degrees_is_accepted():
    # 现场 12:12 calib_stuck：超时时残余 1.68°，二次判定应放行而不是报警。
    node, clock = calibration_node()
    node.get_heading_error.return_value = 1.68
    generator = node.calibrate_heading_at_waypoint(90.0)
    next(generator)
    clock.seconds = 41.0
    assert next(generator) == (0.0, 0.0)
    assert _finish(generator) is True
    node.set_rtk_error_bits.assert_not_called()


def test_heading_timeout_pause_uses_dedicated_reason_and_fault_bit():
    source = SOURCE.read_text(encoding="utf-8")
    assert "ERROR_CALIB_HEADING_NOT_REACHED = 2048" in source
    assert "CALIB_TIMEOUT_ACCEPT_TOLERANCE = 2.0" in source
    assert '"calib_heading_timeout",' in source
    tree = ast.parse(source)
    node_class = next(item for item in tree.body if isinstance(item, ast.ClassDef)
                      and item.name == "RTKNavControlNode")
    method = next(item for item in node_class.body if isinstance(item, ast.FunctionDef)
                  and item.name == "multi_waypoint_nav_generator")
    navigation = ast.unparse(method)
    assert "self.nav_context['pause_reason'] = 'calib_heading_timeout'" in navigation
    motor = (SOURCE.parents[2] / "motor_control" / "motor_control"
             / "motor_control.py").read_text(encoding="utf-8")
    assert "ERROR_CALIB_HEADING_NOT_REACHED = 2048" in motor
    assert motor.count("| ERROR_CALIB_HEADING_NOT_REACHED") == 2


def test_calibration_failure_retries_before_manual_pause():
    source = SOURCE.read_text(encoding="utf-8")

    assert "CALIB_STUCK_MAX_RETRIES" in source
    assert "CALIB_RETRY_DELAY_SEC" in source
    assert "CALIB_RETRY_TOTAL_TIMEOUT" in source
    assert "calib_retry_after" in source
    assert "calib_retry_deadline" in source
    assert 'self.nav_context["calib_retry_count"] = retry_count + 1' in source
    assert "次自动重试" in source

    start = source.index('retry_count = int(self.nav_context.get("calib_retry_count"')
    retry_block = source[start:start + 1800]
    assert "last_wtrtk_time" in retry_block
    assert "RTK_DATA_TIMEOUT" in retry_block


def test_calibration_tuning_parameters_are_dynamic():
    source = SOURCE.read_text(encoding="utf-8")

    assert 'declare_parameter("calib_segment_turn_deg"' in source
    assert '"calib_position_correction_trigger_m"' in source
    assert 'param.name == "calib_segment_turn_deg"' in source
    assert 'param.name == "calib_position_correction_trigger_m"' in source
    assert "self.calib_segment_turn_deg" in source
    assert "self.calib_position_correction_trigger_m" in source
    assert 'getattr(\n            self, "calib_segment_turn_deg"' in source
    assert "correction_trigger" in source
