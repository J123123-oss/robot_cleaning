import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _function(name):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def test_turn_calibration_waits_through_temporary_nonfixed_orientation():
    method = _function("multi_waypoint_nav_generator")
    helper_call = next(
        node for node in ast.walk(method)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "_pause_calibration_for_quality_loss"
    )
    parent_if = next(
        node for node in ast.walk(method)
        if isinstance(node, ast.If)
        and helper_call in ast.walk(node)
        and any(
            isinstance(child, ast.Constant) and child.value == "calib_rtk_quality_interrupted"
            for child in ast.walk(node.test)
        )
    )
    assert any(
        isinstance(node, ast.Constant) and node.value == "calib_rtk_quality_interrupted"
        for node in ast.walk(parent_if.test)
    )
    helper = _function("_pause_calibration_for_quality_loss")
    constants = {
        node.value for node in ast.walk(helper)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    assert "rtk_not_fixed" in constants
    assert "resume_state" in {
        node.id for node in ast.walk(helper)
        if isinstance(node, ast.Name)
    }
    assert any(
        isinstance(node, ast.Name) and node.id == "ERROR_RTK_NOT_FIXED"
        for node in ast.walk(helper)
    )


def test_calibration_quality_loss_is_not_classified_as_manual_failure():
    method = _function("multi_waypoint_nav_generator")
    constants = {
        node.value for node in ast.walk(method)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    calls = {
        node.func.attr for node in ast.walk(method)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
    }
    assert "calib_stuck" in constants
    assert "_pause_calibration_for_quality_loss" in calls


def test_quality_pause_remains_auto_resumable():
    method = _function("publish_nav_state")
    source = ast.unparse(method)

    assert "pause_reason not in MANUAL_INTERVENTION_PAUSE_REASONS" in source
    assert 'pause_reason != \'geofence_stop\'' in source


def test_quality_pause_preserves_calibration_and_clears_only_calibration_error():
    method = _function("_pause_calibration_for_quality_loss")
    namespace = {
        "NavState": SimpleNamespace(PAUSE="PAUSE", WAYPOINT_CALIB="WAYPOINT_CALIB"),
        "ERROR_RTK_NOT_FIXED": 4,
        "ERROR_CALIB_TIMEOUT": 128,
    }
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), "exec"), namespace)
    node = SimpleNamespace(
        nav_context={"nav_state": "WAYPOINT_CALIB"},
        brush_active=False,
        set_rtk_error_bits=Mock(),
        clear_rtk_error_bits=Mock(),
        publish_nav_state=Mock(),
        publish_stop_speed=Mock(),
        get_logger=Mock(),
    )
    namespace["_pause_calibration_for_quality_loss"](node, "定位失锁")
    node.clear_rtk_error_bits.assert_called_once_with(128)
    assert node.nav_context["pre_pause_state"] == "WAYPOINT_CALIB"
    assert node.nav_context["calibration_quality_resume_pending"] is True


def test_calibration_quality_failure_is_latched_before_yield():
    source = ast.unparse(_function("calibrate_heading_at_waypoint"))
    assert "calib_rtk_quality_interrupted" in source
    assert source.index("calib_rtk_quality_interrupted") < source.index("yield (0.0, 0.0)")
    consumer = ast.unparse(_function("multi_waypoint_nav_generator"))
    assert "calib_rtk_quality_interrupted" in consumer


def test_calibration_quality_loss_returns_explicit_result():
    source = SOURCE.read_text(encoding="utf-8")
    assert "class CalibrationResult" in source
    calibration = ast.unparse(_function("calibrate_heading_at_waypoint"))
    assert "CalibrationResult.QUALITY_LOSS" in calibration
    consumer = ast.unparse(_function("multi_waypoint_nav_generator"))
    assert "CalibrationResult.QUALITY_LOSS" in consumer


def test_resume_path_initializes_calibration_generator_once():
    method = _function("multi_waypoint_nav_generator")
    messages = [
        node for node in ast.walk(method)
        if isinstance(node, ast.JoinedStr)
        and any(
            isinstance(value, ast.Constant)
            and "重新初始化航向校准" in str(value.value)
            for value in node.values
        )
    ]
    assert len(messages) == 1


def test_initial_alignment_quality_loss_is_not_latched_as_manual_failure():
    method = _function("move_to_first_waypoint")
    helper_calls = [
        node for node in ast.walk(method)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "_pause_calibration_for_quality_loss"
    ]
    assert len(helper_calls) == 2
    guards = [
        node for node in ast.walk(method)
        if isinstance(node, ast.If)
        and any(
            isinstance(child, ast.Constant) and child.value == "calib_rtk_quality_interrupted"
            for child in ast.walk(node.test)
        )
    ]
    assert len(guards) == 2
    for call in helper_calls:
        assert any(call in ast.walk(guard) for guard in guards)
