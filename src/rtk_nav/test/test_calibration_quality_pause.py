import ast
from pathlib import Path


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
            isinstance(child, ast.Attribute) and child.attr == "rtk_solution_ready"
            for child in ast.walk(node.test)
        )
    )
    assert any(
        isinstance(node, ast.Attribute) and node.attr == "rtk_solution_ready"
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
