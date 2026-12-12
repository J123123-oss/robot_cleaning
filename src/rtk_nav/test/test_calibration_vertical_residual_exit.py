import ast
from pathlib import Path


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _method(name):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def test_vertical_residual_exit_returns_after_heading_is_aligned():
    source = ast.unparse(_method("calibrate_heading_at_waypoint"))
    marker = "留待后续航段处理"
    assert marker in source
    tail = source[source.index(marker):]
    assert "heading_error_deg <= RTK_HEADING_TOLERANCE" in tail
    assert "return True" in tail


def test_vertical_residual_exit_clears_calibration_faults():
    source = ast.unparse(_method("calibrate_heading_at_waypoint"))
    marker = "heading_error_deg <= RTK_HEADING_TOLERANCE"
    tail = source[source.index(marker):]
    assert "clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)" in tail
