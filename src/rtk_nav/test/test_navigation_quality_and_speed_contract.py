import ast
import math
from pathlib import Path


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _source():
    return SOURCE.read_text(encoding="utf-8")


def test_navigation_cruise_speed_matches_requested_limit():
    tree = ast.parse(_source())
    names = {"WHEEL_RADIUS", "CRUISE_LINEAR_SPEED_MPS", "MAX_LINEAR_SPEED_MPS", "WHEEL_RPM_TO_MPS",
             "CRUISE_WHEEL_SPEED_RPM", "MAX_WHEEL_SPEED_RPM", "LINEAR_SPEED_BASE",
             "RTK_MAX_CORRECTION_SPEED"}
    assignments = [node for node in tree.body if isinstance(node, ast.Assign)
                   and any(isinstance(target, ast.Name) and target.id in names for target in node.targets)]
    namespace = {"math": math}
    exec(compile(ast.Module(body=assignments, type_ignores=[]), str(SOURCE), "exec"), namespace)
    assert math.isclose(namespace["LINEAR_SPEED_BASE"] * namespace["WHEEL_RPM_TO_MPS"], 0.35)
    assert math.isclose(namespace["MAX_WHEEL_SPEED_RPM"] * namespace["WHEEL_RPM_TO_MPS"], 0.40)
    # 巡航轮速加最大RTK纠偏量不应明显超过单轮硬上限（允许约 0.002 m/s 截断）。
    headroom = namespace["MAX_WHEEL_SPEED_RPM"] - namespace["LINEAR_SPEED_BASE"]
    assert headroom * namespace["WHEEL_RPM_TO_MPS"] >= 0.049


def test_install_offset_and_orientation_float_pause_policy_are_explicit():
    source = _source()
    assert "self.rtk_install_offset = 109.43" in source
    tree = ast.parse(source)
    heading = next(node for node in ast.walk(tree)
                   if isinstance(node, ast.FunctionDef) and node.name == "heading_callback")
    heading_source = ast.unparse(heading)
    assert "orientation_quality_lost" in heading_source
    assert "not self.rtk_orientation_degraded" not in heading_source.split("quality_loss_debouncing", 1)[1]


def test_lateral_error_growth_has_a_speed_reduction_guard():
    source = _source()
    assert "def _speed_for_lateral_error_growth" in source
    assert "lateral_error_growth_count" in source
    assert "LINEAR_SPEED_BASE * 0.5" in source
