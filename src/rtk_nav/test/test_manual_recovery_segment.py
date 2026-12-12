import ast
from pathlib import Path


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _method(name):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def test_manual_diverge_recovery_rebuilds_previous_to_current_segment():
    source = ast.unparse(_method("_rebuild_manual_recovery_segment"))
    assert "_get_projection_ratio" in source
    assert "manual_recovery_overshoot" in source
    assert "projection > 1.0 + 0.02" in source
    assert "manual_recovery_segment_ready" in source


def test_manual_resume_routes_diverge_through_segment_rebuild():
    source = ast.unparse(_method("_resume_manual_intervention_pause"))
    assert "waypoint_recovery_diverge" in source
    assert "_rebuild_manual_recovery_segment" in source


def test_resume_preserves_segment_only_before_target_projection():
    source = ast.unparse(_method("_prepare_waypoint_move_resume"))
    assert "manual_recovery_segment_ready" in source
    assert "manual_recovery_overshoot" in source
    assert "waypoint_recovery_pending" in source
