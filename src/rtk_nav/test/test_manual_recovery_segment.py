import ast
from pathlib import Path


SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _method(name):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def test_manual_overshoot_uses_metres_for_short_and_long_segments():
    from test_waypoint_tracking_recovery import _make_node

    node, _ = _make_node()
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    node.rtk_solution_ready = True
    node._resume_feedback_still_moving = lambda now: False
    node._log_resume_feedback_stale_allowed = lambda now: None
    node.imu_yaw = 160
    for length in (0.5, 20.0):
        node.waypoints = [(0, 0, 0), (0, length, 0)]
        node.nav_context["target_waypoint"] = node.waypoints[1]
        node.current_gps = (0, length + 0.15)
        assert node._rebuild_manual_recovery_segment()
        assert node.nav_context["manual_recovery_overshoot"]
        assert node._motion_resume_gate(10) == "ok"
        node._position_sample_trusted = False
        assert node._motion_resume_gate(10) == "blocked"
        node._position_sample_trusted = True
        node.current_gps = (0, length - 0.15)
        assert node._rebuild_manual_recovery_segment()
        assert not node.nav_context["manual_recovery_overshoot"]
        assert node.stanley_path_start == (0, 0)


def test_manual_resume_routes_diverge_through_segment_rebuild():
    source = ast.unparse(_method("_resume_manual_intervention_pause"))
    assert "waypoint_recovery_diverge" in source
    assert "_rebuild_manual_recovery_segment" in source


def test_resume_preserves_segment_only_before_target_projection():
    source = ast.unparse(_method("_prepare_waypoint_move_resume"))
    assert "manual_recovery_segment_ready" in source
    assert "manual_recovery_overshoot" in source
    assert "waypoint_recovery_pending" in source
