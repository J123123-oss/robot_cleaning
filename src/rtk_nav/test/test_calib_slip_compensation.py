import ast
from pathlib import Path
from unittest.mock import Mock

from test_waypoint_tracking_recovery import _make_node

PACKAGE_ROOT = Path(__file__).parents[1]
NAV_SOURCE = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"
LAUNCH_SOURCE = PACKAGE_ROOT / "launch" / "run.launch.py"


def _source(path):
    return path.read_text(encoding="utf-8")


def test_launch_exposes_calibration_slip_compensation_switch():
    source = _source(LAUNCH_SOURCE)
    assert "enable_calib_slip_compensation" in source
    assert 'default_value=TextSubstitution(text="false")' in source
    assert "LaunchConfiguration('enable_calib_slip_compensation')" in source


def test_navigation_declares_compensation_switch_defaulting_to_legacy_mode():
    tree = ast.parse(_source(NAV_SOURCE))
    declarations = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "declare_parameter"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and node.args[0].value == "enable_calib_slip_compensation"
    ]
    assert declarations
    assert declarations[0].args[1].value is False


def test_compensation_mode_confirms_prebias_point_before_final_turn():
    source = ast.unparse(ast.parse(_source(NAV_SOURCE)))
    move = source[source.index("def multi_waypoint_nav_generator("):]
    approach = move[move.index("approach_waypoint ="):move.index("if not self._position_sample_trusted")]
    assert "calib_prebias_waypoint" in approach
    assert "approach_waypoint" in approach
    assert "arrival_confirmation_waypoint" in approach
    assert "_confirm_waypoint_arrival(arrival_confirmation_waypoint)" in approach


def test_compensation_mode_pauses_after_final_turn_still_drifts():
    source = ast.unparse(ast.parse(_source(NAV_SOURCE)))
    calib = source[source.index("if current_nav_state == NavState.WAYPOINT_CALIB:"):]
    assert "position_drift =" in calib
    assert "calib_slip_compensation_active" in calib
    assert "calib_slip_compensation_failed" in calib
    assert "self._pause_waypoint_calibration" in calib


def test_compensation_mode_starts_final_turn_at_prebias_point():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = True
    original = node.waypoints[1]
    prebiased = (original[0] - 0.000004, original[1], original[2])
    node.current_gps = prebiased[:2]
    node.nav_context.update(
        calib_prebias_waypoint=prebiased,
        calib_slip_compensation_active=True,
        waypoint_recovery_active=True,
    )
    node.calc_distance_to_waypoint = Mock(return_value=0.0)
    node._confirm_waypoint_arrival = Mock(return_value=True)

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    node._confirm_waypoint_arrival.assert_called_with(prebiased)
    assert node.nav_context["calib_prebias_waypoint"] == prebiased
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_CALIB


def test_compensation_mode_pauses_with_distinct_reason_after_second_slip():
    node, namespace = _make_node()
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_CALIB,
        is_angle_recalib=False,
        calib_slip_compensation_active=True,
    )

    def completed():
        if False:
            yield
        return True

    node.nav_context["calib_generator"] = completed()
    node.calc_distance_to_waypoint.return_value = 0.74

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "calib_slip_compensation_failed"


def test_compensation_failure_requires_manual_intervention():
    tree = ast.parse(_source(NAV_SOURCE))
    reasons = next(
        node for node in tree.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "MANUAL_INTERVENTION_PAUSE_REASONS"
                for target in node.targets)
    )
    assert "calib_slip_compensation_failed" in ast.literal_eval(reasons.value.args[0])


def test_compensation_rejects_prebias_without_safe_turn_envelope():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = True
    node.enable_geofence = True
    node.geofence_payload = {"areas": []}
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_CALIB,
        calib_slip_start=node.waypoints[1][:2],
        is_angle_recalib=False,
    )

    def completed():
        if False:
            yield
        return True

    node.nav_context["calib_generator"] = completed()
    node.calc_distance_to_waypoint.return_value = 0.74
    node._calib_compensation_turn_safe = Mock(return_value=False)

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "calib_slip_compensation_failed"
    node._calib_compensation_turn_safe.assert_called_once()


def test_compensation_requires_stopped_chassis_before_final_turn():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = True
    prebiased = node.waypoints[1]
    node.nav_context.update(
        calib_prebias_waypoint=prebiased,
        calib_slip_compensation_active=True,
    )
    node.calc_distance_to_waypoint.return_value = 0.0
    node._confirm_waypoint_arrival = Mock(return_value=True)
    node._boundary_chassis_stopped.return_value = False

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE
    node.calibrate_heading_at_waypoint.assert_not_called()
