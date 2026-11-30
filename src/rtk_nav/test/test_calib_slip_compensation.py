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
    tree = ast.parse(source)
    declarations = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "DeclareLaunchArgument"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and node.args[0].value == "enable_calib_slip_compensation"
    ]
    assert "enable_calib_slip_compensation" in source
    assert declarations
    default_value = next(
        keyword.value
        for keyword in declarations[0].keywords
        if keyword.arg == "default_value"
    )
    default_text = next(
        keyword.value.value
        for keyword in default_value.keywords
        if keyword.arg == "text"
    )
    assert default_text == "true"
    assert "LaunchConfiguration('enable_calib_slip_compensation')" in source


def test_navigation_declares_compensation_switch_enabled_by_default():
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
    assert declarations[0].args[1].value is True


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


def _completed_calibration():
    if False:
        yield
    return True


def _prepare_drift_calibration(node, namespace, realign_count=0):
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_CALIB,
        is_angle_recalib=False,
        calib_retry_count=0,
        calib_realign_count=realign_count,
    )
    node.nav_context["calib_generator"] = _completed_calibration()


def test_disabled_compensation_realign_returns_to_original_waypoint():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    node._calib_compensation_turn_safe = Mock(return_value=False)
    node.calc_distance_to_waypoint.return_value = 0.74
    _prepare_drift_calibration(node, namespace)

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE
    assert node.nav_context["waypoint_recovery_pending"] is True
    assert node.nav_context["calib_realign_count"] == 1
    assert node.nav_context["calib_prebias_waypoint"] is None
    assert node.nav_context["calib_slip_compensation_active"] is False
    node._calib_compensation_turn_safe.assert_not_called()


def test_disabled_compensation_realign_logs_original_waypoint_retry():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    node.calc_distance_to_waypoint.return_value = 0.74
    _prepare_drift_calibration(node, namespace)

    next(node.multi_waypoint_nav_generator())

    warned = " ".join(str(call) for call in node.get_logger().warn.call_args_list)
    assert "回原航点重试" in warned
    assert "预偏置目标" not in warned


def test_disabled_compensation_ignores_stale_prebias_during_approach():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    original = node.waypoints[1]
    stale_prebias = (original[0] - 0.000004, original[1], original[2])
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_MOVE,
        target_waypoint=original,
        calib_prebias_waypoint=stale_prebias,
        calib_slip_compensation_active=False,
    )
    node.calc_distance_to_waypoint = Mock(return_value=0.05)
    node._confirm_waypoint_arrival = Mock(return_value=False)

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    node.calc_distance_to_waypoint.assert_called_once_with(original)
    node._confirm_waypoint_arrival.assert_called_once_with(original)


def test_disabled_compensation_waits_for_stopped_chassis_before_final_turn():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_MOVE,
        calib_realign_count=1,
    )
    node.calc_distance_to_waypoint = Mock(return_value=0.0)
    node._confirm_waypoint_arrival = Mock(return_value=True)
    node._boundary_chassis_stopped = Mock(return_value=False)
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_MOVE
    node.calibrate_heading_at_waypoint.assert_not_called()

    node._boundary_chassis_stopped.return_value = True
    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["nav_state"] == namespace["NavState"].WAYPOINT_CALIB
    node.calibrate_heading_at_waypoint.assert_called_once()


def test_disabled_compensation_arrival_confirmation_uses_original_waypoint():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    original = node.waypoints[1]
    stale_prebias = (original[0] - 0.000004, original[1], original[2])
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_MOVE,
        calib_prebias_waypoint=stale_prebias,
        calib_slip_compensation_active=False,
    )
    node._arrival_confirmation = Mock()
    node._arrival_confirmation.update = Mock(return_value=False)
    node.calc_distance_to_waypoint = Mock(return_value=0.4)

    assert node._confirm_waypoint_arrival(original) is False

    node.calc_distance_to_waypoint.assert_called_once_with(original)
    confirmation_target = node._arrival_confirmation.update.call_args.args[0][2]
    assert confirmation_target == original


def test_compensation_arrival_confirmation_uses_prebias_point():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = True
    original = node.waypoints[1]
    prebiased = (original[0] - 0.000004, original[1], original[2])
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_MOVE,
        calib_prebias_waypoint=prebiased,
        calib_slip_compensation_active=True,
    )
    node._arrival_confirmation = Mock()
    node._arrival_confirmation.update = Mock(return_value=False)
    node.calc_distance_to_waypoint = Mock(return_value=0.4)

    assert node._confirm_waypoint_arrival(original) is False

    node.calc_distance_to_waypoint.assert_called_once_with(prebiased)
    confirmation_target = node._arrival_confirmation.update.call_args.args[0][2]
    assert confirmation_target == prebiased


def test_disabled_compensation_realign_budget_still_pauses():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    node.calc_distance_to_waypoint.return_value = 0.74
    _prepare_drift_calibration(node, namespace, realign_count=2)

    assert next(node.multi_waypoint_nav_generator()) == (0.0, 0.0)

    assert node.nav_context["nav_state"] == namespace["NavState"].PAUSE
    assert node.nav_context["pause_reason"] == "calib_stuck"
    assert node.nav_context.get("calib_prebias_waypoint") is None


def test_disabled_compensation_still_arms_post_calibration_bearing_hold():
    node, namespace = _make_node()
    node.enable_calib_slip_compensation = False
    node.current_gps = node.waypoints[1][:2]
    node.nav_context.update(
        nav_state=namespace["NavState"].WAYPOINT_CALIB,
        calib_generator=_completed_calibration(),
        is_angle_recalib=False,
        calib_retry_count=0,
        calib_realign_count=0,
    )
    node.calc_distance_to_waypoint = Mock(side_effect=[0.05, 14.0])
    node._confirm_waypoint_arrival = Mock(return_value=True)
    node._boundary_chassis_stopped = Mock(return_value=True)
    node.stanley_steering_control = Mock(return_value=(-30.0, 30.0))
    generator = node.multi_waypoint_nav_generator()

    assert next(generator) == (0.0, 0.0)
    assert node.nav_context["post_calib_bearing_hold_pending"] is True
    assert node.nav_context["calib_prebias_waypoint"] is None

    assert next(generator) == (-30.0, 30.0)
    hold_call = node.stanley_steering_control.call_args.kwargs
    assert hold_call["bearing_only"] is True
    assert node.nav_context["calib_slip_compensation_active"] is False
