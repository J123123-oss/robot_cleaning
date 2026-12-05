import ast
import sys
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

PACKAGE = Path(__file__).parents[1]
sys.path.insert(0, str(PACKAGE))


def _load_methods():
    source = PACKAGE / "rtk_nav" / "rtk_nav.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    names = {
        "_pause_for_boundary_io_timeout",
        "_resume_from_boundary_io_timeout",
    }
    methods = [
        item for item in ast.walk(tree)
        if isinstance(item, ast.FunctionDef) and item.name in names
    ]
    scope = {
        "NavState": SimpleNamespace(
            PAUSE="PAUSE",
            WAYPOINT_MOVE="WAYPOINT_MOVE",
            WAYPOINT_CALIB="WAYPOINT_CALIB",
            INITIAL_MOVE="INITIAL_MOVE",
            IDLE="IDLE",
            COMPLETED="COMPLETED",
        ),
        "BOUNDARY_IO_RECOVERY_STABLE_SEC": 0.5,
        "time": SimpleNamespace(monotonic=Mock(return_value=10.0)),
    }
    exec(
        compile(ast.Module(body=methods, type_ignores=[]), str(source), "exec"),
        scope,
    )
    return scope


def _make_node(scope, state="WAYPOINT_MOVE", reason=None):
    node = SimpleNamespace(
        nav_context={
            "nav_state": state,
            "pause_reason": reason,
            "pre_pause_state": None,
        },
        boundary_correct_locked=False,
        geofence_latched=False,
        geofence_recovery_active=False,
        nav_running=True,
        multi_waypoint_generator=object(),
        stanley_path_start=(1.0, 2.0),
        stanley_path_direction=3.0,
        _stop_on_boundary_io_loss=Mock(),
        _log_io_timeout_diagnostics=Mock(),
        _io_timeout_pending=False,
        publish_nav_state=Mock(),
        publish_stop_speed=Mock(),
        _boundary_io_timed_out=Mock(return_value=False),
        _boundary_io_recovery_since=None,
        get_logger=Mock(),
        _motion_resume_gate=lambda now: "ok",
        _reset_heading_abnormal_tracking=lambda: None,
        _log_resume_gate_blocked=lambda now, label, decision: None,
    )
    node._pause_for_boundary_io_timeout = MethodType(
        scope["_pause_for_boundary_io_timeout"], node
    )
    node._resume_from_boundary_io_timeout = MethodType(
        scope["_resume_from_boundary_io_timeout"], node
    )
    return node


def test_io_subscription_is_isolated_and_node_uses_multithreaded_executor():
    source = (PACKAGE / "rtk_nav" / "rtk_nav.py").read_text(encoding="utf-8")

    assert "callback_group=self._io_callback_group" in source
    assert source.count("callback_group=self._io_callback_group") == 2
    assert "MultiThreadedExecutor" in source


def test_io_recovery_restores_waypoint_calib_generator():
    scope = _load_methods()
    node = _make_node(scope, state="PAUSE", reason="boundary_io_timeout")
    node.nav_context["pre_pause_state"] = "WAYPOINT_CALIB"
    node.nav_context["calib_generator"] = object()
    node.nav_context["calibration_active"] = False
    node._boundary_io_recovery_since = 9.0

    assert node._resume_from_boundary_io_timeout(10.0) is True

    assert node.nav_context["nav_state"] == "WAYPOINT_CALIB"
    assert node.nav_context["calib_generator"] is None
    assert node.nav_context["calibration_active"] is True


def test_io_timeout_enters_recoverable_pause():
    node = _make_node(_load_methods())

    node._pause_for_boundary_io_timeout()

    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["pause_reason"] == "boundary_io_timeout"
    assert node.nav_context["pre_pause_state"] == "WAYPOINT_MOVE"
    assert node.nav_running is False
    assert node.multi_waypoint_generator is None
    node._stop_on_boundary_io_loss.assert_called_once()
    node.publish_nav_state.assert_called_once_with("PAUSE")


def test_io_timeout_does_not_override_existing_pause():
    node = _make_node(_load_methods(), state="PAUSE", reason="geofence_stop")

    node._pause_for_boundary_io_timeout()

    assert node.nav_context["pause_reason"] == "geofence_stop"
    node.publish_nav_state.assert_not_called()


def test_io_recovery_resumes_waypoint_navigation():
    node = _make_node(_load_methods(), state="PAUSE", reason="boundary_io_timeout")
    node.nav_context["pre_pause_state"] = "WAYPOINT_MOVE"

    assert node._resume_from_boundary_io_timeout(10.0) is False
    assert node._resume_from_boundary_io_timeout(10.2) is False
    resumed = node._resume_from_boundary_io_timeout(10.5)

    assert resumed is True
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["pre_pause_state"] is None
    assert node.stanley_path_start is None
    assert node.stanley_path_direction is None
    node.publish_nav_state.assert_called_once_with("WAYPOINT_MOVE")


def test_io_recovery_stability_resets_after_stale_sample():
    node = _make_node(_load_methods(), state="PAUSE", reason="boundary_io_timeout")
    node.nav_context["pre_pause_state"] = "WAYPOINT_MOVE"

    assert node._resume_from_boundary_io_timeout(10.0) is False
    node._boundary_io_timed_out.return_value = True
    assert node._resume_from_boundary_io_timeout(10.2) is False
    node._boundary_io_timed_out.return_value = False
    assert node._resume_from_boundary_io_timeout(10.3) is False
    assert node._resume_from_boundary_io_timeout(10.8) is True


def test_io_still_stale_keeps_pause():
    node = _make_node(_load_methods(), state="PAUSE", reason="boundary_io_timeout")
    node.nav_context["pre_pause_state"] = "WAYPOINT_MOVE"
    node._boundary_io_timed_out.return_value = True

    resumed = node._resume_from_boundary_io_timeout(10.0)

    assert resumed is False
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["pause_reason"] == "boundary_io_timeout"


def test_io_recovery_restarts_window_when_new_gap_arrives():
    node = _make_node(_load_methods(), state="PAUSE", reason="boundary_io_timeout")
    node.nav_context["pre_pause_state"] = "WAYPOINT_MOVE"

    assert node._resume_from_boundary_io_timeout(10.0) is False
    node._io_timeout_pending = True
    assert node._resume_from_boundary_io_timeout(10.6) is False
    assert node._boundary_io_recovery_since is None

    node._io_timeout_pending = False
    assert node._resume_from_boundary_io_timeout(10.7) is False
    assert node._resume_from_boundary_io_timeout(11.2) is True
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"


def test_io_recovery_does_not_resume_geofence_flow():
    node = _make_node(_load_methods(), state="PAUSE", reason="boundary_io_timeout")
    node.nav_context["pre_pause_state"] = "WAYPOINT_MOVE"
    node.geofence_recovery_active = True

    assert node._resume_from_boundary_io_timeout(10.0) is False
    assert node.nav_context["nav_state"] == "PAUSE"
