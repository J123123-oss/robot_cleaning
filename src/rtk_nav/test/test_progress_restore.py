import ast
import os
import sys
import time
from pathlib import Path
from types import MethodType, SimpleNamespace
from typing import Optional
from unittest.mock import Mock

PACKAGE = Path(__file__).parents[1]
sys.path.insert(0, str(PACKAGE))

METHOD_NAMES = {
    "_apply_progress_snapshot",
    "_disable_waypoints_for_manual_recovery",
    "_restore_after_abnormal_restart",
    "_progress_payload",
    "_persist_progress",
    "_write_active_marker",
    "_touch_active_marker",
    "remove_active_marker",
    "resume_progress_callback",
}


class _String:
    """Stand-in for std_msgs.msg.String used only in the callback annotation."""


_COMPILED_METHODS = None


def _load_scope(load_progress_mock=None):
    global _COMPILED_METHODS
    if _COMPILED_METHODS is None:
        source = PACKAGE / "rtk_nav" / "rtk_nav.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        methods = [
            item for item in ast.walk(tree)
            if isinstance(item, ast.FunctionDef) and item.name in METHOD_NAMES
        ]
        _COMPILED_METHODS = compile(
            ast.Module(body=methods, type_ignores=[]), str(source), "exec"
        )
    scope = {
        "os": os,
        "time": time,
        "Optional": Optional,
        "String": _String,
        "NavState": SimpleNamespace(
            WAYPOINT_MOVE="WAYPOINT_MOVE",
            IDLE="IDLE",
            PAUSE="PAUSE",
        ),
        "ControlMode": SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING"),
        "load_progress": load_progress_mock or Mock(return_value=None),
        "save_progress": Mock(),
        "STARTUP_RESTORE_MAX_AGE_SEC": 600.0,
        "STARTUP_RESTORE_CLOCK_TOLERANCE_SEC": 5.0,
        "ACTIVE_MARKER_REFRESH_SEC": 2.0,
    }
    exec(_COMPILED_METHODS, scope)
    return scope


def _bind(node, scope, *names):
    for name in names:
        setattr(node, name, MethodType(scope[name], node))


def _make_node(tmp_path, scope, **overrides):
    route = tmp_path / "route.txt"
    route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    node = SimpleNamespace(
        waypoints=[(1.0, 2.0, 3.0), (4.0, 5.0, 6.0), (7.0, 8.0, 9.0)],
        waypoint_areas=["a", "b", "c"],
        current_waypoint_idx=0,
        rtk_path_file=str(route),
        progress_path=str(tmp_path / "progress.json"),
        active_marker_path=str(tmp_path / "active.json"),
        enable_geofence=False,
        nav_context={
            "nav_state": "IDLE",
            "target_waypoint": None,
            "pre_pause_state": "OLD",
            "pause_reason": "OLD",
            "manual_intervention_seen": True,
            "brush_active": False,
        },
        stanley_path_start=(1.0, 2.0),
        stanley_path_direction=3.0,
        last_waypoint_cache=None,
        multi_waypoint_generator=object(),
        nav_running=True,
        brush_active=False,
        last_state="ENABLE",
        current_control_mode="NORMAL",
        waiting_for_next_unloading=False,
        # 生产默认关闭自动恢复；这里默认打开以覆盖恢复实现本身，
        # 关闭行为由 test_auto_restore_disabled_by_default_keeps_default_route 覆盖。
        restore_progress_on_abnormal_restart=True,
        pending_next_path_file="unused",
        cross_file_last_waypoint=(0.0, 0.0, 0.0),
        get_logger=Mock(),
        get_cleaning_area_for_waypoint=Mock(return_value="area"),
        _progress_route_id=Mock(return_value="route"),
        load_waypoints_from_file=Mock(return_value=True),
        publish_current_route_id=Mock(),
        check_and_control_brush=Mock(),
        publish_nav_state=Mock(),
        update_cleaning_area=Mock(),
        _persist_progress=Mock(),
        _reset_waypoint_tracking=Mock(),
        _apply_progress_snapshot=Mock(return_value=True),
        _disable_waypoints_for_manual_recovery=Mock(),
    )
    for key, value in overrides.items():
        setattr(node, key, value)
    return node


def _snapshot(route, index=1):
    return {
        "version": 1,
        "route_id": "route",
        "route_path": str(route),
        "waypoint_idx": index,
        "area": "area",
        "nav_state": "PAUSE",
        "target_waypoint": [4.0, 5.0, 6.0],
        "updated_at": "2026-12-03T00:00:00Z",
    }


def test_fresh_marker_restores_and_removes_marker(tmp_path):
    route = tmp_path / "route.txt"
    route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    snapshot = _snapshot(route)
    loader = Mock(return_value=snapshot)
    scope = _load_scope(loader)
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_restore_after_abnormal_restart")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")

    node._restore_after_abnormal_restart()

    node._apply_progress_snapshot.assert_called_once_with(snapshot)
    node._disable_waypoints_for_manual_recovery.assert_not_called()
    assert not marker.exists()


def test_auto_restore_disabled_by_default_keeps_default_route(tmp_path):
    """默认关闭自动恢复：残留标记只清理，不恢复快照、不清空默认航点。"""
    route = tmp_path / "route.txt"
    route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    loader = Mock(return_value=_snapshot(route))
    scope = _load_scope(loader)
    node = _make_node(
        tmp_path, scope, restore_progress_on_abnormal_restart=False
    )
    _bind(node, scope, "_restore_after_abnormal_restart")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")

    node._restore_after_abnormal_restart()

    loader.assert_not_called()
    node._apply_progress_snapshot.assert_not_called()
    node._disable_waypoints_for_manual_recovery.assert_not_called()
    assert node.waypoints  # 保持默认路线航点
    assert not marker.exists()


def test_stale_marker_skips_restore_and_is_removed(tmp_path):
    snapshot = _snapshot(tmp_path / "route.txt")
    loader = Mock(return_value=snapshot)
    scope = _load_scope(loader)
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_restore_after_abnormal_restart")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")
    stale = time.time() - 601.0
    os.utime(marker, (stale, stale))

    node._restore_after_abnormal_restart()

    node._apply_progress_snapshot.assert_not_called()
    node._disable_waypoints_for_manual_recovery.assert_not_called()
    assert not marker.exists()


def test_small_negative_marker_age_is_still_fresh(tmp_path):
    route = tmp_path / "route.txt"
    route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    snapshot = _snapshot(route)
    loader = Mock(return_value=snapshot)
    scope = _load_scope(loader)
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_restore_after_abnormal_restart")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")
    future = time.time() + 1.0
    os.utime(marker, (future, future))

    node._restore_after_abnormal_restart()

    node._apply_progress_snapshot.assert_called_once_with(snapshot)


def test_large_negative_marker_age_is_stale(tmp_path):
    snapshot = _snapshot(tmp_path / "route.txt")
    loader = Mock(return_value=snapshot)
    scope = _load_scope(loader)
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_restore_after_abnormal_restart")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")
    future = time.time() + 30.0
    os.utime(marker, (future, future))

    node._restore_after_abnormal_restart()

    node._apply_progress_snapshot.assert_not_called()
    assert not marker.exists()


def test_invalid_marker_snapshot_disables_waypoints(tmp_path):
    loader = Mock(return_value=None)
    scope = _load_scope(loader)
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_restore_after_abnormal_restart")
    Path(node.active_marker_path).write_text("not json", encoding="utf-8")

    node._restore_after_abnormal_restart()

    node._apply_progress_snapshot.assert_not_called()
    node._disable_waypoints_for_manual_recovery.assert_called_once()
    assert not Path(node.active_marker_path).exists()


def test_failed_restore_disables_waypoints(tmp_path):
    route = tmp_path / "route.txt"
    route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    loader = Mock(return_value=_snapshot(route))
    scope = _load_scope(loader)
    node = _make_node(
        tmp_path, scope, _apply_progress_snapshot=Mock(return_value=False)
    )
    _bind(node, scope, "_restore_after_abnormal_restart")
    Path(node.active_marker_path).write_text("{}", encoding="utf-8")

    node._restore_after_abnormal_restart()

    node._disable_waypoints_for_manual_recovery.assert_called_once()


def test_disable_waypoints_clears_navigation_state(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_disable_waypoints_for_manual_recovery")

    node._disable_waypoints_for_manual_recovery()

    assert node.waypoints == []
    assert node.waypoint_areas == []
    assert node.current_waypoint_idx == 0
    assert node.nav_context["nav_state"] == "IDLE"
    assert node.nav_context["target_waypoint"] is None
    assert node.multi_waypoint_generator is None
    assert node.nav_running is False
    node.publish_nav_state.assert_called_once_with("IDLE")
    node.get_logger.return_value.error.assert_called_once()


def test_apply_progress_snapshot_success(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope, brush_active=True)
    _bind(node, scope, "_apply_progress_snapshot")
    route = Path(node.rtk_path_file)
    snapshot = _snapshot(route, index=1)

    assert node._apply_progress_snapshot(snapshot) is True

    assert node.current_waypoint_idx == 1
    assert node.stanley_path_start is None
    assert node.stanley_path_direction is None
    assert node.last_waypoint_cache == node.waypoints[0]
    assert node.nav_context["target_waypoint"] == node.waypoints[1]
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["pre_pause_state"] is None
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["manual_intervention_seen"] is False
    assert node.nav_context["brush_active"] is True
    assert node.multi_waypoint_generator is None
    assert node.nav_running is False
    node.check_and_control_brush.assert_called_once()
    node.publish_nav_state.assert_called_once_with("WAYPOINT_MOVE")
    node.update_cleaning_area.assert_called_once_with(force=True)
    node._persist_progress.assert_called_once()


def test_apply_progress_snapshot_rejects_missing_route(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_apply_progress_snapshot")
    missing = tmp_path / "missing.txt"
    snapshot = _snapshot(missing)

    assert node._apply_progress_snapshot(snapshot) is False
    assert node.current_waypoint_idx == 0
    node._persist_progress.assert_not_called()


def test_apply_progress_snapshot_rejects_missing_fence(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope, enable_geofence=True)
    _bind(node, scope, "_apply_progress_snapshot")
    route = Path(node.rtk_path_file)
    snapshot = _snapshot(route)

    assert node._apply_progress_snapshot(snapshot) is False
    assert node.current_waypoint_idx == 0
    node._persist_progress.assert_not_called()


def test_apply_progress_snapshot_rejects_invalid_index(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_apply_progress_snapshot")
    route = Path(node.rtk_path_file)
    snapshot = _snapshot(route, index=9)

    assert node._apply_progress_snapshot(snapshot) is False
    assert node.current_waypoint_idx == 0
    node._persist_progress.assert_not_called()


def test_apply_progress_snapshot_switches_route(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_apply_progress_snapshot")
    new_route = tmp_path / "new_route.txt"
    new_route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    snapshot = _snapshot(new_route, index=2)

    def load_new_route(path):
        assert path == str(new_route)
        node.waypoints = [(1.0, 1.0, 0.0), (2.0, 2.0, 0.0), (3.0, 3.0, 0.0)]
        return True

    node.load_waypoints_from_file.side_effect = load_new_route

    assert node._apply_progress_snapshot(snapshot) is True
    node.load_waypoints_from_file.assert_called_once_with(str(new_route))
    node.publish_current_route_id.assert_called_once()
    assert node.current_waypoint_idx == 2
    assert node.last_waypoint_cache == (2.0, 2.0, 0.0)


def test_persist_progress_writes_snapshot_and_active_marker(tmp_path):
    scope = _load_scope()
    save = scope["save_progress"]
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_persist_progress", "_progress_payload", "_write_active_marker")

    node._persist_progress()

    assert save.call_count == 2
    written_paths = [call.args[0] for call in save.call_args_list]
    assert written_paths == [node.progress_path, node.active_marker_path]
    payload = save.call_args_list[0].args[1]
    assert payload["route_id"] == "route"
    assert payload["waypoint_idx"] == 0
    assert payload["nav_state"] == "IDLE"


def test_remove_active_marker_on_clean_shutdown(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "remove_active_marker")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")

    node.remove_active_marker()

    assert not marker.exists()


def test_touch_active_marker_refreshes_mtime(tmp_path):
    scope = _load_scope()
    node = _make_node(tmp_path, scope)
    _bind(node, scope, "_touch_active_marker")
    marker = Path(node.active_marker_path)
    marker.write_text("{}", encoding="utf-8")
    old = time.time() - 30.0
    os.utime(marker, (old, old))

    node._touch_active_marker()

    assert marker.stat().st_mtime > old
    assert node._last_active_marker_refresh > 0


def test_resume_rejects_auto_cleaning(tmp_path):
    loader = Mock(return_value=None)
    scope = _load_scope(loader)
    node = _make_node(tmp_path, scope, last_state="AUTO_CLEANING")
    _bind(node, scope, "resume_progress_callback")

    node.resume_progress_callback(None)

    loader.assert_not_called()
    node._apply_progress_snapshot.assert_not_called()
    node.get_logger.return_value.warn.assert_called()


def test_resume_accepts_disable_and_applies_snapshot(tmp_path):
    route = tmp_path / "route.txt"
    route.write_text("seq,lon,lat,heading\n", encoding="utf-8")
    snapshot = _snapshot(route)
    loader = Mock(return_value=snapshot)
    scope = _load_scope(loader)
    node = _make_node(
        tmp_path, scope, last_state="DISABLE", current_control_mode="NORMAL"
    )
    _bind(node, scope, "resume_progress_callback")

    node.resume_progress_callback(None)

    loader.assert_called_once_with(node.progress_path)
    node._apply_progress_snapshot.assert_called_once_with(snapshot)
    node.get_logger.return_value.info.assert_called()
