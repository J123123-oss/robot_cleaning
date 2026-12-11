import ast
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


SOURCE_ROOT = Path(__file__).parents[2]


def load_callback(relative_path, name, **namespace):
    source = (SOURCE_ROOT / relative_path).read_text(encoding="utf-8")
    tree = ast.parse(source)
    method = next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    module = ast.Module(body=[method], type_ignores=[])
    namespace.update(String=SimpleNamespace, json=json)
    exec(compile(module, str(relative_path), "exec"), namespace)
    return namespace[name]


@pytest.mark.parametrize("structured", [False, True])
@pytest.mark.parametrize("auto_loading, expected_key", [(False, "h"), (True, "l")])
def test_completed_only_finishes_once_per_auto_cleaning_run(
    structured, auto_loading, expected_key
):
    callback = load_callback(
        "motor_control/motor_control/motor_control.py", "rtk_nav_status_callback"
    )
    logger = Mock()
    node = SimpleNamespace(
        _last_rtk_nav_state_seq=-1,
        current_control_mode="AUTO_CLEANING",
        nav_status="WAYPOINT_CALIB",
        is_in_bin_process=False,
        auto_cleaning_finish_to_loading=auto_loading,
        switch_state=Mock(),
        get_logger=lambda: logger,
    )
    for sequence in range(1, 11):
        payload = (
            json.dumps({"nav_state": "COMPLETED", "seq": sequence})
            if structured else "COMPLETED"
        )
        callback(node, SimpleNamespace(data=payload))

    node.switch_state.assert_called_once_with(expected_key)
    assert logger.info.call_count == 1
    assert node.current_control_mode == "NORMAL"

    node.current_control_mode = "AUTO_CLEANING"
    payload = (
        json.dumps({"nav_state": "COMPLETED", "seq": 11})
        if structured else "COMPLETED"
    )
    callback(node, SimpleNamespace(data=payload))
    assert node.switch_state.call_count == 2


@pytest.mark.parametrize("mode", ["NORMAL", "REMOTE", "WEB_REMOTE"])
def test_completed_after_manual_takeover_does_not_switch_state(mode):
    callback = load_callback(
        "motor_control/motor_control/motor_control.py", "rtk_nav_status_callback"
    )
    node = SimpleNamespace(
        _last_rtk_nav_state_seq=-1,
        current_control_mode=mode,
        is_in_bin_process=False,
        auto_cleaning_finish_to_loading=False,
        switch_state=Mock(),
        get_logger=Mock(),
    )
    callback(node, SimpleNamespace(data="COMPLETED"))
    node.switch_state.assert_not_called()
    assert node.current_control_mode == mode


def test_active_nav_state_is_ignored_while_chassis_not_auto():
    callback = load_callback(
        "motor_control/motor_control/motor_control.py", "rtk_nav_status_callback"
    )
    logger = Mock()
    node = SimpleNamespace(
        _last_rtk_nav_state_seq=-1,
        current_control_mode="NORMAL",
        current_status="HOLD",
        nav_status="PAUSE",
        get_logger=lambda: logger,
    )

    callback(
        node,
        SimpleNamespace(
            data=json.dumps({"nav_state": "WAYPOINT_MOVE", "seq": 1})
        ),
    )

    assert node.nav_status == "PAUSE"
    assert logger.debug.called


def test_repeated_auto_pause_state_only_logs_on_entry_or_reason_change():
    callback = load_callback(
        "motor_control/motor_control/motor_control.py", "rtk_nav_status_callback"
    )
    logger = Mock()
    node = SimpleNamespace(
        _last_rtk_nav_state_seq=-1,
        _last_rtk_auto_pause_reason=None,
        _rtk_auto_pause=False,
        current_control_mode="AUTO_CLEANING",
        web_control_active=False,
        rc_control=False,
        nav_status="WAYPOINT_MOVE",
        rtk_left_speed=12.0,
        rtk_right_speed=12.0,
        set_motors_speed=Mock(),
        set_brush_speed=Mock(),
        get_logger=lambda: logger,
    )

    for seq, reason in ((1, "rtk_not_fixed"), (2, "rtk_not_fixed"), (3, "rtk_timeout")):
        payload = json.dumps({
            "nav_state": "PAUSE", "seq": seq,
            "pause_reason": reason, "auto_resume": True,
        })
        callback(node, SimpleNamespace(data=payload))

    assert logger.warn.call_count == 2
    assert node.set_motors_speed.call_count == 3
    assert node.set_brush_speed.call_count == 3
    assert node.rtk_left_speed == 0.0
    assert node.rtk_right_speed == 0.0


@pytest.mark.parametrize("waypoints", [[], [(120.0, 30.0, 0.0)]])
def test_repeated_hold_mode_keeps_stopping_without_repeated_context_reset(waypoints):
    callback = load_callback(
        "rtk_nav/rtk_nav/rtk_nav.py",
        "mode_callback",
        ControlMode=SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING"),
    )
    logger = Mock()
    node = SimpleNamespace(
        _last_mode_msg="AUTO_CLEANING",
        _fallback_episode=False,
        _fallback_candidate=False,
        _disarm_auto_cleaning_heading_gate=Mock(),
        _exit_ultrasonic_suppression=Mock(),
        _is_manual_intervention_pause=lambda: False,
        multi_waypoint_generator=object(),
        nav_running=True,
        nav_context={"nav_state": "IDLE", "calib_retry_count": 0},
        waypoints=waypoints,
        publish_stop_speed=Mock(),
        reset_nav_context=Mock(),
        get_logger=lambda: logger,
    )
    for _ in range(10):
        callback(node, SimpleNamespace(data="HOLD"))

    assert node.publish_stop_speed.call_count == 10
    assert node.reset_nav_context.call_count == (0 if waypoints else 1)
    assert logger.info.call_count == (0 if waypoints else 1)
    assert node.multi_waypoint_generator is None
    assert node.nav_running is False


def test_navigation_requested_hold_does_not_count_as_manual_intervention():
    callback = load_callback(
        "rtk_nav/rtk_nav/rtk_nav.py",
        "mode_callback",
        ControlMode=SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING"),
    )
    node = SimpleNamespace(
        _last_mode_msg="AUTO_CLEANING",
        _fallback_episode=False,
        _fallback_candidate=False,
        _fallback_lockout_reason=None,
        _disarm_auto_cleaning_heading_gate=Mock(),
        _exit_ultrasonic_suppression=Mock(),
        _begin_geofence_recovery=Mock(),
        _clear_imu_odom_fallback_session=Mock(),
        geofence_recovery_active=False,
        geofence_latched=False,
        _is_manual_intervention_pause=lambda: True,
        _resume_manual_intervention_pause=Mock(return_value=False),
        multi_waypoint_generator=None,
        nav_running=False,
        heading_abnormal_start_time=None,
        heading_timed_out=False,
        nav_context={
            "nav_state": "PAUSE",
            "pause_reason": "force_bearing_limit_cycle",
            "manual_intervention_seen": False,
            "calib_retry_count": 0,
        },
        waypoints=[(120.0, 30.0, 0.0)],
        publish_stop_speed=Mock(),
        get_logger=lambda: Mock(),
    )

    callback(node, SimpleNamespace(data="NORMAL"))

    assert node.nav_context["manual_intervention_seen"] is False


def test_navigation_force_bearing_hold_counts_as_recovery_ack():
    callback = load_callback(
        "rtk_nav/rtk_nav/rtk_nav.py",
        "state_callback",
        ControlMode=SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING", NORMAL="NORMAL"),
        NavState=SimpleNamespace(PAUSE="PAUSE"),
    )
    node = SimpleNamespace(
        last_state="AUTO_CLEANING",
        _disarm_auto_cleaning_heading_gate=Mock(),
        _capture_hold_resume_snapshot=Mock(),
        _exit_ultrasonic_suppression=Mock(),
        geofence_recovery_active=False,
        geofence_latched=False,
        _fallback_episode=False,
        _fallback_candidate=False,
        _fallback_lockout_reason=None,
        current_control_mode="AUTO_CLEANING",
        _is_manual_intervention_pause=lambda: True,
        nav_running=True,
        heading_abnormal_start_time=1.0,
        heading_timed_out=True,
        nav_context={
            "nav_state": "PAUSE",
            "pause_reason": "force_bearing_limit_cycle",
            "manual_intervention_seen": False,
            "calib_retry_count": 2,
        },
        brush_active=False,
        publish_stop_speed=Mock(),
        publish_nav_context=Mock(),
        get_logger=lambda: Mock(),
    )

    callback(node, SimpleNamespace(data="HOLD"))

    assert node.nav_context["manual_intervention_seen"] is True


def test_manual_confirmation_requires_only_hold():
    """底盘保持 HOLD 即可确认，不再等待实测轮速停稳。

    2026-12-11 现场：静止后反馈停发、残留低速采样，停稳判据让
    "人工确认被拒绝"持续 6 次，人工无法放行只能重启服务。
    """
    callback = load_callback(
        "rtk_nav/rtk_nav/rtk_nav.py", "manual_intervention_ack_callback",
        ControlMode=SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING"),
        NavState=SimpleNamespace(PAUSE="PAUSE"),
    )
    node = SimpleNamespace(
        last_state="HOLD", current_control_mode="NORMAL", geofence_latched=False,
        nav_context={"manual_intervention_seen": False},
        _is_manual_intervention_pause=lambda: True,
        _boundary_chassis_stopped=Mock(return_value=False),
        publish_nav_state=Mock(), publish_nav_context=Mock(), get_logger=lambda: Mock(),
    )

    callback(node, SimpleNamespace(data="CONFIRM"))
    assert node.nav_context["manual_intervention_seen"] is True
    node._boundary_chassis_stopped.assert_not_called()

    # 非 HOLD 或围栏锁存时仍拒绝确认。
    node.nav_context["manual_intervention_seen"] = False
    node.last_state = "FORWARD"
    callback(node, SimpleNamespace(data="CONFIRM"))
    assert node.nav_context["manual_intervention_seen"] is False

    node.last_state = "HOLD"
    node.geofence_latched = True
    callback(node, SimpleNamespace(data="CONFIRM"))
    assert node.nav_context["manual_intervention_seen"] is False


def test_manual_takeover_waits_for_hold_before_sending_confirmation():
    note = load_callback(
        "motor_control/motor_control/motor_control.py", "_note_manual_takeover"
    )
    service = load_callback(
        "motor_control/motor_control/motor_control.py", "_service_manual_takeover",
        time=time,
        MANUAL_TAKEOVER_MAX_ATTEMPTS=8,
        MANUAL_TAKEOVER_RETRY_INTERVAL_SEC=1.0,
    )
    node = SimpleNamespace(
        nav_status="PAUSE", current_control_mode="NORMAL", current_status="FORWARD",
        rc_control=False, web_control_active=False, _manual_takeover_pending=False,
        _publish_manual_intervention_ack=Mock(),
        _manual_takeover_chassis_stopped=Mock(return_value=False),
    )
    note(node, "方向键")
    service(node)
    node._publish_manual_intervention_ack.assert_not_called()
    node.current_status = "HOLD"
    service(node)
    node._publish_manual_intervention_ack.assert_not_called()
    assert node._manual_takeover_pending is True
    node._manual_takeover_chassis_stopped.return_value = True
    service(node)
    node._publish_manual_intervention_ack.assert_called_once()
    # 确认改为按 1s 间隔重发上限 8 次，发送后保留 pending 以便导航侧漏收时补发。
    assert node._manual_takeover_pending is True
    assert node._manual_takeover_attempts == 1
    # 冷却期内不重复发送。
    service(node)
    node._publish_manual_intervention_ack.assert_called_once()
    node.current_control_mode = "AUTO_CLEANING"
    service(node)
    assert node._manual_takeover_pending is False


def test_manual_takeover_stop_check_requires_fresh_zero_wheel_feedback():
    stopped = load_callback(
        "motor_control/motor_control/motor_control.py",
        "_manual_takeover_chassis_stopped",
        math=math,
        MANUAL_TAKEOVER_MAX_FEEDBACK_AGE_SEC=0.25,
        MANUAL_TAKEOVER_MAX_WHEEL_RPM=0.5,
    )
    now_ns = 1_000_000_000
    node = SimpleNamespace(
        get_clock=Mock(
            return_value=SimpleNamespace(
                now=Mock(return_value=SimpleNamespace(nanoseconds=now_ns))
            )
        ),
        motor_ctrl=SimpleNamespace(get_feedback_snapshot=Mock(
            return_value=[
                {"actual_velocity": 0.0, "actual_velocity_stamp_ns": now_ns},
                {"actual_velocity": 0.0, "actual_velocity_stamp_ns": now_ns},
            ]
        )),
    )

    assert stopped(node) is True

    node.motor_ctrl.get_feedback_snapshot.return_value[0]["actual_velocity"] = 2.0
    assert stopped(node) is False

    node.motor_ctrl.get_feedback_snapshot.return_value[0]["actual_velocity"] = 0.0
    node.motor_ctrl.get_feedback_snapshot.return_value[0][
        "actual_velocity_stamp_ns"
    ] = 0
    assert stopped(node) is False

    node.motor_ctrl.get_feedback_snapshot.return_value[0][
        "actual_velocity_stamp_ns"
    ] = now_ns
    assert stopped(node) is True

    node.motor_ctrl.get_feedback_snapshot.return_value[0][
        "actual_velocity_stamp_ns"
    ] = now_ns - 1_000_000_000
    assert stopped(node) is False


def test_manual_hold_records_a_new_stop_before_feedback_can_confirm():
    callback = load_callback(
        "rtk_nav/rtk_nav/rtk_nav.py", "state_callback",
        ControlMode=SimpleNamespace(AUTO_CLEANING="AUTO_CLEANING", NORMAL="NORMAL"),
        NavState=SimpleNamespace(PAUSE="PAUSE"),
        POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON=(
            "post_calib_lateral_recovery_failed"
        ),
    )
    node = SimpleNamespace(
        last_state="FORWARD", _boundary_stop_stamp_ns=123,
        _disarm_auto_cleaning_heading_gate=Mock(), _exit_ultrasonic_suppression=Mock(),
        _capture_hold_resume_snapshot=Mock(),
        geofence_recovery_active=False, geofence_latched=False,
        _fallback_episode=False, _fallback_candidate=False, _fallback_lockout_reason=None,
        current_control_mode="NORMAL", nav_running=False, heading_abnormal_start_time=None,
        heading_timed_out=False, nav_context={"calib_retry_count": 0}, brush_active=False,
        publish_stop_speed=Mock(), publish_nav_context=Mock(), get_logger=lambda: Mock(),
    )
    callback(node, SimpleNamespace(data="HOLD"))
    assert node._boundary_stop_stamp_ns is None
    node.publish_stop_speed.assert_called_once()
