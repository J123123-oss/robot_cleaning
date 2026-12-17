# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Generator, Optional, Tuple
from unittest.mock import Mock

import pytest


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"

class MotionCommand(SimpleNamespace):
    RUN = 2


@pytest.fixture
def boundary_node():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    source_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    methods = {
        "_apply_travel_boundary", "_get_motion_direction_from_speed", "_get_motion_brush_speed",
        "_edge_turn_brush_off_active", "_edge_turn_brush_reverse_active",
        "_keep_brush_during_waypoint_stop",
        "_raw_boundary_sensor_names", "_boundary_sensors_for_motion", "_blocked_boundary_actions",
        "_active_boundary_sensor_names", "_get_live_blocked_directions",
        "_is_retreat_turn_blocked", "_is_calibration_boundary_active",
        "_service_calibration_boundary", "_select_retreat_plan", "_select_escape_plan",
        "_retreat_to_waypoint", "_clear_retreat_context", "_start_boundary_correction",
        "get_boundary_correct_speed", "_reset_boundary_correction", "_reset_boundary_cycle_tracking",
        "_boundary_correction_clearance",
        "_fallback_entry_block_reason", "_fallback_age", "_process_imu_odom_fallback",
        "_update_blocked_directions", "io_data_rtk_callback", "_boundary_motion_inhibited",
        "_handle_boundary_stop_feedback_missing", "_boundary_drive_feedback_status",
        "_boundary_chassis_stopped", "_stop_on_boundary_io_loss", "_publish_motor_speed",
        "_boundary_blocks_motion", "_boundary_io_timed_out",
        "_reset_boundary_debounce", "drive_twist_callback", "rtk_timer_callback",
        "_calibrate_with_boundary_retreat", "_is_manual_intervention_pause",
        "_resume_manual_intervention_pause", "_pause_boundary_retreat_timeout",
        "_use_calibration_position_correction", "_process_boundary_io_sample",
        "_pause_for_boundary_io_timeout", "_resume_from_boundary_io_timeout",
        "_post_calib_brush_held_off", "_resume_from_rtk_timeout",
        "_log_io_timeout_diagnostics", "io_data_diagnostics_callback",
    }
    body = [item for item in source_class.body
            if isinstance(item, ast.FunctionDef) and item.name in methods]
    node_class = ast.ClassDef("BoundaryNode", [], [], body, [])
    constants = [item for item in tree.body if isinstance(item, ast.Assign)]
    classes = [item for item in tree.body if isinstance(item, ast.ClassDef)
               and item.name in {"NavState", "ControlMode", "BoundaryCorrectState",
                                  "RetreatPhase", "RetreatResult", "CalibOrigin"}]
    clock = SimpleNamespace(monotonic=Mock(return_value=10.0))
    scope = {"Optional": Optional, "Generator": Generator, "Tuple": Tuple, "math": math,
             "time": clock, "UInt8": SimpleNamespace, "Vector3": SimpleNamespace, "TwistStamped": SimpleNamespace,
             "RtkMotionCommand": MotionCommand, "fallback_budget_exhausted": Mock(return_value=False),
             "rclpy": SimpleNamespace(ok=lambda: True),
             "segment_allowed_by_payload": lambda start, end, payload: False}
    exec(compile(ast.fix_missing_locations(ast.Module(constants + classes + [node_class], [])),
                 str(SOURCE_PATH), "exec"), scope)
    node = scope["BoundaryNode"]()
    node._rtk_motion_hold = False
    node._rtk_motion_stale = Mock(return_value=False)
    node._hold_for_rtk_motion = Mock(return_value=False)
    node.mid_left = node.mid_right = node.back_left = node.back_right = False
    node.confirmed_sensors = set()
    node.blocked_directions = set()
    node.clock = clock
    node.imu_yaw = 0.0
    node.latlon_to_utm = lambda lat, lon: (lon * 100000.0, lat * 100000.0)
    node.boundary_clearance_distance_m = 0.5
    node.enable_geofence = False
    node.rtk_solution_ready = True
    node._position_sample_trusted = True
    node._position_trusted_time = 10.0
    node.boundary_cycle_count = 0
    node.boundary_cycle_sensor_signature = ()
    node._reset_boundary_correction()
    node.BOUNDARY_BACK_DURATION = 2.0
    node.correct_speed_scale = 0.4
    node.current_gps = (120.1, 30.1)
    node.nav_context = {}
    node.get_logger = Mock()
    node._is_ultrasonic_suppression_allowed = Mock(return_value=False)
    node.current_control_mode = "AUTO_CLEANING"
    node._last_motor_left = node._last_motor_right = 0.0
    node._boundary_stop_until = None
    node._boundary_stop_stamp_ns = None
    node._boundary_drive_stamp_ns = 0
    node._boundary_drive_velocity = (0.0, 0.0)
    node._boundary_feedback_warn_time = 0.0
    node.nav_running = False
    node.multi_waypoint_generator = None
    node.brush_active = False
    node.publish_nav_state = Mock()
    node.last_io_time = 10.0
    node.enable_io_timeout_protection = True
    node._io_sample_pending = False
    node._raw_boundary_stop_pending = False
    node._io_gap_reset_requested = False
    node._io_timeout_pending = False
    node._io_timeout_gap_sec = None
    node._io_diag_seq_last = None
    node._io_diag_seq_missing = 0
    node._io_diag_sample_monotonic = None
    node._io_diag_received_monotonic = None
    node._log_io_timeout_diagnostics = Mock()
    node._boundary_io_recovery_since = None
    node.geofence_latched = False
    node.geofence_recovery_active = False
    node._arrival_confirmation = Mock()
    node.enable_calib_position_correction = False
    node.get_clock = Mock()
    node.get_clock().now.side_effect = lambda: SimpleNamespace(
        nanoseconds=int(clock.monotonic() * 1e9), to_msg=lambda: None,
    )
    node.motor_speed_pub = Mock()
    node.motion_command_pub = Mock()
    node._motion_brush_action = Mock(side_effect=lambda moving: 2 if moving else 1)
    node.brush_active = True
    node.brush_speed_rpm = 70.0
    node._last_brush_drive_direction = "FORWARD"
    node.publish_stop_speed = Mock(side_effect=lambda: node._publish_motor_speed(0, 0, stop=True))
    node._pause_boundary_retreat_timeout = Mock()
    return node


def sample_stopped_chassis(node, now):
    node.clock.monotonic.return_value = now
    node.last_io_time = now
    node._position_trusted_time = now
    sec, nanosec = divmod(int(now * 1e9), 1_000_000_000)
    node.drive_twist_callback(SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        twist=SimpleNamespace(linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0)),
    ))


@pytest.mark.parametrize("trigger_during_step", [False, True])
def test_calibration_discards_turn_when_sensor_triggers(boundary_node, trigger_during_step):
    node = boundary_node
    node.nav_context = {"nav_state": "INITIAL_MOVE"}
    node._clear_retreat_context = Mock()
    node._maybe_enable_geometric_retreat = Mock(return_value=False)

    def turn(target_heading, target_waypoint=None, enable_position_correction=False):
        node.mid_left = True
        yield (4.0, 4.0)

    node.calibrate_heading_at_waypoint = Mock(side_effect=turn)
    if not trigger_during_step:
        node.mid_left = True
    generator = node._calibrate_with_boundary_retreat(90.0, (120.1, 30.1, 90.0), "test")

    assert next(generator) == (0.0, 0.0)
    node.publish_stop_speed.assert_called()
    if not trigger_during_step:
        node.calibrate_heading_at_waypoint.assert_not_called()
    generator.close()


def test_sensor_release_does_not_clear_boundary_manual_pause(boundary_node):
    node = boundary_node
    node._pause_boundary_retreat_timeout = type(node)._pause_boundary_retreat_timeout.__get__(node)
    node.nav_context = {"nav_state": "WAYPOINT_CALIB"}
    node.set_rtk_error_bits = Mock()
    node.publish_nav_state = Mock()
    node._pause_boundary_retreat_timeout("p1_no_safe_candidate", "test")
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))

    assert node._is_manual_intervention_pause()
    assert not node._resume_manual_intervention_pause()
    assert node.nav_context["pause_reason"] == "boundary_retreat_timeout"


@pytest.mark.parametrize("speed,sensor,should_stop", [
    ((-10.0, 11.0), "mid_left", True),
    ((-10.0, 11.0), "back_left", False),
    ((10.0, -11.0), "back_right", True),
    ((10.0, -11.0), "mid_right", False),
])
def test_raw_io_stops_only_the_planned_translation(boundary_node, speed, sensor, should_stop):
    setattr(boundary_node, sensor, True)
    output = boundary_node._apply_travel_boundary(*speed)
    assert output == ((0.0, 0.0) if should_stop else speed)
    assert boundary_node.publish_stop_speed.called is should_stop
    assert not boundary_node.boundary_correct_locked


def test_confirmed_rear_does_not_mask_fresh_front_trigger(boundary_node):
    boundary_node.confirmed_sensors = {"back_left"}
    boundary_node.mid_left = boundary_node.back_left = True
    assert boundary_node._apply_travel_boundary(-10.0, 10.0) == (0.0, 0.0)
    boundary_node.publish_stop_speed.assert_called_once()
    assert not boundary_node.boundary_correct_locked


def test_confirmed_front_starts_straight_escape_until_rear_triggers(boundary_node):
    boundary_node.mid_left = True
    boundary_node.confirmed_sensors = {"mid_left"}
    assert boundary_node._apply_travel_boundary(-10.0, 10.0) == (0.0, 0.0)
    assert boundary_node.boundary_correct_locked
    assert boundary_node.boundary_correct_start_time is None
    assert boundary_node.get_boundary_correct_speed() == (0.0, 0.0)
    assert boundary_node.boundary_correct_start_time is None

    boundary_node.clock.monotonic.return_value = 11.0
    boundary_node.last_io_time = 11.0
    boundary_node._position_trusted_time = 11.0
    boundary_node._boundary_drive_stamp_ns = 11_000_000_000
    boundary_node._boundary_drive_velocity = (0.0, 0.2)
    assert boundary_node.get_boundary_correct_speed() == (0.0, 0.0)
    boundary_node._boundary_drive_velocity = (0.0, 0.0)
    left, right = boundary_node.get_boundary_correct_speed()
    assert left > 0 > right
    assert boundary_node.boundary_correct_start_time == 11.0

    boundary_node.back_right = True
    assert boundary_node.get_boundary_correct_speed() == (0.0, 0.0)
    boundary_node._pause_boundary_retreat_timeout.assert_called_once()


def test_ordinary_correction_waits_for_all_sensors_before_return_turn(boundary_node):
    node = boundary_node
    node.mid_right = True
    node.confirmed_sensors = {"mid_right"}
    node._apply_travel_boundary(-10.0, 10.0)
    sample_stopped_chassis(node, 10.1)
    node.get_boundary_correct_speed()
    node.current_gps = (120.1, 30.099994)
    sample_stopped_chassis(node, 12.11)
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    node.get_heading_error = lambda _: -15.0
    assert node.get_boundary_correct_speed() == (0.0, 0.0)

    node.current_control_mode = "AUTO_CLEANING"
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))
    node._process_boundary_io_sample(12.32)
    sample_stopped_chassis(node, 12.32)
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))
    node._process_boundary_io_sample(12.65)
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    sample_stopped_chassis(node, 12.65)
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    sample_stopped_chassis(node, 12.75)
    node.get_adaptive_turn_speed = lambda _: 5.0
    node.get_speed_correction = lambda _: 0.0
    assert node.get_boundary_correct_speed() == (5.0, 5.0)


def test_ordinary_correction_requires_clearance_distance_before_returning(
    boundary_node,
):
    node = boundary_node
    node.back_right = True
    node.confirmed_sensors = {"back_right"}
    node.current_gps = (120.1, 30.1)
    node.latlon_to_utm = lambda lat, lon: (lon * 100000.0, lat * 100000.0)
    node.boundary_clearance_distance_m = 0.5
    node._apply_travel_boundary(10.0, -10.0)
    sample_stopped_chassis(node, 10.1)
    node.get_boundary_correct_speed()

    node.current_gps = (120.1, 30.100002)
    sample_stopped_chassis(node, 12.11)
    assert node.get_boundary_correct_speed()[0] < 0
    assert node.boundary_correct_state == "BACKING"


def test_ordinary_correction_returns_after_clearance_distance(boundary_node):
    node = boundary_node
    node.back_right = True
    node.confirmed_sensors = {"back_right"}
    node.current_gps = (120.1, 30.1)
    node.latlon_to_utm = lambda lat, lon: (lon * 100000.0, lat * 100000.0)
    node.boundary_clearance_distance_m = 0.5
    node._apply_travel_boundary(10.0, -10.0)
    sample_stopped_chassis(node, 10.1)
    node.get_boundary_correct_speed()

    node.current_gps = (120.1, 30.100006)
    sample_stopped_chassis(node, 12.11)
    node.confirmed_sensors.clear()
    node.back_right = False
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    sample_stopped_chassis(node, 12.32)
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    sample_stopped_chassis(node, 12.65)
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    sample_stopped_chassis(node, 12.75)
    node.get_heading_error = lambda _: -15.0
    node.get_adaptive_turn_speed = lambda _: 5.0
    node.get_speed_correction = lambda _: 0.0
    assert node.get_boundary_correct_speed() == (5.0, 5.0)


def test_ordinary_correction_rejects_escape_outside_fence(boundary_node):
    node = boundary_node
    node.back_right = True
    node.confirmed_sensors = {"back_right"}
    node.enable_geofence = True
    node.geofence_payload = {"areas": []}
    node.trip_geofence_stop = Mock()
    node._apply_travel_boundary(10.0, -10.0)
    sample_stopped_chassis(node, 10.1)
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    node.trip_geofence_stop.assert_called_once_with(
        "boundary_correction_outside_allowed_region"
    )


def test_ordinary_correction_ignores_lateral_slip_and_stale_position(boundary_node):
    node = boundary_node
    node.back_right = True
    node.confirmed_sensors = {"back_right"}
    node._apply_travel_boundary(10.0, -10.0)
    sample_stopped_chassis(node, 10.1)
    node.get_boundary_correct_speed()
    node.current_gps = (120.100010, 30.1)
    sample_stopped_chassis(node, 12.2)
    assert node.get_boundary_correct_speed()[0] < 0
    node.clock.monotonic.return_value = 13.0
    assert node.get_boundary_correct_speed() == (0.0, 0.0)
    assert node.boundary_correct_state == "BACKING"


@pytest.mark.parametrize("rear_trigger_during_turn", [False, True])
def test_geometric_retreat_uses_straight_escape_when_turn_is_blocked(
    boundary_node, rear_trigger_during_turn
):
    boundary_node.back_right = not rear_trigger_during_turn
    boundary_node.calc_distance_to_waypoint = lambda _: 1.0
    boundary_node.calculate_bearing = lambda *_: 15.0
    boundary_node.normalize_angle = lambda value: (value + 180) % 360 - 180
    boundary_node.get_heading_error = lambda target: target
    boundary_node.calibrate_heading_at_waypoint = Mock(return_value=iter([(4.0, 4.0)]))
    retreat = boundary_node._retreat_to_waypoint((120.0, 30.0, 90.0))
    assert next(retreat) == (0.0, 0.0)
    boundary_node.publish_stop_speed()
    sample_stopped_chassis(boundary_node, 10.1)

    if rear_trigger_during_turn:
        assert next(retreat) == (4.0, 4.0)
        boundary_node._publish_motor_speed(4.0, 4.0)
        boundary_node.back_right = True
    assert next(retreat) == (0.0, 0.0)
    boundary_node.publish_stop_speed()
    if not rear_trigger_during_turn:
        boundary_node.calibrate_heading_at_waypoint.assert_not_called()
    assert boundary_node.nav_context["retreat_escape_start_time"] is None
    sample_stopped_chassis(boundary_node, 10.2)
    left, right = next(retreat)
    assert left < 0 < right
    boundary_node.mid_left = True
    assert next(retreat) == (0.0, 0.0)
    with pytest.raises(StopIteration) as completed:
        next(retreat)
    assert completed.value.value == "p1_no_safe_candidate"


def test_geometric_escape_keeps_reversing_after_sensor_release(boundary_node):
    node = boundary_node
    node.calc_distance_to_waypoint = lambda _: 1.0
    node.calculate_bearing = lambda *_: 15.0
    node.normalize_angle = lambda value: (value + 180) % 360 - 180
    node.get_heading_error = lambda target: target
    node.calibrate_heading_at_waypoint = Mock(return_value=iter([(4.0, 4.0)]))
    retreat = node._retreat_to_waypoint((120.0, 30.0, 90.0))

    assert next(retreat) == (0.0, 0.0)
    node.publish_stop_speed()
    sample_stopped_chassis(node, 10.1)
    node.mid_left = True
    assert next(retreat) == (0.0, 0.0)
    sample_stopped_chassis(node, 10.2)
    left, right = next(retreat)
    assert left > 0 > right
    node._publish_motor_speed(left, right)

    node.mid_left = False
    node.clock.monotonic.return_value = 10.5
    left, right = next(retreat)
    assert left > 0 > right


def test_fallback_filters_sensors_on_entry_callback_and_timer(boundary_node):
    node = boundary_node
    node.current_control_mode = node.last_state = "AUTO_CLEANING"
    node.nav_context = {"nav_state": "WAYPOINT_MOVE", "target_waypoint": (120.0, 30.0, 0.0)}
    node.current_waypoint_idx = 1
    node.waiting_for_next_unloading = False
    node.stanley_path_direction = 0.0
    node.odom_linear_velocity_mps = 0.1
    node.last_wtrtk_time = node.last_odom_time = node.last_io_time = 10.0
    node._last_motor_left, node._last_motor_right = (-10.0, 10.0)
    node._fallback_candidate = {"anchor_xy": (0.0, 0.0), "estimator_valid": True}
    node.enable_imu_odom_fallback = True
    node._fallback_lockout_reason = None
    node._pause_imu_odom_fallback = Mock()
    node._advance_imu_odom_recovery = Mock()
    node._fallback_segment_end_reached = Mock(return_value=False)
    node._publish_imu_odom_fallback_speed = Mock()
    node._fallback_episode = {
        "active": True, "direction": "FORWARD", "estimator_valid": True,
        "waypoint_idx": 1, "target_waypoint": node.nav_context["target_waypoint"],
        "path_direction_deg": 0.0, "fallback_elapsed_sec": 0.0, "fallback_distance_m": 0.0,
    }
    node.io_data_rtk_callback(SimpleNamespace(data=0b1011))  # 仅后左触发。
    node._process_boundary_io_sample(10.0)
    assert node.sensors_status == 0b0100
    assert node._fallback_entry_block_reason(10.0) is None
    assert node._process_imu_odom_fallback(10.0)
    node._pause_imu_odom_fallback.assert_not_called()
    node._publish_imu_odom_fallback_speed.assert_called_once()

    node.io_data_rtk_callback(SimpleNamespace(data=0b1010))  # 新触发前左。
    node._process_boundary_io_sample(10.0)
    assert node._fallback_entry_block_reason(10.0) == "current_motion_not_straight"
    assert node.motion_command_pub.publish.call_args.args[0].left_rpm == 0.0
    node._pause_imu_odom_fallback.assert_called_once_with(
        "imu_odom_fallback_boundary_blocked", 10.0, lockout=True
    )
    node._pause_imu_odom_fallback.reset_mock()
    assert node._process_imu_odom_fallback(10.0)
    node._pause_imu_odom_fallback.assert_called_once_with(
        "imu_odom_fallback_boundary_blocked", 10.0, lockout=True
    )
    node._publish_imu_odom_fallback_speed.assert_called_once()


@pytest.mark.parametrize("turn_error", [-15.0, 15.0])
@pytest.mark.parametrize("sensor", ["mid_left", "mid_right", "back_left", "back_right"])
def test_retreat_turn_blocks_on_each_of_the_four_sensors(boundary_node, sensor, turn_error):
    setattr(boundary_node, sensor, True)
    boundary_node.get_heading_error = lambda _: turn_error
    assert boundary_node._is_retreat_turn_blocked(0.0)


def test_bridge_suppression_still_applies_to_new_move_and_calibration_io(boundary_node):
    boundary_node.mid_left = True
    boundary_node._is_ultrasonic_suppression_allowed.return_value = True
    assert boundary_node._apply_travel_boundary(-10.0, 10.0) == (-10.0, 10.0)
    assert not boundary_node._is_calibration_boundary_active()
    boundary_node.confirmed_sensors = {"mid_left"}
    assert boundary_node._is_calibration_boundary_active()


def test_bridge_suppression_allows_new_raw_hit_without_disabling_io_watchdog(boundary_node):
    node = boundary_node
    node._is_ultrasonic_suppression_allowed.return_value = True
    node._publish_motor_speed(-10, 10)
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    node.publish_stop_speed.assert_not_called()
    node.clock.monotonic.return_value = 10.6
    node._publish_motor_speed(-10, 10)
    assert node.motor_speed_pub.publish.call_args.args[0].x == 0


@pytest.mark.parametrize("protection_enabled", [True, False])
def test_io_timeout_controls_progress_of_navigation_timer(boundary_node, protection_enabled):
    node = boundary_node
    node._fallback_diagnostics_active = Mock(return_value=False)
    node._last_nav_context_publish = 10.0
    node.update_cleaning_area = Mock()
    node.ultrasonic_suppression_active = False
    node.geofence_latched = False
    node._position_guard = SimpleNamespace(blocked=False)
    node.enforce_geofence = Mock(return_value=False)
    node.update_rtk_error_status = Mock()
    node.rtk_error_code = 0
    node._is_manual_intervention_pause = Mock(return_value=False)
    node.waiting_for_next_unloading = False
    node.enable_imu_odom_fallback = False
    node.enable_io_timeout_protection = protection_enabled
    node.handle_rtk_data_timeout = Mock(return_value=True)
    node._service_geofence_auto_recovery_progress = Mock()
    node._service_geofence_path_retry = Mock(return_value=False)
    node.clock.monotonic.return_value = 10.6
    node.rtk_timer_callback()
    assert node.publish_stop_speed.called is protection_enabled
    assert node.handle_rtk_data_timeout.called is not protection_enabled
    assert node.get_logger.return_value.warn.called is protection_enabled


@pytest.mark.parametrize("io_time", [None, 9.4])
def test_missing_or_stale_io_blocks_both_motion_topics(boundary_node, io_time):
    node = boundary_node
    node.last_io_time = io_time
    node._publish_motor_speed(-10, 10)
    legacy = node.motor_speed_pub.publish.call_args.args[0]
    stamped = node.motion_command_pub.publish.call_args.args[0]
    assert (legacy.x, legacy.y, legacy.z) == (0, 0, 0)
    assert (stamped.left_rpm, stamped.right_rpm, stamped.brush_rpm) == (0, 0, 0)


@pytest.mark.parametrize("io_time", [None, 9.7])
def test_disabled_watchdog_allows_both_motion_topics_without_fresh_io(boundary_node, io_time):
    node = boundary_node
    node.enable_io_timeout_protection = False
    node.last_io_time = io_time
    node._publish_motor_speed(-10, 10)
    legacy = node.motor_speed_pub.publish.call_args.args[0]
    stamped = node.motion_command_pub.publish.call_args.args[0]
    assert (legacy.x, legacy.y) == (-10, 10)
    assert (stamped.left_rpm, stamped.right_rpm) == (-10, 10)


def test_disabled_watchdog_still_stops_for_raw_hit_after_io_gap(boundary_node):
    node = boundary_node
    node.enable_io_timeout_protection = False
    node._publish_motor_speed(-10, 10)
    node.clock.monotonic.return_value = 10.4
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))
    node.publish_stop_speed.assert_not_called()
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    node.publish_stop_speed.assert_called_once()
    assert node.motion_command_pub.publish.call_args.args[0].left_rpm == 0


def test_raw_pulse_stops_immediately_and_survives_a_clear_frame(boundary_node):
    node = boundary_node
    node._publish_motor_speed(-10, 10)
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    node.publish_stop_speed.assert_called_once()
    assert node.motion_command_pub.publish.call_args.args[0].left_rpm == 0
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))
    node._publish_motor_speed(-10, 10)
    assert node.motor_speed_pub.publish.call_args.args[0].x == 0
    assert not node.boundary_correct_locked
    sample_stopped_chassis(node, 10.21)
    node._publish_motor_speed(-10, 10)
    assert node.motor_speed_pub.publish.call_args.args[0].x == -10


@pytest.mark.parametrize("speed,sensor", [
    ((-0.01, 20.0), "back_left"), ((20.0, -0.01), "mid_right"),
])
def test_tight_arc_checks_opposite_end(boundary_node, speed, sensor):
    setattr(boundary_node, sensor, True)
    assert boundary_node._apply_travel_boundary(*speed) == (0.0, 0.0)


def test_io_gap_during_escape_pauses_even_if_the_next_frame_is_clear(boundary_node):
    node = boundary_node
    node.mid_left = True
    node.confirmed_sensors = {"mid_left"}
    node._apply_travel_boundary(-10.0, 10.0)
    sample_stopped_chassis(node, 10.1)
    node._publish_motor_speed(*node.get_boundary_correct_speed())
    node.clock.monotonic.return_value = 10.7
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))
    # 接收回调只更新原始状态，不在订阅线程清理矫正；断流由主定时器处理。
    assert node.boundary_correct_locked
    assert node._io_sample_pending
    assert node._io_timeout_pending
    node._pause_for_boundary_io_timeout()
    assert not node.boundary_correct_locked
    node._pause_boundary_retreat_timeout.assert_called_once()


def test_io_callback_defers_boundary_confirmation_to_main_loop(boundary_node):
    node = boundary_node
    node.nav_context = {"nav_state": "WAYPOINT_MOVE"}
    node.clock.monotonic.return_value = 10.0
    node.io_data_rtk_callback(SimpleNamespace(data=0b1100))
    # 订阅回调不执行去抖确认，只缓存最新原始状态。
    assert not node.confirmed_sensors
    node._process_boundary_io_sample(10.0)

    node.clock.monotonic.return_value = 10.31
    node.io_data_rtk_callback(SimpleNamespace(data=0b1100))
    node._process_boundary_io_sample(10.31)
    assert node.confirmed_sensors == {"mid_left", "mid_right"}


def _prepare_timer_node(node):
    node._fallback_diagnostics_active = Mock(return_value=False)
    node._last_nav_context_publish = 10.0
    node.update_cleaning_area = Mock()
    node.ultrasonic_suppression_active = False
    node.geofence_latched = False
    node._position_guard = SimpleNamespace(blocked=False)
    node.enforce_geofence = Mock(return_value=False)
    node.update_rtk_error_status = Mock()
    node.rtk_error_code = 0
    node._is_manual_intervention_pause = Mock(return_value=False)
    node.waiting_for_next_unloading = False
    node.enable_imu_odom_fallback = False
    node.enable_io_timeout_protection = True
    node.handle_rtk_data_timeout = Mock(return_value=True)
    node._service_geofence_auto_recovery_progress = Mock()
    node._service_geofence_path_retry = Mock(return_value=False)


def test_recovered_io_gap_still_pauses_at_next_navigation_tick(boundary_node):
    node = boundary_node
    _prepare_timer_node(node)
    node.nav_context = {"nav_state": "WAYPOINT_MOVE"}
    node.last_io_time = 10.0
    node.clock.monotonic.return_value = 10.7
    node.io_data_rtk_callback(SimpleNamespace(data=0b1111))
    # 晚到样本已刷新 last_io_time，下一拍仍须按断流进入 PAUSE。
    assert node._io_timeout_pending
    node.rtk_timer_callback()
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["pause_reason"] == "boundary_io_timeout"


def test_io_recovery_resumes_navigation_from_timer(boundary_node):
    node = boundary_node
    _prepare_timer_node(node)
    node.nav_context = {
        "nav_state": "PAUSE",
        "pause_reason": "boundary_io_timeout",
        "pre_pause_state": "WAYPOINT_MOVE",
    }
    node._boundary_io_recovery_since = None
    node.last_io_time = 10.0
    node.clock.monotonic.return_value = 10.2
    node.rtk_timer_callback()
    # 恢复稳定窗口未满，保持 PAUSE。
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node._boundary_io_recovery_since is not None

    node.last_io_time = 10.8
    node.clock.monotonic.return_value = 10.8
    node.rtk_timer_callback()
    # 连续新鲜 IO 达到0.5秒后自动回到原航段并重复发布2秒。
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["pause_reason"] is None
    assert node.nav_context["pre_pause_state"] is None
    assert node.nav_context["io_resume_publish_until"] == pytest.approx(12.8)


def test_io_diagnostics_tracks_producer_sequence_gaps(boundary_node):
    node = boundary_node
    node.clock.monotonic.return_value = 10.0
    node.io_data_diagnostics_callback(
        SimpleNamespace(data=[1.0, 9.99, 0, 0, 10.0, 0.01])
    )
    node.io_data_diagnostics_callback(
        SimpleNamespace(data=[1.1, 10.01, 0, 0, 13.0, 0.02])
    )
    assert node._io_diag_seq_last == 13
    assert node._io_diag_seq_missing == 2
    assert node._io_diag_sample_monotonic == 10.01


def test_boundary_stop_without_drive_feedback_times_out_to_pause(boundary_node):
    node = boundary_node
    node.nav_context = {"nav_state": "WAYPOINT_MOVE"}
    node.current_control_mode = "AUTO_CLEANING"
    node.nav_running = True
    node.multi_waypoint_generator = object()
    node.brush_active = True

    node._publish_motor_speed(-10.0, 10.0)
    node.clock.monotonic.return_value = 10.1
    node.last_io_time = 10.1
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    assert node._boundary_stop_until == pytest.approx(10.3)
    node.publish_stop_speed.assert_called()
    assert node.get_logger.return_value.warn.called

    # 未到锁存上限：保持停车，不进入 PAUSE。
    node.clock.monotonic.return_value = 11.0
    node.last_io_time = 11.0
    assert node._boundary_motion_inhibited(11.0)
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"

    # 超过 2.0s 仍无 /motor/drive_twist：转 PAUSE 并上报原因。
    node.clock.monotonic.return_value = 12.11
    node.last_io_time = 12.11
    assert node._boundary_motion_inhibited(12.11)
    assert node.nav_context["nav_state"] == "PAUSE"
    assert node.nav_context["pause_reason"] == "boundary_feedback_missing"
    assert node.nav_context["pre_pause_state"] == "WAYPOINT_MOVE"
    assert node.nav_context["manual_intervention_seen"] is False
    assert not node.nav_running
    assert node.multi_waypoint_generator is None
    node.publish_nav_state.assert_called_with("PAUSE")
    assert node.get_logger.return_value.error.called

    node.publish_nav_state.reset_mock()
    node.clock.monotonic.return_value = 13.0
    node.last_io_time = 13.0
    assert node._boundary_motion_inhibited(13.0)
    node.publish_nav_state.assert_not_called()


def test_boundary_stop_with_fresh_feedback_clears_latch(boundary_node):
    node = boundary_node
    node.nav_context = {"nav_state": "WAYPOINT_MOVE"}
    node.current_control_mode = "AUTO_CLEANING"

    node._publish_motor_speed(-10.0, 10.0)
    node.clock.monotonic.return_value = 10.1
    node.last_io_time = 10.1
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    assert node._boundary_stop_until == pytest.approx(10.3)

    sample_stopped_chassis(node, 10.31)
    assert not node._boundary_motion_inhibited(10.31)
    assert node._boundary_stop_until is None
    assert node.nav_context["nav_state"] == "WAYPOINT_MOVE"


def _drive_sample(node, now, linear):
    sec, nanosec = divmod(int(now * 1e9), 1_000_000_000)
    node.drive_twist_callback(SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        twist=SimpleNamespace(linear=SimpleNamespace(x=linear), angular=SimpleNamespace(z=0.0)),
    ))


def test_fresh_feedback_while_decelerating_is_not_reported_as_missing(boundary_node):
    node = boundary_node
    node.nav_context = {"nav_state": "WAYPOINT_MOVE"}
    node._publish_motor_speed(-10.0, 10.0)
    node.clock.monotonic.return_value = 10.1
    node.last_io_time = 10.1
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    node.get_logger.return_value.warn.reset_mock()

    # 停车后新鲜样本仍显示 0.2m/s：正常减速，保持停车但不告警"缺失或过期"。
    node.clock.monotonic.return_value = 10.35
    node.last_io_time = 10.35
    _drive_sample(node, 10.35, 0.2)
    assert node._boundary_motion_inhibited(10.35)
    node.get_logger.return_value.warn.assert_not_called()

    node.clock.monotonic.return_value = 10.45
    node.last_io_time = 10.45
    _drive_sample(node, 10.45, 0.0)
    assert not node._boundary_motion_inhibited(10.45)
    assert node._boundary_stop_until is None


def test_stale_feedback_is_reported_with_diagnostics(boundary_node):
    node = boundary_node
    node.nav_context = {"nav_state": "WAYPOINT_MOVE"}
    _drive_sample(node, 9.0, 0.0)
    node._publish_motor_speed(-10.0, 10.0)
    node.clock.monotonic.return_value = 10.1
    node.last_io_time = 10.1
    node.io_data_rtk_callback(SimpleNamespace(data=0b1110))
    node.get_logger.return_value.warn.reset_mock()

    node.clock.monotonic.return_value = 10.4
    node.last_io_time = 10.4
    assert node._boundary_motion_inhibited(10.4)
    message = node.get_logger.return_value.warn.call_args.args[0]
    assert "缺失或过期" in message and "status=stale" in message


def test_boundary_feedback_warn_time_is_initialized_in_constructor():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    init = next(
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name == "__init__"
    )
    assigned = {
        target.attr
        for item in ast.walk(init)
        if isinstance(item, ast.Assign)
        for target in item.targets
        if isinstance(target, ast.Attribute)
    }
    assert "_boundary_feedback_warn_time" in assigned
