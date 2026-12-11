# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

import ast
import math
import time
import unittest
from pathlib import Path
from types import MethodType, SimpleNamespace


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _source_tree():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    return source, ast.parse(source)


def _function(tree, name):
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.name == name
    )


class HeadingRecoveryGateContractTest(unittest.TestCase):

    def test_stability_parameters_require_five_second_convergence(self):
        source, _ = _source_tree()

        self.assertIn("HEADING_STABILITY_SETTLE_WINDOW = 5.0", source)
        self.assertIn("HEADING_STABILITY_SETTLE_RANGE = 1.0", source)
        self.assertIn("AUTO_HEADING_GATE_TIMEOUT = 600.0", source)

    def test_heading_gate_requires_short_and_settle_windows(self):
        _, tree = _source_tree()
        callback = ast.unparse(_function(tree, "heading_callback"))

        self.assertIn("tracking_active = self._auto_heading_gate_pending", callback)
        self.assertIn("HEADING_STABILITY_SETTLE_WINDOW", callback)
        self.assertIn("short_range <= HEADING_STABILITY_RANGE", callback)
        self.assertIn("settle_range <= HEADING_STABILITY_SETTLE_RANGE", callback)
        self.assertIn("settle_window_dur >= HEADING_STABILITY_SETTLE_WINDOW", callback)

    def test_initial_cleaning_gate_requires_expected_heading_range(self):
        source, tree = _source_tree()
        helper = ast.unparse(_function(tree, "_prepare_auto_cleaning_heading_gate"))
        timer = ast.unparse(_function(tree, "rtk_timer_callback"))

        self.assertIn("INITIAL_HEADING_MIN = -180", source)
        self.assertIn("INITIAL_HEADING_MAX = 180", source)
        self.assertIn("_auto_heading_gate_initial_direction_required", helper)
        self.assertIn("current_state == NavState.IDLE", helper)
        self.assertIn("not preserve_heading_history", helper)
        callback = ast.unparse(_function(tree, "heading_callback"))
        self.assertIn("INITIAL_HEADING_MIN", callback)
        self.assertIn("INITIAL_HEADING_MAX", callback)
        self.assertIn("_heading_stability_history.clear()", callback)

    def test_quality_loss_resets_sampling_epoch_and_timeout_start(self):
        _, tree = _source_tree()
        callback = ast.unparse(_function(tree, "heading_callback"))

        self.assertIn("self._auto_heading_gate_start_time = None", callback)
        self.assertIn("self._auto_heading_gate_start_time = now", callback)

    def test_short_quality_gap_bridges_but_long_gap_restarts_qualification(self):
        source, tree = _source_tree()
        callback = ast.unparse(_function(tree, "heading_callback"))
        helper = ast.unparse(_function(tree, "_prepare_auto_cleaning_heading_gate"))

        self.assertIn("HEADING_QUALITY_GAP_MAX = 3.0", source)
        self.assertIn("HEADING_FIXED_CONFIRM_WINDOW = 1.0", source)
        self.assertIn("gap_elapsed > HEADING_QUALITY_GAP_MAX", callback)
        self.assertIn("self._heading_stability_history.clear()", callback)
        self.assertIn("self._auto_heading_gate_start_time = now", callback)
        self.assertIn("preserve_heading_history", helper)
        self.assertIn("force=True", callback)

    def test_float_frames_bridge_without_polluting_stability_window(self):
        _, tree = _source_tree()
        callback = ast.unparse(_function(tree, "heading_callback"))

        self.assertIn("can_track_heading = current_sample_fixed", callback)
        self.assertIn("self._heading_stability_history.append", callback)

    def test_settle_window_keeps_boundary_margin_and_uses_recent_samples(self):
        source, tree = _source_tree()
        callback = ast.unparse(_function(tree, "heading_callback"))

        self.assertIn(
            "HEADING_STABILITY_HISTORY_RETENTION = HEADING_STABILITY_SETTLE_WINDOW + 1.0",
            source,
        )
        self.assertIn("settle_history =", callback)
        self.assertIn("len(settle_history) >= 20", callback)

    def test_fixed_recovery_has_confirmation_delay(self):
        _, tree = _source_tree()
        timer = ast.unparse(_function(tree, "rtk_timer_callback"))

        self.assertIn("HEADING_FIXED_CONFIRM_WINDOW", timer)
        self.assertIn("self.publish_stop_speed()", timer)

    def test_heading_gate_is_visible_as_auto_resume_pause(self):
        _, tree = _source_tree()
        helper = ast.unparse(_function(tree, "_prepare_auto_cleaning_heading_gate"))
        timer = ast.unparse(_function(tree, "rtk_timer_callback"))
        recovery = ast.unparse(_function(tree, "heading_callback"))

        self.assertIn("self.nav_context['nav_state'] = NavState.PAUSE", helper)
        self.assertIn("self.nav_context['pause_reason'] = 'auto_heading_gate'", helper)
        self.assertIn("self.publish_nav_state(NavState.PAUSE)", helper)
        self.assertIn("'auto_heading_gate'", timer)
        self.assertIn("保持PAUSE", recovery)

    def test_gate_release_aligns_waypoint_move_before_generator_creation(self):
        source, tree = _source_tree()
        self.assertIn("def _start_auto_heading_gate_path_alignment", source)

        timer = ast.unparse(_function(tree, "rtk_timer_callback"))
        helper = ast.unparse(_function(tree, "_start_auto_heading_gate_path_alignment"))
        alignment_call = timer.index("_start_auto_heading_gate_path_alignment")
        generator_create = timer.index("self.multi_waypoint_generator = self.multi_waypoint_nav_generator")

        self.assertLess(alignment_call, generator_create)
        self.assertIn("self.start_heading_recalibration", helper)
        self.assertIn("self.nav_context['nav_state'] = NavState.WAYPOINT_CALIB", helper)

    def test_gate_release_handles_path_direction_before_first_segment(self):
        from test_segment_direction_recovery import make_node

        node, _ = make_node()
        node.stanley_path_direction = None
        self.assertTrue(node._start_auto_heading_gate_path_alignment())
        self.assertGreater(node.nav_context["calib_target_heading"], 91.0)
        self.assertLess(node.nav_context["calib_target_heading"], 92.0)

    def test_initial_move_does_not_duplicate_heading_gate_inside_generator(self):
        _, tree = _source_tree()
        generator = ast.unparse(_function(tree, "multi_waypoint_nav_generator"))

        self.assertNotIn("_last_heading_stable", generator)
        self.assertNotIn("初始航向校验", generator)
        self.assertIn("current_nav_state = NavState.INITIAL_MOVE", generator)

    def test_first_waypoint_arrival_stops_and_counts_fresh_rtk_samples(self):
        _, tree = _source_tree()
        initializer = ast.unparse(_function(tree, "__init__"))
        callback = ast.unparse(_function(tree, "_update_navigation_position"))
        move = ast.unparse(_function(tree, "move_to_first_waypoint"))

        self.assertIn("self.gps_update_sequence = 0", initializer)
        self.assertIn("self.gps_update_sequence += 1", callback)
        self.assertIn("last_arrival_gps_sequence", move)
        self.assertIn("self.publish_stop_speed()", move)
        self.assertIn("yield (0.0, 0.0)", move)
        self.assertIn("initially_at_waypoint", move)
        self.assertIn("停车确认后直接进行航点最终航向校准", move)

    def test_waypoint_attitude_change_restarts_auto_heading_gate(self):
        source, tree = _source_tree()
        callback = ast.unparse(_function(tree, "heading_callback"))
        checker = ast.unparse(_function(tree, "_check_waypoint_attitude_change"))

        self.assertIn("WAYPOINT_ATTITUDE_CHANGE_THRESHOLD = 15.0", source)
        self.assertIn("self._check_waypoint_attitude_change(msg, now)", callback)
        self.assertIn("NavState.WAYPOINT_MOVE", checker)
        self.assertIn("msg.angle_x", checker)
        self.assertIn("msg.angle_y", checker)
        self.assertIn("self.publish_stop_speed()", checker)
        self.assertIn("self._prepare_auto_cleaning_heading_gate", checker)
        self.assertIn("self.multi_waypoint_generator = None", checker)

    def test_waypoint_low_clearance_recovery_is_guarded(self):
        _, tree = _source_tree()
        generator = ast.unparse(_function(tree, "multi_waypoint_nav_generator"))
        helper = ast.unparse(
            _function(tree, "_waypoint_low_clearance_recovery_allowed")
        )

        self.assertIn("_start_waypoint_low_clearance_recovery", generator)
        self.assertIn("WAYPOINT_LOW_CLEARANCE_SPEED_RPM", generator)
        self.assertIn("边界IO触发或断流", generator)
        self.assertIn("WAYPOINT_LOW_CLEARANCE_MAX_DISTANCE_M", helper)
        self.assertIn("segment_allowed_by_payload", helper)
        self.assertIn("waypoint_low_clearance_attempt_waypoint", helper)

    def test_wtrtk_subscription_uses_dedicated_callback_group(self):
        source, _ = _source_tree()
        self.assertIn(
            "self._wtrtk_callback_group = MutuallyExclusiveCallbackGroup()",
            source,
        )
        self.assertIn(
            "callback_group=self._wtrtk_callback_group",
            source,
        )

    def test_hold_resume_skips_full_gate_only_after_stationary_hold(self):
        _, tree = _source_tree()
        callback = ast.unparse(_function(tree, "state_callback"))
        helper = ast.unparse(_function(tree, "_hold_resume_gate_bypass_allowed"))

        self.assertIn("_capture_hold_resume_snapshot", callback)
        self.assertIn("_hold_resume_gate_bypass_allowed", callback)
        self.assertIn("_auto_heading_gate_path_alignment_pending = True", callback)
        self.assertIn("HOLD_RESUME_GATE_MAX_POSITION_M", helper)
        self.assertIn("HOLD_RESUME_GATE_MAX_HEADING_DEG", helper)
        self.assertIn("_position_sample_trusted", helper)
        self.assertIn("last_orientation_status == 4", helper)

    def test_hold_resume_helper_allows_only_small_position_and_heading_change(self):
        source, tree = _source_tree()
        node_class = next(
            item for item in tree.body
            if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
        )
        methods = [
            item for item in node_class.body
            if isinstance(item, ast.FunctionDef) and item.name in {
                "_capture_hold_resume_snapshot",
                "_hold_resume_gate_bypass_allowed",
            }
        ]
        constants = [
            item for item in tree.body
            if isinstance(item, ast.Assign)
            and any(
                isinstance(target, ast.Name)
                and target.id.startswith("HOLD_RESUME_GATE")
                for target in item.targets
            )
        ]
        nav_state = next(
            item for item in tree.body
            if isinstance(item, ast.ClassDef) and item.name == "NavState"
        )
        namespace = {"math": math, "time": time}
        module = ast.fix_missing_locations(
            ast.Module(body=[*constants, nav_state, *methods], type_ignores=[])
        )
        exec(compile(module, str(SOURCE_PATH), "exec"), namespace)

        def make_node():
            node = SimpleNamespace(
                current_gps=(120.0, 30.0),
                imu_yaw=4.0,
                last_state="AUTO_CLEANING",
                last_wtrtk_time=time.monotonic(),
                nav_context={
                    "pause_reason": None,
                    "nav_state": namespace["NavState"].WAYPOINT_MOVE,
                },
                _position_sample_trusted=True,
                rtk_solution_ready=True,
                last_orientation_status=4,
                normalize_angle=lambda value: (value + 180.0) % 360.0 - 180.0,
            )
            for name in (
                "_capture_hold_resume_snapshot",
                "_hold_resume_gate_bypass_allowed",
            ):
                setattr(node, name, MethodType(namespace[name], node))
            return node

        node = make_node()
        node._capture_hold_resume_snapshot()
        node.last_state = "HOLD"
        self.assertTrue(node._hold_resume_gate_bypass_allowed(time.monotonic()))

        node = make_node()
        node._capture_hold_resume_snapshot()
        node.last_state = "HOLD"
        node.current_gps = (120.0, 30.00002)
        self.assertFalse(node._hold_resume_gate_bypass_allowed(time.monotonic()))

        node = make_node()
        node._capture_hold_resume_snapshot()
        node.last_state = "HOLD"
        node.imu_yaw = 34.0
        self.assertFalse(node._hold_resume_gate_bypass_allowed(time.monotonic()))

        node = make_node()
        node._capture_hold_resume_snapshot()
        node.last_state = "HOLD"
        node.last_orientation_status = 5
        self.assertFalse(node._hold_resume_gate_bypass_allowed(time.monotonic()))

    def test_manual_pause_resume_starts_calibration_when_gate_requires_it(self):
        _, tree = _source_tree()
        resume = ast.unparse(_function(tree, "_resume_manual_intervention_pause"))

        self.assertIn("_gate_resume_or_start_calibration", resume)
        self.assertIn("POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON", resume)
        self.assertIn("manual_intervention_seen", resume)
        self.assertIn("target_waypoint", resume)
        self.assertIn("self.waypoints[self.current_waypoint_idx]", resume)
        self.assertNotIn("_boundary_chassis_stopped()", resume)

    def test_waypoint_overshoot_recovery_uses_direct_segment(self):
        _, tree = _source_tree()
        generator = ast.unparse(_function(tree, "multi_waypoint_nav_generator"))

        self.assertIn("waypoint_recovery_overshoot", generator)
        self.assertIn("recovery_path = [current_point, target_point]", generator)
        self.assertLess(
            generator.index("waypoint_recovery_overshoot"),
            generator.index("_service_geofence_recovery_plan"),
        )


if __name__ == "__main__":
    unittest.main()
