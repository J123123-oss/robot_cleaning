# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.

import ast
import json
import math
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


RTK_SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
MOTOR_SOURCE_PATH = (
    Path(__file__).parents[2] / "motor_control" / "motor_control" / "motor_control.py"
)


def _function(tree, name):
    return next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


class NavPauseProtocolContractTest(unittest.TestCase):

    def test_pause_without_reason_is_suppressed_after_context_left_pause(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        publisher = ast.unparse(_function(tree, "publish_nav_state"))

        self.assertIn("unspecified_pause", publisher)
        self.assertIn(
            "self.nav_context.get('nav_state') != NavState.PAUSE",
            publisher,
        )
        self.assertIn("MANUAL_INTERVENTION_PAUSE_REASONS", publisher)
        self.assertIn(
            "unspecified_pause",
            source[source.index("MANUAL_INTERVENTION_PAUSE_REASONS"):],
        )

    def _load_publish_nav_state(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        constants = [
            item for item in tree.body if isinstance(item, ast.Assign)
        ]
        nav_state = next(
            item for item in tree.body
            if isinstance(item, ast.ClassDef) and item.name == "NavState"
        )
        publisher = _function(tree, "publish_nav_state")
        node_class = ast.ClassDef(
            "Navigation", [], [], [publisher], []
        )
        module = ast.Module(
            body=[*constants, nav_state, node_class], type_ignores=[]
        )
        namespace = {"json": json, "String": SimpleNamespace, "math": math}
        exec(
            compile(ast.fix_missing_locations(module), str(RTK_SOURCE_PATH), "exec"),
            namespace,
        )
        node = namespace["Navigation"]()
        node.nav_state_pub = Mock()
        node._nav_state_seq = 7
        node._exit_ultrasonic_suppression = Mock()
        node.get_logger = lambda: Mock()
        return node, namespace["NavState"]

    def test_stale_pause_without_reason_is_not_published(self):
        node, nav_state = self._load_publish_nav_state()
        node.nav_context = {
            "nav_state": nav_state.WAYPOINT_MOVE,
            "pause_reason": None,
        }

        node.publish_nav_state(nav_state.PAUSE)

        node.nav_state_pub.publish.assert_not_called()
        self.assertEqual(node._nav_state_seq, 7)

    def test_pause_without_reason_publishes_unspecified_manual_reason(self):
        node, nav_state = self._load_publish_nav_state()
        node.nav_context = {
            "nav_state": nav_state.PAUSE,
            "pause_reason": None,
        }

        node.publish_nav_state(nav_state.PAUSE)

        payload = json.loads(node.nav_state_pub.publish.call_args.args[0].data)
        self.assertEqual(payload["nav_state"], nav_state.PAUSE)
        self.assertEqual(payload["pause_reason"], "unspecified_pause")
        self.assertFalse(payload["auto_resume"])
        self.assertEqual(
            node.nav_context["pause_reason"], "unspecified_pause"
        )

    def test_rtk_state_contains_structured_pause_metadata_and_sequence(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        publisher = ast.unparse(_function(tree, "publish_nav_state"))

        self.assertIn("json.dumps", publisher)
        self.assertIn("'nav_state'", publisher)
        self.assertIn("'pause_reason'", publisher)
        self.assertIn("'auto_resume'", publisher)
        self.assertIn("'seq'", publisher)
        self.assertIn("MANUAL_INTERVENTION_PAUSE_REASONS", publisher)
        self.assertIn("self._nav_state_seq += 1", publisher)

    def test_nav_context_is_latched_for_late_pause_diagnostics(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        initializer = ast.unparse(_function(tree, "__init__"))
        state_callback = ast.unparse(_function(tree, "state_callback"))

        self.assertIn("DurabilityPolicy.TRANSIENT_LOCAL", initializer)
        self.assertIn("self.publish_nav_context()", state_callback)

    def test_motor_rejects_stale_state_and_keeps_auto_pause_at_zero_speed(self):
        source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        callback = ast.unparse(_function(tree, "rtk_nav_status_callback"))
        timer = ast.unparse(_function(tree, "timer_callback"))

        self.assertIn("json.loads", callback)
        self.assertIn("seq <= self._last_rtk_nav_state_seq", callback)
        self.assertIn("self._rtk_auto_pause = True", callback)
        self.assertIn("self.set_motors_speed(0.0, 0.0)", callback)
        self.assertIn("self.switch_state('h')", callback)
        self.assertIn("if self._rtk_auto_pause", timer)
        self.assertIn("self.nav_status = 'PAUSE'", callback)
        self.assertNotIn("self.nav_status = 'HOLD'", callback)

    def test_motor_reports_rtk_pause_reason_in_state_payload(self):
        motor_source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")
        motor_tree = ast.parse(motor_source)
        publish_state = ast.unparse(_function(motor_tree, "publish_state"))

        self.assertIn("'rtk_pause_reason'", publish_state)
        self.assertIn("self.rtk_pause_reason", publish_state)

    def test_chassis_manual_state_does_not_report_active_navigation(self):
        motor_source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")
        motor_tree = ast.parse(motor_source)
        callback = ast.unparse(_function(motor_tree, "rtk_nav_status_callback"))
        publish_state = ast.unparse(_function(motor_tree, "publish_state"))

        self.assertIn("current_status != 'AUTO_CLEANING'", callback)
        self.assertIn("忽略导航航段状态", callback)
        self.assertIn("chassis_", publish_state)
        self.assertIn("nav_status = 'PAUSE'", publish_state)

    def test_heading_gate_timeout_is_latched_manual_hold_with_error_64(self):
        rtk_source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        motor_source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")
        rtk_tree = ast.parse(rtk_source)
        publisher = ast.unparse(_function(rtk_tree, "publish_nav_state"))
        timer = ast.unparse(_function(rtk_tree, "rtk_timer_callback"))

        self.assertIn("ERROR_HEADING_STABILITY_TIMEOUT = 64", rtk_source)
        self.assertIn("set_rtk_error_bits(ERROR_HEADING_STABILITY_TIMEOUT)", timer)
        self.assertIn("auto_heading_gate_timeout", timer)
        self.assertIn("publish_stop_speed()", timer)
        self.assertIn("pause_reason != 'auto_heading_gate_timeout'", publisher)
        self.assertIn("ERROR_HEADING_STABILITY_TIMEOUT = 64", motor_source)
        self.assertIn("ERROR_HEADING_STABILITY_TIMEOUT", motor_source)

    def test_only_force_bearing_hold_auto_acknowledges_recovery(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        state_callback = ast.unparse(_function(tree, "state_callback"))
        mode_callback = ast.unparse(_function(tree, "mode_callback"))
        acknowledge = ast.unparse(_function(tree, "manual_intervention_ack_callback"))

        self.assertIn("force_bearing_limit_cycle", state_callback)
        self.assertNotIn("manual_intervention_seen", mode_callback)
        self.assertIn("self.geofence_latched", acknowledge)

    def test_rtk_and_motor_share_calibration_error_bit_128(self):
        rtk_source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        motor_source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")

        self.assertIn("ERROR_RTK_TIMEOUT = 8  # RTK断流/零角度超过10s", rtk_source)
        self.assertIn("ERROR_RTK_TIMEOUT = 8  # RTK断流/零角度超过10s", motor_source)
        self.assertIn("ERROR_CALIB_TIMEOUT = 128", rtk_source)
        self.assertIn("ERROR_CALIB_TIMEOUT = 128", motor_source)

    def test_bridge_turn_blocked_pause_reports_calibration_error_128(self):
        """桥架投影回线选不出方向同属人工介入暂停，必须带故障码 128。"""
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        pause = ast.unparse(
            _function(tree, "_pause_waypoint_recovery_turn_blocked")
        )
        resume = ast.unparse(_function(tree, "_prepare_waypoint_move_resume"))

        self.assertIn("waypoint_recovery_bridge_turn_blocked", pause)
        self.assertIn("set_rtk_error_bits(ERROR_CALIB_TIMEOUT)", pause)
        self.assertIn("clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)", resume)

    def test_tilt_fault_is_not_published_as_an_rtk_error(self):
        rtk_source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        motor_source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")

        self.assertNotIn("ERROR_TILT_FAULT", rtk_source)
        self.assertNotIn("ERROR_TILT_FAULT", motor_source)

    def test_skip_to_area_rejoins_from_current_position(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        skip = ast.unparse(_function(tree, "_apply_skip_to_area"))

        self.assertIn("current_rejoin_origin", skip)
        self.assertIn("self.current_gps", skip)
        self.assertIn("self.stanley_path_direction = None", skip)
        self.assertIn("self.last_waypoint_cache = (", skip)

    def test_skip_to_area_clears_terminal_pause_and_bridge_direction(self):
        """跳转后必须能真正启动：清回线终态，且不沿用旧的桥架倒车方向。"""
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        skip = ast.unparse(_function(tree, "_apply_skip_to_area"))

        self.assertIn("post_calib_recovery_terminal", skip)
        self.assertIn("POST_CALIB_RECOVERY_PHASE_IDLE", skip)
        self.assertIn("post_calib_brush_hold_off", skip)
        self.assertIn("bridge_entry_direction", skip)
        self.assertIn("pause_reason", skip)
        self.assertIn("manual_intervention_seen", skip)

    def test_skip_to_area_checks_and_preserves_geofence_rejoin(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        skip = ast.unparse(_function(tree, "_apply_skip_to_area"))
        generator = ast.unparse(_function(tree, "multi_waypoint_nav_generator"))

        self.assertIn("skip_rejoin_pending", skip)
        self.assertIn("segment_allowed_by_payload", skip)
        self.assertIn("区域跳转接入拒绝", skip)
        self.assertIn("skip_rejoin_pending", generator)
        self.assertGreaterEqual(generator.count("not skip_rejoin_active"), 3)

    def test_skip_to_area_requires_hold_at_both_entry_points(self):
        motor_source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")
        rtk_source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        motor_tree = ast.parse(motor_source)
        rtk_tree = ast.parse(rtk_source)
        motor_skip = ast.unparse(_function(motor_tree, "handle_skip_to_area"))
        rtk_skip = ast.unparse(_function(rtk_tree, "skip_to_area_callback"))

        self.assertIn("self.current_status != 'HOLD'", motor_skip)
        self.assertIn("self.skip_area_pub.publish(area_msg)", motor_skip)
        self.assertIn("self.last_state != 'HOLD'", rtk_skip)
        self.assertLess(
            rtk_skip.index("self.last_state != 'HOLD'"),
            rtk_skip.index("self._apply_skip_to_area")
        )

    def test_skip_to_area_resolves_generated_middle_labels(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        resolver = _function(tree, "_resolve_skip_area_match")
        namespace = {}
        exec(compile(ast.Module(body=[resolver], type_ignores=[]), str(RTK_SOURCE_PATH), "exec"), namespace)
        resolve = namespace["_resolve_skip_area_match"]

        self.assertEqual(
            resolve("16-96-142-98_start_mid", ["bridge-2-16-128-129-end", "16-96-142-98_start_mid"]),
            (1, "16-96-142-98_start_mid", "精确"),
        )
        self.assertEqual(
            resolve("16-96-142-98_start_mid", ["16-96-142-98_start"]),
            (0, "16-96-142-98_start", "包含"),
        )
        self.assertIsNone(resolve("missing", ["bridge-1-2"]))

    def test_skip_to_area_can_search_later_route_files(self):
        source = RTK_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        callback = ast.unparse(_function(tree, "skip_to_area_callback"))
        route_finder = ast.unparse(_function(tree, "_find_skip_area_route"))

        self.assertIn("self._find_skip_area_route(target_area)", callback)
        self.assertIn("self.load_waypoints_from_file(route_path)", callback)
        self.assertIn("pattern = re.compile", route_finder)
        self.assertIn("_resolve_skip_area_match", route_finder)

    def test_unloading_completion_enters_auto_through_state_gate(self):
        source = MOTOR_SOURCE_PATH.read_text(encoding="utf-8")
        tree = ast.parse(source)
        unloading = ast.unparse(_function(tree, "handle_unloading_step"))
        self.assertIn("self.switch_state('r')", unloading)
        self.assertNotIn("self.current_status = 'AUTO_CLEANING'", unloading)


if __name__ == "__main__":
    unittest.main()
