"""Tests for total battery current protection."""

import ast
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))

from motor_control.stall_protection import CurrentStallMonitor, TotalCurrentMonitor


SOURCE = Path(__file__).parents[1] / "motor_control" / "motor_control.py"


def test_current_protection_uses_battery_total_current_only():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    function = next(
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef)
        and node.name == "_check_current_protection"
    )
    called_methods = {
        node.func.attr
        for node in ast.walk(function)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
    }

    assert "_check_total_current_protection" in called_methods
    assert "_check_brush_current_protection" not in called_methods


def test_total_current_requires_five_seconds_above_eight_ampere():
    monitor = TotalCurrentMonitor(threshold=8.0, duration=5.0)

    assert monitor.update(8.0, enabled=True, now=0.0) is False
    assert monitor.update(8.1, enabled=True, now=1.0) is False
    assert monitor.update(8.5, enabled=True, now=5.9) is False
    assert monitor.update(8.5, enabled=True, now=6.0) is True


def test_current_below_threshold_clears_pending_alarm():
    monitor = TotalCurrentMonitor(threshold=4.0, duration=5.0)

    assert monitor.update(4.1, enabled=True, now=0.0) is False
    assert monitor.update(3.9, enabled=True, now=4.0) is False
    assert monitor.update(4.1, enabled=True, now=5.0) is False


def test_disabled_monitor_does_not_alarm_or_accumulate_time():
    monitor = TotalCurrentMonitor(threshold=4.0, duration=5.0)

    assert monitor.update(5.0, enabled=False, now=0.0) is False
    assert monitor.update(5.0, enabled=True, now=5.0) is False


def test_stale_brush_current_sample_resets_pending_interval():
    monitor = CurrentStallMonitor(threshold=4.0, duration=5.0)

    assert monitor.update(5.0, enabled=True, now=0.0) is False
    assert monitor.update(
        5.0, enabled=True, now=4.0, sample_fresh=False
    ) is False
    assert monitor.update(5.0, enabled=True, now=5.0) is False
    assert monitor.update(5.0, enabled=True, now=10.0) is True


def test_invalid_current_sample_does_not_trigger_protection():
    monitor = CurrentStallMonitor(threshold=4.0, duration=0.0)

    assert monitor.update(float("nan"), enabled=True, now=0.0) is False
    assert monitor.update(float("inf"), enabled=True, now=1.0) is False
    assert monitor.update(-5.0, enabled=True, now=2.0) is True
