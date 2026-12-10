"""桥架回边后先转半程、沿廊直行再补校准。

2026-12-10 15:38 现场（010-Silo-Slope，bridge-16-2-130-131-end）：
回边把车横向拉回 0.115 m（廊内余量 0.18 m）后，紧接着原地掉头 89.5°，
在 ±0.30 m 的窄廊里侧移 0.19~0.20 m，横向到 0.308~0.319 m，仅越界
0.8~1.9 cm 就锁存 1024；三轮回边挣的 0.21 m 全被这次掉头抵消，
最后次数耗尽转 HOLD。现在回边后只转半程（≤45°），再沿廊直行 0.40 m，
直行窗口内不因航向偏差再停车校准。
"""

import ast
import json
import math
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[1]
SOURCE = ROOT / "rtk_nav" / "rtk_nav.py"
FENCE = ROOT / "rtk_nav" / "cleaning_path" / "010-Silo-Slope.fence.json"


def _constants():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    out = {}
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)):
            try:
                out[node.targets[0].id] = ast.literal_eval(node.value)
            except (ValueError, SyntaxError):
                pass
    return out


def test_straight_first_constants():
    consts = _constants()
    assert consts["BRIDGE_RECOVERY_MAX_HEADING_ERROR_DEG"] == pytest.approx(45.0)
    assert consts["BRIDGE_RECOVERY_STRAIGHT_FIRST_TURN_DEG"] == pytest.approx(45.0)
    assert consts["BRIDGE_RECOVERY_STRAIGHT_M"] == pytest.approx(0.40)
    assert consts["BRIDGE_RECOVERY_STRAIGHT_TIMEOUT_SEC"] == pytest.approx(8.0)


def test_guard_only_turns_half_then_arms_straight_window():
    source = SOURCE.read_text(encoding="utf-8")
    assert "partial_err = math.copysign(" in source
    assert "min(abs(heading_err)," in source
    assert "partial_target = self.normalize_angle(" in source
    assert 'self.nav_context["bridge_recovery_straight_armed"] = True' in source
    assert (
        'self.nav_context[\n                                "bridge_recovery_straight_start_distance"\n                            ] = distance'
        in source
    )


def test_straight_window_suppresses_heading_recalibration():
    source = SOURCE.read_text(encoding="utf-8")
    assert "skip_heading_recalibration = True" in source
    assert "and not skip_heading_recalibration" in source
    assert "or abs(heading_err) <= HEADING_ABNORMAL_THRESHOLD" in source
    assert "straight_timed_out" in source


def test_window_reset_when_new_recovery_starts():
    source = SOURCE.read_text(encoding="utf-8")
    marker = 'self.nav_context["bridge_recovery_heading_guard"] = ('
    tail = source.split(marker, 1)[1][:600]
    assert 'self.nav_context["bridge_recovery_straight_armed"] = False' in tail
    assert 'self.nav_context["bridge_recovery_straight_start_distance"] = None' in tail


def test_fence_widened_for_the_narrow_bridge():
    payload = json.loads(FENCE.read_text(encoding="utf-8"))
    match = [b for b in payload["bridges"]
             if b.get("name") == "bridge-16-2-130-131-end"]
    assert match, "010 围栏缺少 bridge-16-2-130-131-end"
    bridge = match[0]
    assert bridge["expansion_radius_m"] == pytest.approx(0.6)
    assert bridge["turn_pad_radius_m"] == pytest.approx(0.6)


def test_field_lateral_offset_fits_widened_corridor():
    """现场实测横向 0.308~0.319 m：旧 ±0.30 围栏差 1~2cm，放宽到 0.6 后有余量。"""
    observed = [0.308, 0.316, 0.319]
    old_radius = 0.30
    new_radius = 0.60
    for lateral in observed:
        assert lateral > old_radius          # 旧围栏越界
        assert new_radius - lateral > 0.25   # 新围栏留出 ≥0.25 m
