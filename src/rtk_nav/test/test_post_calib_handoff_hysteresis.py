"""交接放行后的重触发滞回：断开"回线→交接→立刻回线"自激。

2026-12-10 10:19 现场（008-3Bay-M 航点 22→23）：交接门限
POST_CALIB_RELEASE_LATERAL_M=0.50 高于区域触发阈值 0.30，交接时的残差
-0.327m 仍落在触发带内，下一拍必然重新触发回线，形成启停循环。
"""

import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).parents[1]
SOURCE = ROOT / "rtk_nav" / "rtk_nav.py"

METHOD_NAMES = {"_post_calib_retrigger_allowed"}


def _load():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    consts = {}
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)):
            try:
                consts[node.targets[0].id] = ast.literal_eval(node.value)
            except (ValueError, SyntaxError):
                pass
    node_class = next(
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == "RTKNavControlNode"
    )
    methods = [
        item for item in node_class.body
        if isinstance(item, ast.FunctionDef) and item.name in METHOD_NAMES
    ]
    module = ast.Module(body=methods, type_ignores=[])
    ast.fix_missing_locations(module)
    namespace = dict(consts)
    namespace.update({"math": math, "time": time})
    exec(compile(module, str(SOURCE), "exec"), namespace)
    return namespace


def _make_node(handoff_idx=None, handoff_abs=None, waypoint_idx=23):
    namespace = _load()
    node = SimpleNamespace(
        current_waypoint_idx=waypoint_idx,
        nav_context={
            "post_calib_handoff_waypoint_idx": handoff_idx,
            "post_calib_handoff_lateral_abs": handoff_abs,
        },
        get_logger=Mock(return_value=Mock()),
    )
    node._post_calib_retrigger_allowed = namespace["_post_calib_retrigger_allowed"].__get__(node)
    return node, namespace


def test_margin_constant_present():
    _, namespace = _make_node()
    assert namespace["POST_CALIB_RECOVERY_RETRIGGER_MARGIN_M"] == pytest.approx(0.05)


def test_allowed_without_handoff_record():
    node, _ = _make_node()
    assert node._post_calib_retrigger_allowed(-0.40) is True


def test_suppressed_at_same_error_as_handoff():
    """现场工况：交接 -0.327m，下一拍 -0.330m 不得再次触发。"""
    node, _ = _make_node(handoff_idx=23, handoff_abs=0.327)
    assert node._post_calib_retrigger_allowed(-0.330) is False


def test_suppressed_within_margin():
    node, _ = _make_node(handoff_idx=23, handoff_abs=0.327)
    assert node._post_calib_retrigger_allowed(-0.377) is False


def test_allowed_when_error_worsens_past_margin():
    node, _ = _make_node(handoff_idx=23, handoff_abs=0.327)
    assert node._post_calib_retrigger_allowed(-0.38) is True


def test_allowed_after_waypoint_change():
    node, _ = _make_node(handoff_idx=22, handoff_abs=0.327, waypoint_idx=23)
    assert node._post_calib_retrigger_allowed(-0.330) is True


def test_allowed_when_error_unavailable():
    node, _ = _make_node(handoff_idx=23, handoff_abs=0.327)
    assert node._post_calib_retrigger_allowed(None) is True
    assert node._post_calib_retrigger_allowed(float("nan")) is True


def test_allowed_when_handoff_error_missing():
    node, _ = _make_node(handoff_idx=23, handoff_abs=None)
    assert node._post_calib_retrigger_allowed(-0.330) is True


def test_trigger_branch_uses_hysteresis():
    """触发分支必须接入滞回判定，否则上述规则不会被调用。"""
    source = SOURCE.read_text(encoding="utf-8")
    assert "and self._post_calib_retrigger_allowed(lateral_error)" in source


def test_handoff_records_error_and_waypoint():
    source = SOURCE.read_text(encoding="utf-8")
    assert 'self.nav_context["post_calib_handoff_waypoint_idx"] = int(' in source
    assert 'self.nav_context["post_calib_handoff_lateral_abs"] = abs(' in source
