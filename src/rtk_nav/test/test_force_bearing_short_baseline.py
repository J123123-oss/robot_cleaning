"""force_bearing 原地对准的短基线保护。

2026-12-10 14:35 现场（010-Silo-Slope，航点 3）：车距航点仅 0.4m，代码用
"当前位置→航点"的方位做原地对准，得到 -125.2° / -104.0° / -78.1° 连续三个
互相矛盾的目标，连续原地转 4 次后触发 force_bearing_limit_cycle → HOLD。
0.4m 基线上 0.1m 横向偏差就是 14°，方位由噪声主导。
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

METHOD_NAMES = {"_target_bearing_for_alignment"}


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


def _make_node(distance_bearing=123.4, waypoint_heading=188.0,
               segment_direction=-172.0, target=(111.471125, 35.682827, 4.8)):
    namespace = _load()
    node = SimpleNamespace(
        stanley_path_direction=segment_direction,
        nav_context={"target_waypoint": target},
        calculate_bearing=Mock(return_value=distance_bearing),
        get_path_heading=Mock(return_value=waypoint_heading),
    )
    node._target_bearing_for_alignment = (
        namespace["_target_bearing_for_alignment"].__get__(node)
    )
    node.namespace = namespace
    return node


def test_min_base_constant_present():
    node = _make_node()
    assert node.namespace["FORCE_BEARING_MIN_BASE_M"] == pytest.approx(0.70)


def test_far_target_uses_point_bearing():
    node = _make_node()
    assert node._target_bearing_for_alignment(1.0, 2.0, 3.0, 4.0, distance=1.5) == 123.4
    node.calculate_bearing.assert_called_once()


def test_near_target_uses_segment_direction():
    """现场工况：0.4m 处应直接用航段方向 -172°，而不是 -125/-104/-78。"""
    node = _make_node()
    assert node._target_bearing_for_alignment(1.0, 2.0, 3.0, 4.0, distance=0.40) == -172.0
    node.calculate_bearing.assert_not_called()


def test_explicit_segment_direction_wins():
    node = _make_node()
    assert node._target_bearing_for_alignment(
        1.0, 2.0, 3.0, 4.0, distance=0.4, segment_direction=95.0
    ) == 95.0


def test_near_target_falls_back_to_waypoint_heading():
    node = _make_node(segment_direction=None)
    assert node._target_bearing_for_alignment(1.0, 2.0, 3.0, 4.0, distance=0.4) == 188.0
    node.get_path_heading.assert_called_once()


def test_near_target_without_any_direction_falls_back_to_bearing():
    node = _make_node(segment_direction=None, target=None)
    node.nav_context["target_waypoint"] = None
    assert node._target_bearing_for_alignment(1.0, 2.0, 3.0, 4.0, distance=0.4) == 123.4


def test_missing_distance_uses_point_bearing():
    node = _make_node()
    assert node._target_bearing_for_alignment(1.0, 2.0, 3.0, 4.0, distance=None) == 123.4


def test_all_alignment_sites_use_the_guard():
    source = SOURCE.read_text(encoding="utf-8")
    assert source.count("self._target_bearing_for_alignment(") == 2  # 坡度恢复保持对准目标点
