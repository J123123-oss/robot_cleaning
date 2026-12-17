"""倒车 Stanley 横向误差方向回归测试。"""

import ast
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Tuple

import pytest


SOURCE_PATH = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"


def _load_stanley():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        node
        for node in tree.body
        if isinstance(node, ast.ClassDef)
        and node.name == "RTKNavControlNode"
    )
    method_names = {
        "normalize_angle",
        "get_adaptive_stanley_k",
        "stanley_steering_control",
        "map_stanley_wheel_speeds",
    }
    navigation_class = ast.ClassDef(
        name="Navigation",
        bases=[],
        keywords=[],
        decorator_list=[],
        body=[
            node
            for node in node_class.body
            if isinstance(node, ast.FunctionDef)
            and node.name in method_names
        ],
    )
    body = [
        node
        for node in tree.body
        if isinstance(node, (ast.Assign, ast.AnnAssign))
    ]
    body += [node for node in tree.body if isinstance(node, ast.FunctionDef)
             and node.name in {"combine_rtk_correction", "map_stanley_wheel_speeds"}]
    body.append(navigation_class)
    namespace = {
        "math": math,
        "time": SimpleNamespace(monotonic=lambda: 10.0),
        "Tuple": Tuple,
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace["Navigation"]


def _make_node():
    node = _load_stanley()()
    node.calculate_lateral_error = lambda *_: 0.4
    node.stanley_k_near_target = 0.42
    node.stanley_k_path = 0.45
    node.rtk_max_correction = 10.0
    node.rtk_correction_ratio = 1.0
    node._last_stanley_log_time = 11.0
    node._last_nav_heartbeat_log_time = 11.0
    node.get_logger = lambda: SimpleNamespace(
        debug=lambda *_: None,
        warn=lambda *_: None,
        info=lambda *_: None,
    )
    return node


def test_reverse_final_wheel_mapping_negates_pre_mapping_command():
    """倒车输出必须整体取反，不能只交换左右轮而保留纠偏项符号。"""
    node = _make_node()
    raw = node.stanley_steering_control(
        (0, 0), 0.0, (0, 0), (1, 0), 0.0, 52.0, 7.0,
        drive_direction="BACKWARD",
    )

    mapped = node.map_stanley_wheel_speeds(*raw, "BACKWARD")

    assert mapped == pytest.approx(tuple(-value for value in raw))


def test_reverse_stanley_reverses_lateral_correction_sign():
    node = _make_node()

    forward = node.stanley_steering_control(
        (0, 0), 0.0, (0, 0), (1, 0), 0.0, 52.0, 7.0,
        drive_direction="FORWARD",
    )
    backward = node.stanley_steering_control(
        (0, 0), 0.0, (0, 0), (1, 0), 0.0, 52.0, 7.0,
        drive_direction="BACKWARD",
    )

    forward_correction = sum(forward) / 2.0
    backward_correction = sum(backward) / 2.0
    assert backward_correction == pytest.approx(-forward_correction, abs=0.001)


def test_reverse_stanley_reverses_heading_correction_sign():
    """倒车时航向项也必须随运动方向取反，不能只翻横向项。

    轮速在 map_stanley_wheel_speeds 里整体取反，偏航响应随之反向；
    航向项若保持前进的符号，倒车闭环会变成正反馈，偏差被放大到
    15° 门限后反复重新对正（现场 009-3Bay-N 航点 97）。
    """
    node = _make_node()
    node.calculate_lateral_error = lambda *_: 0.0

    forward = node.stanley_steering_control(
        (0, 0), 0.0, (0, 0), (1, 0), 10.0, 52.0, 7.0,
        drive_direction="FORWARD",
    )
    backward = node.stanley_steering_control(
        (0, 0), 0.0, (0, 0), (1, 0), 10.0, 52.0, 7.0,
        drive_direction="BACKWARD",
    )

    forward_correction = sum(forward) / 2.0
    backward_correction = sum(backward) / 2.0
    assert forward_correction != pytest.approx(0.0, abs=0.001)
    assert backward_correction == pytest.approx(-forward_correction, abs=0.001)
