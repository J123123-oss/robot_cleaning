"""RTK 断流自愈：主服务长时间收不到有效数据时调用 /wtrtk/restart。

2026-12-10 14:51 现场：RTK 模块改发非标准 GGA（缺纬度半球、多两个字段），
驱动只能丢帧，/wtrtk_data 停发 282s；motor_start.sh 启动前不跑 --prepare-4ga，
重启服务也救不回来，只能人工调 /wtrtk/restart。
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

METHOD_NAMES = {"_service_wtrtk_data_restart"}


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


def _make_node(timeout=60.0):
    namespace = _load()
    logger = Mock()
    node = SimpleNamespace(
        wtrtk_data_restart_timeout_sec=timeout,
        _wtrtk_restart_in_progress=False,
        _wtrtk_data_restart_attempts=0,
        _wtrtk_data_restart_last_time=None,
        _wtrtk_data_restart_exhausted_logged=False,
        _request_wtrtk_restart=Mock(),
        get_logger=Mock(return_value=logger),
    )
    node._service_wtrtk_data_restart = (
        namespace["_service_wtrtk_data_restart"].__get__(node)
    )
    node.ns = namespace
    node.logger = logger
    return node


def test_constants_present():
    node = _make_node()
    assert node.ns["WTRTK_DATA_RESTART_MAX_ATTEMPTS"] == 3
    assert node.ns["WTRTK_DATA_RESTART_COOLDOWN_SEC"] == pytest.approx(90.0)


def test_disabled_when_timeout_non_positive():
    node = _make_node(timeout=0.0)
    node._service_wtrtk_data_restart(1000.0, 500.0)
    node._request_wtrtk_restart.assert_not_called()


def test_below_threshold_does_nothing():
    node = _make_node()
    node._service_wtrtk_data_restart(1000.0, 59.9)
    node._request_wtrtk_restart.assert_not_called()


def test_triggers_once_at_threshold():
    node = _make_node()
    node._service_wtrtk_data_restart(1000.0, 60.0)
    node._request_wtrtk_restart.assert_called_once()
    assert node._wtrtk_data_restart_attempts == 1
    assert node._wtrtk_data_restart_last_time == 1000.0


def test_cooldown_blocks_second_attempt():
    node = _make_node()
    node._service_wtrtk_data_restart(1000.0, 60.0)
    node._service_wtrtk_data_restart(1089.0, 149.0)
    node._request_wtrtk_restart.assert_called_once()


def test_second_attempt_after_cooldown():
    node = _make_node()
    node._service_wtrtk_data_restart(1000.0, 60.0)
    node._service_wtrtk_data_restart(1091.0, 151.0)
    assert node._request_wtrtk_restart.call_count == 2
    assert node._wtrtk_data_restart_attempts == 2


def test_attempt_cap_logs_once():
    node = _make_node()
    now = 1000.0
    for _ in range(3):
        node._service_wtrtk_data_restart(now, 60.0)
        now += 91.0
    assert node._request_wtrtk_restart.call_count == 3
    node._service_wtrtk_data_restart(now, 400.0)
    node._service_wtrtk_data_restart(now + 200.0, 600.0)
    assert node._request_wtrtk_restart.call_count == 3
    assert node._wtrtk_data_restart_exhausted_logged is True
    assert node.logger.error.call_count == 1


def test_in_progress_restart_blocks_new_request():
    node = _make_node()
    node._wtrtk_restart_in_progress = True
    node._service_wtrtk_data_restart(1000.0, 300.0)
    node._request_wtrtk_restart.assert_not_called()


def test_nan_silence_is_ignored():
    node = _make_node()
    node._service_wtrtk_data_restart(1000.0, float("nan"))
    node._request_wtrtk_restart.assert_not_called()


def test_hooked_into_timeout_branch_and_reset_on_recovery():
    source = SOURCE.read_text(encoding="utf-8")
    assert "self._service_wtrtk_data_restart(now, timeout_elapsed)" in source
    assert "self._wtrtk_data_restart_attempts = 0" in source
    assert "wtrtk_data_restart_timeout_sec" in source
