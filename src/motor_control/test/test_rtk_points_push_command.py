import ast
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


SOURCE = Path(__file__).parents[1] / "motor_control" / "motor_control.py"
SCRIPT = Path(__file__).parents[3] / "tools" / "commit_rtk_points.sh"


def _load_method(name):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    method = next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    namespace = {"json": json, "String": SimpleNamespace}
    exec(
        compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), "exec"),
        namespace,
    )
    return namespace[name]


def _make_controller():
    logger = Mock()
    node = SimpleNamespace(
        current_control_mode="NORMAL",
        web_control_active=False,
        get_logger=Mock(return_value=logger),
        publish_state=Mock(),
        _request_rtk_points_push=Mock(),
    )
    node.status_callback = _load_method("status_callback").__get__(node)
    return node, logger


def test_push_command_starts_rtk_points_push():
    node, _ = _make_controller()

    node.status_callback(SimpleNamespace(data=json.dumps({"command": "push"})))

    node._request_rtk_points_push.assert_called_once_with()


def test_push_command_is_case_insensitive():
    node, _ = _make_controller()

    node.status_callback(SimpleNamespace(data=json.dumps({"command": "PUSH"})))

    node._request_rtk_points_push.assert_called_once_with()


def test_duplicate_push_request_is_ignored():
    method = _load_method("_request_rtk_points_push")
    logger = Mock()
    node = SimpleNamespace(
        _rtk_points_push_running=True,
        get_logger=Mock(return_value=logger),
    )

    method(node)

    logger.warn.assert_called_once()


def test_commit_script_only_adds_rtk_points_file():
    source = SCRIPT.read_text(encoding="utf-8")

    assert 'POINTS_FILE="src/rtk_nav/rtk_nav/config/rtk_points.md"' in source
    assert 'git add "$POINTS_FILE"' in source
    assert 'git push origin "$BRANCH"' in source


def test_commit_script_switches_to_github_and_restores_origin():
    source = SCRIPT.read_text(encoding="utf-8")

    assert 'GITHUB_URL=' in source
    assert 'git remote set-url origin "$GITHUB_URL"' in source
    assert 'git remote set-url origin "$ORIGIN_URL"' in source
    assert 'trap restore_origin EXIT' in source
