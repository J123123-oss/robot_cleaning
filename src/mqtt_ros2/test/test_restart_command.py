"""Tests for the fixed MQTT restart workflow."""

import sys
import importlib
import types
from threading import Lock
from unittest.mock import Mock
from pathlib import Path


PACKAGE_ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from mqtt_ros2.restart_workflow import (  # noqa: E402
    build_restart_command,
    is_restart_command,
)


def _load_bridge_module():
    fake_mqtt = types.ModuleType("paho.mqtt.client")
    fake_mqtt.CallbackAPIVersion = types.SimpleNamespace(VERSION2=2)
    fake_mqtt.Client = object
    fake_mqtt.MQTT_ERR_SUCCESS = 0
    fake_mqtt.connack_string = lambda value: str(value)
    fake_mqtt.error_string = lambda value: str(value)

    fake_paho_mqtt = types.ModuleType("paho.mqtt")
    fake_paho_mqtt.client = fake_mqtt
    fake_paho = types.ModuleType("paho")
    fake_paho.mqtt = fake_paho_mqtt

    fake_rclpy_node = types.ModuleType("rclpy.node")
    fake_rclpy_node.Node = object
    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.node = fake_rclpy_node

    fake_std_msgs_msg = types.ModuleType("std_msgs.msg")
    fake_std_msgs_msg.String = type("String", (), {})
    fake_std_msgs = types.ModuleType("std_msgs")
    fake_std_msgs.msg = fake_std_msgs_msg

    sys.modules.update(
        {
            "paho": fake_paho,
            "paho.mqtt": fake_paho_mqtt,
            "paho.mqtt.client": fake_mqtt,
            "rclpy": fake_rclpy,
            "rclpy.node": fake_rclpy_node,
            "std_msgs": fake_std_msgs,
            "std_msgs.msg": fake_std_msgs_msg,
        }
    )
    sys.modules.pop("mqtt_ros2.mqtt_ros2_bridge", None)
    return importlib.import_module("mqtt_ros2.mqtt_ros2_bridge")


def test_restart_command_requires_the_exact_json_command():
    assert is_restart_command('{"command":"RESTART"}')
    assert is_restart_command(' { "command": "RESTART" } ')
    assert not is_restart_command("RESTART")
    assert not is_restart_command('{"command":"restart"}')
    assert not is_restart_command('{"command":"RESTART","extra":"value"}')
    assert not is_restart_command('{"command":"RESTART","workspace":"/tmp"}')


def test_restart_command_builds_the_fixed_rebuild_and_service_restart_flow():
    command = build_restart_command(
        "/home/forlinx/robot_cleaning",
        "motor_start.service",
    )

    assert command[:2] == ["bash", "-lc"]
    assert command[2] == (
        "set -e\n"
        "cd -- /home/forlinx/robot_cleaning\n"
        "colcon build\n"
        "source install/setup.bash\n"
        "exec sudo systemctl restart motor_start.service"
    )


def test_restart_command_quotes_shell_arguments():
    command = build_restart_command(
        "/home/forlinx/robot cleaning",
        "motor start.service",
    )

    assert "cd -- '/home/forlinx/robot cleaning'" in command[2]
    assert "exec sudo systemctl restart 'motor start.service'" in command[2]


def test_command_topic_intercepts_restart_before_publishing_to_ros():
    bridge_module = _load_bridge_module()
    bridge = object.__new__(bridge_module.MQTTRos2Bridge)
    bridge.topic_cmd = "robot/cmd"
    bridge.topic_command = "robot/command"
    bridge.ros_cmd_pub = Mock()
    bridge.handle_restart_command = Mock()
    bridge.get_logger = Mock(return_value=Mock())

    message = types.SimpleNamespace(
        topic="robot/cmd",
        qos=1,
        payload=b'{"command":"RESTART"}',
    )
    bridge.on_message(None, None, message)

    bridge.handle_restart_command.assert_called_once_with(
        '{"command":"RESTART"}'
    )
    bridge.ros_cmd_pub.publish.assert_not_called()


def test_restart_handler_ignores_a_duplicate_request():
    bridge_module = _load_bridge_module()
    bridge = object.__new__(bridge_module.MQTTRos2Bridge)
    bridge.restart_lock = Lock()
    bridge.restart_in_progress = True
    bridge.publish_command_result = Mock()

    bridge.handle_restart_command('{"command":"RESTART"}')

    response = bridge.publish_command_result.call_args.args[0]
    assert response["status"] == "ignored"
    assert response["success"] is False


def test_restart_worker_uses_the_fixed_command_without_shell_execution(monkeypatch):
    bridge_module = _load_bridge_module()
    process = Mock(returncode=0)
    process.communicate.return_value = ("build output", "")
    popen = Mock(return_value=process)
    monkeypatch.setattr(bridge_module.subprocess, "Popen", popen)

    bridge = object.__new__(bridge_module.MQTTRos2Bridge)
    bridge.restart_workspace = "/home/forlinx/robot_cleaning"
    bridge.restart_service = "motor_start.service"
    bridge.restart_lock = Lock()
    bridge.restart_in_progress = True
    bridge.publish_command_result = Mock()
    bridge.get_logger = Mock(return_value=Mock())

    bridge.run_restart_command('{"command":"RESTART"}')

    assert popen.call_args.args[0] == [
        "bash",
        "-lc",
        (
            "set -e\n"
            "cd -- /home/forlinx/robot_cleaning\n"
            "colcon build\n"
            "source install/setup.bash\n"
            "exec sudo systemctl restart motor_start.service"
        ),
    ]
    assert "shell" not in popen.call_args.kwargs
    process.communicate.assert_called_once_with(timeout=900)
    assert bridge.restart_in_progress is False
