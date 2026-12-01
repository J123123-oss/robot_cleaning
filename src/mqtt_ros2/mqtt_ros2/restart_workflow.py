"""Helpers for the fixed MQTT restart workflow."""

import json
import shlex


def is_restart_command(command_str):
    """Return whether the payload is exactly the supported restart request."""
    try:
        payload = json.loads(command_str)
    except (TypeError, json.JSONDecodeError):
        return False

    return payload == {"command": "RESTART"}


def build_restart_command(workspace_path, service_name):
    """Build the fixed rebuild, environment refresh, and service restart argv."""
    workspace = shlex.quote(str(workspace_path))
    service = shlex.quote(str(service_name))
    script = "\n".join(
        [
            "set -e",
            f"cd -- {workspace}",
            "colcon build",
            "source install/setup.bash",
            f"exec sudo systemctl restart {service}",
        ]
    )
    return ["bash", "-lc", script]
