"""路线 ID 话题必须使用 TRANSIENT_LOCAL，晚启动节点也能收到最后一条。"""

import ast
from pathlib import Path

RTK_SOURCE = Path(__file__).parents[1] / "rtk_nav" / "rtk_nav.py"
MOTOR_SOURCE = (
    Path(__file__).parents[2] / "motor_control" / "motor_control" / "motor_control.py"
)


def _qos_keywords(source):
    tree = ast.parse(source)
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Assign)
            and len(node.targets) == 1
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id == "route_id_qos"
        ):
            return {
                keyword.arg: ast.unparse(keyword.value)
                for keyword in node.value.keywords
            }
    raise AssertionError("route_id_qos assignment not found")


def test_current_route_id_uses_transient_local_on_both_ends():
    for path in (RTK_SOURCE, MOTOR_SOURCE):
        keywords = _qos_keywords(path.read_text(encoding="utf-8"))
        assert keywords["depth"] == "1"
        assert keywords["durability"] == "DurabilityPolicy.TRANSIENT_LOCAL"
        assert keywords["reliability"] == "ReliabilityPolicy.RELIABLE"


def test_current_route_id_endpoints_pass_the_shared_qos():
    rtk = RTK_SOURCE.read_text(encoding="utf-8")
    publisher = rtk[rtk.index('self.current_route_pub = self.create_publisher('):]
    assert '"/rtk/current_route_id"' in publisher[:200]
    assert "route_id_qos" in publisher[:200]

    motor = MOTOR_SOURCE.read_text(encoding="utf-8")
    subscriber = motor[motor.index('"/rtk/current_route_id"'):]
    assert "route_id_qos" in subscriber[:200]
