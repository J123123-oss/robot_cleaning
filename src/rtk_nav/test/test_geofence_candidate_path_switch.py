import ast
import sys
from pathlib import Path
from types import SimpleNamespace


PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE_PATH = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"
LAUNCH_PATH = PACKAGE_ROOT / "launch" / "run.launch.py"
sys.path.insert(0, str(PACKAGE_ROOT))
from rtk_nav.geofence_geometry import (
    point_allowed_by_payload,
    point_allowed_with_clearance,
    segment_allowed_by_payload,
    segment_coverage_entry,
)


def _load_navigation():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name == "RTKNavControlNode"
    )
    methods = [
        item
        for item in node_class.body
        if isinstance(item, ast.FunctionDef)
        and item.name in {
            "_find_geofence_recovery_path",
            "_point_clearance_level",
            "_segment_recovery_clearance_levels",
            "_outside_retreat_leg_allowed",
        }
    ]
    module = ast.fix_missing_locations(
        ast.Module(
            body=[
                ast.Assign(
                    targets=[ast.Name(
                        id="BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M",
                        ctx=ast.Store(),
                    )],
                    value=ast.Constant(value=0.05),
                ),
                ast.ClassDef(
                    name="Navigation",
                    bases=[],
                    keywords=[],
                    decorator_list=[],
                    body=methods,
                ),
            ],
            type_ignores=[],
        )
    )
    namespace = {
        "point_allowed_by_payload": point_allowed_by_payload,
        "point_allowed_with_clearance": point_allowed_with_clearance,
        "segment_allowed_by_payload": segment_allowed_by_payload,
        "segment_coverage_entry": segment_coverage_entry,
    }
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


def _square_payload():
    return {
        "areas": [{
            "boundary_utm": [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]],
        }],
        "bridges": [],
    }


def test_direct_recovery_uses_a_safe_segment():
    namespace = _load_navigation()
    node = namespace["Navigation"]()
    node.enable_geofence_candidate_path_planning = True
    node.geofence_recovery_clearance_m = 0.15

    result = node._find_geofence_recovery_path(
        (0.2, 1.0), (1.2, 1.0), _square_payload()
    )

    assert result == [(0.2, 1.0), (1.2, 1.0)]


def test_recovery_path_rejects_a_segment_crossing_a_gap():
    namespace = _load_navigation()
    node = namespace["Navigation"]()
    node.enable_geofence_candidate_path_planning = True
    node.geofence_recovery_clearance_m = 0.15
    payload = {
        "areas": [
            {"boundary_utm": [[0.0, 0.0], [0.4, 0.0], [0.4, 2.0], [0.0, 2.0]]},
            {"boundary_utm": [[0.6, 0.0], [1.0, 0.0], [1.0, 2.0], [0.6, 2.0]]},
        ],
        "bridges": [],
    }

    assert node._find_geofence_recovery_path(
        (0.2, 0.5), (0.8, 0.5), payload
    ) is None


def test_launch_exposes_candidate_path_switch():
    source = LAUNCH_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    declarations = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "DeclareLaunchArgument"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and node.args[0].value == "enable_geofence_candidate_path_planning"
    ]
    assert len(declarations) == 1
    assert "LaunchConfiguration('enable_geofence_candidate_path_planning')" in source
    assert "ld.add_action(declare_enable_geofence_candidate_path_planning_arg)" in source


def test_dynamic_parameter_callback_updates_candidate_path_switch():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name == "RTKNavControlNode"
    )
    method = next(
        item
        for item in node_class.body
        if isinstance(item, ast.FunctionDef)
        and item.name == "update_boundary_parameter"
    )
    module = ast.fix_missing_locations(
        ast.Module(
            body=[
                ast.ClassDef(
                    name="Navigation",
                    bases=[],
                    keywords=[],
                    decorator_list=[],
                    body=[method],
                )
            ],
            type_ignores=[],
        )
    )
    namespace = {}
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    namespace["SetParametersResult"] = (
        lambda successful, reason="": SimpleNamespace(
            successful=successful, reason=reason
        )
    )
    node = namespace["Navigation"]()
    node.get_logger = lambda: SimpleNamespace(info=lambda *args: None)
    node.enable_geofence_candidate_path_planning = True

    result = node.update_boundary_parameter([
        SimpleNamespace(
            name="enable_geofence_candidate_path_planning", value=False
        )
    ])

    assert result.successful is True
    assert node.enable_geofence_candidate_path_planning is False


def test_switch_disables_bridge_limited_candidate_combinations():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name == "RTKNavControlNode"
    )
    method = next(
        item
        for item in node_class.body
        if isinstance(item, ast.FunctionDef)
        and item.name == "_build_bridge_limited_lateral_candidates"
    )
    source = ast.unparse(method)
    assert "enable_geofence_candidate_path_planning" in source
    assert "return (None, [])" in source
