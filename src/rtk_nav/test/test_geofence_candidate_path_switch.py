import ast
from pathlib import Path
from types import SimpleNamespace


PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE_PATH = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"
LAUNCH_PATH = PACKAGE_ROOT / "launch" / "run.launch.py"


def _load_navigation():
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
        and item.name == "_find_geofence_recovery_path"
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
    namespace = {
        "segment_allowed_with_clearance": None,
        "find_safe_path": None,
    }
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


def test_direct_recovery_uses_a_safe_segment():
    namespace = _load_navigation()
    calls = []
    namespace["segment_allowed_with_clearance"] = (
        lambda *args: calls.append(args) or True
    )
    namespace["find_safe_path"] = lambda *args, **kwargs: calls.append(
        "candidate"
    )
    node = namespace["Navigation"]()
    node.enable_geofence_candidate_path_planning = True
    node.geofence_recovery_clearance_m = 0.15

    result = node._find_geofence_recovery_path(
        (0.0, 0.0), (1.0, 0.0), {"areas": []}
    )

    assert result == [(0.0, 0.0), (1.0, 0.0)]
    assert "candidate" not in calls


def test_recovery_path_rejects_unsafe_direct_segment():
    namespace = _load_navigation()
    namespace["segment_allowed_with_clearance"] = lambda *args: False
    candidate = lambda *args, **kwargs: (_ for _ in ()).throw(
        AssertionError("visibility search must not run in the recovery path")
    )
    namespace["find_safe_path"] = candidate
    node = namespace["Navigation"]()
    node.enable_geofence_candidate_path_planning = True
    node.geofence_recovery_clearance_m = 0.15

    assert node._find_geofence_recovery_path(
        (0.0, 0.0), (1.0, 0.0), {"areas": []}
    ) is None


def test_recovery_path_never_calls_visibility_search():
    namespace = _load_navigation()
    namespace["segment_allowed_with_clearance"] = lambda *args: True
    namespace["find_safe_path"] = lambda *args, **kwargs: (_ for _ in ()).throw(
        AssertionError("visibility search must not run in the recovery path")
    )
    node = namespace["Navigation"]()
    node.enable_geofence_candidate_path_planning = True
    node.enable_geofence_visibility_search = True
    node.geofence_recovery_clearance_m = 0.15

    assert node._find_geofence_recovery_path(
        (0.0, 0.0), (1.0, 0.0), {"areas": []}
    ) == [(0.0, 0.0), (1.0, 0.0)]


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


def test_launch_exposes_visibility_search_switch_off_by_default():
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
        and node.args[0].value == "enable_geofence_visibility_search"
    ]
    assert len(declarations) == 1
    declaration_source = ast.unparse(declarations[0])
    assert "TextSubstitution(text='false')" in declaration_source
    assert "LaunchConfiguration('enable_geofence_visibility_search')" in source
    assert "ld.add_action(declare_enable_geofence_visibility_search_arg)" in source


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
