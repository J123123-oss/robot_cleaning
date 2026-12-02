import ast
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Optional, Tuple
from unittest.mock import Mock

import pytest


PACKAGE_ROOT = Path(__file__).parents[1]
RTK_SOURCE = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"
LAUNCH_SOURCE = PACKAGE_ROOT / "launch" / "run.launch.py"


def _load_function(name):
    tree = ast.parse(RTK_SOURCE.read_text(encoding="utf-8"))
    function = next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    namespace = {"math": math, "Tuple": tuple, "EARTH_RADIUS_M": 6378137.0}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(RTK_SOURCE), "exec"), namespace)
    return namespace[name]


def _load_method(name):
    tree = ast.parse(RTK_SOURCE.read_text(encoding="utf-8"))
    method = next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    namespace = {"math": math, "Tuple": Tuple, "Optional": Optional}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(RTK_SOURCE), "exec"), namespace)
    return namespace[name]


def test_loading_approach_point_offsets_along_loading_heading():
    offset = _load_function("offset_latlon_by_heading")

    east = offset(120.0, 30.0, 90.0, 0.5)
    north = offset(120.0, 30.0, 0.0, 0.5)
    west = offset(120.0, 30.0, 270.0, 0.5)
    south = offset(120.0, 30.0, 180.0, 0.5)

    assert east[0] > 120.0
    assert east[1] == 30.0
    assert north[0] == 120.0
    assert north[1] > 30.0
    assert west[0] < 120.0
    assert west[1] == 30.0
    assert south[0] == 120.0
    assert south[1] < 30.0
    for approach in (east, north, west, south):
        delta_lat = math.radians(approach[1] - 30.0)
        delta_lon = math.radians(approach[0] - 120.0)
        distance = 2 * 6378137.0 * math.asin(math.sqrt(
            math.sin(delta_lat / 2) ** 2
            + math.cos(math.radians(30.0)) ** 2 * math.sin(delta_lon / 2) ** 2
        ))
        assert distance == pytest.approx(0.5, abs=0.001)


def test_loading_approach_point_zero_distance_keeps_loading_point():
    offset = _load_function("offset_latlon_by_heading")

    assert offset(120.0, 30.0, 123.0, 0.0) == (120.0, 30.0)


def test_invalid_loading_approach_distance_falls_back_to_zero():
    load_distance = _load_method("_load_loading_approach_distance")
    logger = Mock()
    node = SimpleNamespace(
        get_parameter=Mock(return_value=SimpleNamespace(value=float("nan"))),
        get_logger=lambda: logger,
    )

    assert load_distance(node) == 0.0
    logger.warning.assert_called_once()


def test_loading_approach_waypoint_is_used_for_return_append():
    source = RTK_SOURCE.read_text(encoding="utf-8")

    assert "self.loading_approach_waypoint" in source
    assert "self.waypoints.append(approach_waypoint)" in source
    assert '("route_end_to_loading", [[last_e, last_n], [approach_e, approach_n]])' in source
    assert 'self.declare_parameter("auto_cleaning_finish_to_loading", False)' in source


@pytest.mark.parametrize("finish_to_loading, expected_append", [
    (False, False),
    (True, True),
])
def test_get_target_waypoint_respects_cleaning_finish_loading_switch(
    finish_to_loading, expected_append
):
    get_target_waypoint = _load_method("get_target_waypoint")
    logger = Mock()
    node = SimpleNamespace(
        auto_cleaning_finish_to_loading=finish_to_loading,
        pending_next_path_file=None,
        waypoints=[(120.0, 30.0, 0.0)],
        waypoint_areas=["cleaning"],
        current_waypoint_idx=1,
        loading_approach_waypoint=(120.1, 30.0, 0.0),
        loading_waypoint=(120.2, 30.0, 0.0),
        return_to_loading_added=False,
        get_next_path_file=Mock(return_value=None),
        get_logger=lambda: logger,
        _publish_motor_speed=Mock(),
    )

    result = get_target_waypoint(node)

    assert (result is not None) is expected_append
    assert node.waypoints == (
        [(120.0, 30.0, 0.0), (120.1, 30.0, 0.0)]
        if expected_append else [(120.0, 30.0, 0.0)]
    )
    assert node.return_to_loading_added is expected_append


def test_launch_exposes_and_passes_loading_approach_distance():
    source = LAUNCH_SOURCE.read_text(encoding="utf-8")

    assert '"loading_approach_distance_m"' in source
    assert 'default_value=TextSubstitution(text="2.0")' in source
    assert "'loading_approach_distance_m': ParameterValue(" in source
    assert "LaunchConfiguration('loading_approach_distance_m')" in source
    assert source.count(
        "'auto_cleaning_finish_to_loading': ParameterValue("
    ) == 2
