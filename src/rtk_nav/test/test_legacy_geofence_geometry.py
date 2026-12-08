import ast
import json
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "rtk_nav"))

from geofence_geometry import (
    build_polyline_corridor,
    build_geofence_payload,
    expand_convex_polygon,
    point_allowed_by_payload,
    point_allowed_with_clearance,
    point_in_convex_polygon,
    point_to_polyline_distance,
    segment_allowed_by_payload,
    segment_coverage_entry,
)


def test_expanded_rectangle_accepts_twenty_centimeter_boundary():
    rectangle = [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0)]
    expanded = expand_convex_polygon(rectangle, 0.2)

    assert point_in_convex_polygon((10.19, 2.5), expanded)
    assert not point_in_convex_polygon((10.21, 2.5), expanded)


def test_bridge_corridor_uses_polyline_distance():
    centerline = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]
    corridor = build_polyline_corridor(centerline, 0.2)

    assert point_in_convex_polygon((4.9, 0.1), corridor[0])
    assert point_in_convex_polygon((5.1, 4.9), corridor[1])
    assert point_to_polyline_distance((2.5, 0.21), centerline) > 0.2


def test_segment_coverage_entry_requires_one_way_entry():
    payload = {
        "areas": [{
            "boundary_utm": [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]],
        }],
        "bridges": [],
    }

    assert segment_coverage_entry((0.2, 1.0), (1.8, 1.0), payload) == pytest.approx(0.0)
    assert segment_coverage_entry((-0.5, 1.0), (1.8, 1.0), payload) == pytest.approx(
        0.5 / 2.3
    )
    # 进入后再次离开围栏不得按后面的重新进入放行。
    assert segment_coverage_entry((1.5, 1.0), (3.0, 1.0), payload) is None
    assert segment_coverage_entry((0.2, 1.0), (2.5, 1.0), payload) is None


def test_bridge_corridor_fills_the_outer_corner_join():
    centerline = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    corridor = build_polyline_corridor(centerline, 0.2)

    assert any(
        point_in_convex_polygon((1.14, -0.14), polygon)
        for polygon in corridor
    )


def test_payload_uses_separate_cleaning_and_bridge_expansion_radii():
    payload = build_geofence_payload(
        ["E1"],
        [[(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0)]],
        [{
            "name": "turning_bridge",
            "from_area": "E1",
            "to_area": "E1",
            "centerline_utm": [(10.0, 7.5), (20.0, 7.5)],
        }],
        (49, "S"),
        area_expansion_radius_m=0.8,
        bridge_expansion_radius_m=0.3,
    )

    assert payload["area_expansion_radius_m"] == 0.8
    assert payload["bridge_expansion_radius_m"] == 0.3
    assert point_allowed_by_payload((10.0, 7.79), payload)
    assert not point_allowed_by_payload((10.0, 7.91), payload)


def test_route_generators_use_narrow_bridge_corridor_with_turn_pads():
    package_root = Path(__file__).parents[1]
    generator_paths = [
        package_root / "rtk_nav" / "full_path_planner_dense.py",
        package_root / "rtk_nav" / "generate_common_entry_area.py",
        package_root.parents[1] / "batch_generate_paths.py",
    ]

    for path in generator_paths:
        tree = ast.parse(path.read_text(encoding="utf-8"))
        source = ast.unparse(tree)
        assert "bridge_expansion_radius_m=0.3" in source
        assert "bridge_turn_pad_radius_m=0.45" in source


def test_bridge_turn_pad_widens_only_the_endpoints():
    payload = build_geofence_payload(
        [],
        [],
        [{
            "name": "straight_bridge",
            "from_area": "A",
            "to_area": "B",
            "centerline_utm": [(0.0, 0.0), (5.0, 0.0)],
        }],
        (49, "S"),
        area_expansion_radius_m=0.6,
        bridge_expansion_radius_m=0.3,
        bridge_turn_pad_radius_m=0.45,
    )

    bridge = payload["bridges"][0]
    assert bridge["expansion_radius_m"] == 0.3
    assert bridge["turn_pad_radius_m"] == 0.45
    assert bridge["turn_pads_utm"] == [[0.0, 0.0], [5.0, 0.0]]
    assert point_allowed_by_payload((2.5, 0.29), payload)
    assert not point_allowed_by_payload((2.5, 0.31), payload)
    assert point_allowed_by_payload((5.0, 0.44), payload)
    assert not point_allowed_by_payload((5.0, 0.46), payload)
    assert segment_allowed_by_payload((4.8, 0.4), (5.2, 0.4), payload)
    assert not segment_allowed_by_payload((2.4, 0.4), (2.6, 0.4), payload)
    assert point_allowed_with_clearance((5.2, 0.0), payload, 0.15)
    assert not point_allowed_with_clearance((5.0, 0.32), payload, 0.15)


def test_bridge_radius_override_widens_only_named_bridge():
    payload = build_geofence_payload(
        [],
        [],
        [
            {
                "name": "wide_bridge",
                "from_area": "A",
                "to_area": "B",
                "centerline_utm": [(0.0, 0.0), (5.0, 0.0)],
            },
            {
                "name": "narrow_bridge",
                "from_area": "A",
                "to_area": "B",
                "centerline_utm": [(0.0, 5.0), (5.0, 5.0)],
            },
        ],
        (49, "S"),
        bridge_expansion_radius_m=0.3,
        bridge_turn_pad_radius_m=0.45,
        bridge_radius_overrides={
            "wide_bridge": {
                "expansion_radius_m": 0.55,
                "turn_pad_radius_m": 0.55,
            }
        },
    )

    wide, narrow = payload["bridges"]
    assert wide["expansion_radius_m"] == 0.55
    assert wide["turn_pad_radius_m"] == 0.55
    assert narrow["expansion_radius_m"] == 0.3
    assert narrow["turn_pad_radius_m"] == 0.45
    assert point_allowed_by_payload((2.5, 0.54), payload)
    assert not point_allowed_by_payload((2.5, 0.56), payload)
    assert not point_allowed_by_payload((2.5, 5.44), payload)
    assert segment_allowed_by_payload((1.0, 0.44), (2.0, 0.44), payload)
    assert not segment_allowed_by_payload((1.0, 5.44), (2.0, 5.44), payload)


def test_bridge_radius_override_rejects_invalid_values():
    with pytest.raises(ValueError):
        build_geofence_payload(
            [],
            [],
            [],
            (49, "S"),
            bridge_radius_overrides={
                "bridge": {
                    "expansion_radius_m": 0.55,
                    "turn_pad_radius_m": 0.45,
                }
            },
        )
    with pytest.raises(ValueError):
        build_geofence_payload(
            [],
            [],
            [],
            (49, "S"),
            bridge_radius_overrides={"bridge": {"expansion_radius_m": -0.1}},
        )


def test_silo_slope_bridge_override_allows_direct_release_segment():
    fence_path = (
        Path(__file__).parents[1]
        / "rtk_nav"
        / "cleaning_path"
        / "010-Silo-Slope.fence.json"
    )
    payload = json.loads(fence_path.read_text(encoding="utf-8"))
    bridge = next(
        item for item in payload["bridges"]
        if item["name"] == "bridge-16-15-end"
    )
    assert bridge["expansion_radius_m"] == 0.6
    assert bridge["turn_pad_radius_m"] == 0.6

    # 12-07 打滑后的车体中心与朝向：直接放行时应能沿桥架方向继续前进。
    robot = (542631.6987498588, 3948874.8425234444)
    heading = math.radians(-172.0)
    assert point_allowed_by_payload(robot, payload)
    for distance in (0.5, 1.0, 2.0):
        target = (
            robot[0] + distance * math.sin(heading),
            robot[1] + distance * math.cos(heading),
        )
        assert segment_allowed_by_payload(robot, target, payload)


def test_bridge_turn_pad_is_optional():
    payload = build_geofence_payload(
        [],
        [],
        [{
            "name": "straight_bridge",
            "from_area": "A",
            "to_area": "B",
            "centerline_utm": [(0.0, 0.0), (5.0, 0.0)],
        }],
        (49, "S"),
        bridge_expansion_radius_m=0.3,
    )

    assert payload["bridge_turn_pad_radius_m"] == 0.0
    assert payload["bridges"][0]["turn_pads_utm"] == []
    assert not point_allowed_by_payload((5.0, 0.44), payload)


def test_turn_pad_radius_must_not_be_smaller_than_corridor():
    with pytest.raises(ValueError):
        build_geofence_payload(
            [], [], [], (49, "S"),
            bridge_expansion_radius_m=0.3,
            bridge_turn_pad_radius_m=0.2,
        )


def test_payload_allows_area_and_bridge_union():
    payload = build_geofence_payload(
        ["E1", "E2"],
        [[(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0)],
         [(20.0, 0.0), (30.0, 0.0), (30.0, 5.0), (20.0, 5.0)]],
        [{
            "name": "E1_to_E2",
            "from_area": "E1",
            "to_area": "E2",
            "centerline_utm": [(10.0, 2.5), (20.0, 2.5)],
        }],
        (49, "S"),
    )

    assert point_allowed_by_payload((5.0, 2.5), payload)
    assert point_allowed_by_payload((15.0, 2.5), payload)
    assert not point_allowed_by_payload((15.0, 3.0), payload)


def test_payload_bridge_corner_has_no_segment_join_gap():
    payload = build_geofence_payload(
        ["E1"],
        [[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]],
        [{
            "name": "turning_bridge",
            "from_area": "E1",
            "to_area": "E1",
            "centerline_utm": [(2.0, 0.0), (2.0, 1.0), (3.0, 1.0)],
        }],
        (49, "S"),
    )

    assert point_allowed_by_payload((2.1, 0.9), payload)


def test_payload_skips_zero_area_bridge_placeholder_regions():
    payload = build_geofence_payload(
        ["bridge_E1_E2", "E1"],
        [[(0.0, 0.0), (0.0, 1.0), (0.0, 1.0), (0.0, 0.0)],
         [(10.0, 0.0), (20.0, 0.0), (20.0, 5.0), (10.0, 5.0)]],
        [],
        (49, "S"),
    )

    assert [area["name"] for area in payload["areas"]] == ["E1"]
    assert point_allowed_by_payload((0.0, 0.5), payload)
    assert not point_allowed_by_payload((0.21, 0.5), payload)


def test_single_zero_width_region_has_its_own_corridor_at_utm_coordinates():
    start = (218233.5392076015, 3357913.2137208744)
    end = (218234.15532956453, 3357907.617060187)
    payload = build_geofence_payload(
        ["hangzhou001"], [[start, end, end, start]], [], (51, "R")
    )

    assert payload["areas"] == []
    assert len(payload["bridges"]) == 1
    assert payload["bridges"][0]["corridors_utm"]
    # The lon/lat round trip in the reported log shifts the endpoint by <1 mm.
    assert point_allowed_by_payload((218233.53897431004, 3357913.213675742), payload)
    assert point_allowed_by_payload(end, payload)
    midpoint = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
    assert point_allowed_by_payload(midpoint, payload)
    assert not point_allowed_by_payload((midpoint[0] + 0.3, midpoint[1]), payload)
