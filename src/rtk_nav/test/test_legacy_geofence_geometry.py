import ast
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "rtk_nav"))

from geofence_geometry import (
    build_polyline_corridor,
    build_geofence_payload,
    expand_convex_polygon,
    point_allowed_by_payload,
    point_in_convex_polygon,
    point_to_polyline_distance,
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


def test_route_generators_default_cleaning_area_expansion_to_eighty_centimeters():
    package_root = Path(__file__).parents[1]
    generator_paths = {
        package_root / "rtk_nav" / "full_path_planner_dense.py": "0.3",
        package_root / "rtk_nav" / "generate_common_entry_area.py": "0.45",
    }

    for path, bridge_radius in generator_paths.items():
        tree = ast.parse(path.read_text(encoding="utf-8"))
        source = ast.unparse(tree)
        assert "area_expansion_radius_m=0.8" in source
        assert f"bridge_expansion_radius_m={bridge_radius}" in source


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
