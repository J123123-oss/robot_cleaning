"""Small, dependency-free geometry helpers for RTK geofences."""

from __future__ import annotations

import json
import math
import time
from typing import Iterable, Sequence

Point = tuple[float, float]


def _signed_area(polygon: Sequence[Point]) -> float:
    return 0.5 * sum(
        polygon[index][0] * polygon[(index + 1) % len(polygon)][1]
        - polygon[(index + 1) % len(polygon)][0] * polygon[index][1]
        for index in range(len(polygon))
    )


def _line_intersection(
    first_point: Point,
    first_direction: Point,
    second_point: Point,
    second_direction: Point,
) -> Point:
    denominator = (
        first_direction[0] * second_direction[1]
        - first_direction[1] * second_direction[0]
    )
    if abs(denominator) < 1e-9:
        raise ValueError("parallel polygon edges cannot be offset")
    delta = (
        second_point[0] - first_point[0],
        second_point[1] - first_point[1],
    )
    scale = (
        delta[0] * second_direction[1]
        - delta[1] * second_direction[0]
    ) / denominator
    return (
        first_point[0] + scale * first_direction[0],
        first_point[1] + scale * first_direction[1],
    )


def expand_convex_polygon(polygon: Sequence[Point], radius_m: float) -> list[Point]:
    """Expand a convex polygon by a Euclidean radius in the same XY frame."""
    if len(polygon) < 3:
        raise ValueError("polygon must contain at least three points")
    if radius_m < 0:
        raise ValueError("radius_m must be non-negative")
    ccw = _signed_area(polygon) > 0
    offset_lines: list[tuple[Point, Point]] = []
    for index, point in enumerate(polygon):
        next_point = polygon[(index + 1) % len(polygon)]
        direction = (
            next_point[0] - point[0],
            next_point[1] - point[1],
        )
        length = math.hypot(*direction)
        if length < 1e-9:
            raise ValueError("polygon contains a duplicate point")
        if ccw:
            normal = (direction[1] / length, -direction[0] / length)
        else:
            normal = (-direction[1] / length, direction[0] / length)
        offset_point = (
            point[0] + radius_m * normal[0],
            point[1] + radius_m * normal[1],
        )
        offset_lines.append((offset_point, direction))

    expanded: list[Point] = []
    for index in range(len(offset_lines)):
        previous = offset_lines[index - 1]
        current = offset_lines[index]
        expanded.append(
            _line_intersection(
                previous[0],
                previous[1],
                current[0],
                current[1],
            )
        )
    return expanded


def point_in_convex_polygon(point: Point, polygon: Sequence[Point]) -> bool:
    """Return whether a point is inside or on the boundary of a convex polygon."""
    if len(polygon) < 3:
        return False
    signs = []
    for index, vertex in enumerate(polygon):
        next_vertex = polygon[(index + 1) % len(polygon)]
        cross = (
            (next_vertex[0] - vertex[0]) * (point[1] - vertex[1])
            - (next_vertex[1] - vertex[1]) * (point[0] - vertex[0])
        )
        if abs(cross) > 1e-7:
            signs.append(cross > 0)
    return not signs or all(sign == signs[0] for sign in signs)


def _point_to_segment_distance(point: Point, start: Point, end: Point) -> float:
    direction = (end[0] - start[0], end[1] - start[1])
    length_squared = direction[0] ** 2 + direction[1] ** 2
    if length_squared < 1e-12:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    projection = (
        (point[0] - start[0]) * direction[0]
        + (point[1] - start[1]) * direction[1]
    ) / length_squared
    projection = max(0.0, min(1.0, projection))
    closest = (
        start[0] + projection * direction[0],
        start[1] + projection * direction[1],
    )
    return math.hypot(point[0] - closest[0], point[1] - closest[1])


def _build_circle_polygon(center: Point, radius_m: float, side_count: int = 16) -> list[Point]:
    """Approximate a round corridor join with a convex polygon."""
    return [
        (
            center[0] + radius_m * math.cos(2.0 * math.pi * index / side_count),
            center[1] + radius_m * math.sin(2.0 * math.pi * index / side_count),
        )
        for index in range(side_count)
    ]


def point_to_polyline_distance(point: Point, polyline: Sequence[Point]) -> float:
    if len(polyline) < 2:
        raise ValueError("polyline must contain at least two points")
    return min(
        _point_to_segment_distance(point, polyline[index], polyline[index + 1])
        for index in range(len(polyline) - 1)
    )


def build_polyline_corridor(
    polyline: Sequence[Point],
    radius_m: float,
) -> list[list[Point]]:
    """Return expanded segment rectangles and round joins for a polyline.

    The round joins close the outer corner gap between adjacent segment
    rectangles. Runtime checks treat all returned polygons as a logical union.
    """
    if len(polyline) < 2:
        raise ValueError("polyline must contain at least two points")
    if radius_m < 0:
        raise ValueError("radius_m must be non-negative")
    corridors: list[list[Point]] = []
    for start, end in zip(polyline, polyline[1:]):
        direction = (end[0] - start[0], end[1] - start[1])
        length = math.hypot(*direction)
        if length < 1e-9:
            continue
        normal = (-direction[1] / length, direction[0] / length)
        corridors.append(
            [
                (start[0] + normal[0] * radius_m, start[1] + normal[1] * radius_m),
                (end[0] + normal[0] * radius_m, end[1] + normal[1] * radius_m),
                (end[0] - normal[0] * radius_m, end[1] - normal[1] * radius_m),
                (start[0] - normal[0] * radius_m, start[1] - normal[1] * radius_m),
            ]
        )
    if radius_m > 1e-9:
        corridors.extend(
            _build_circle_polygon(vertex, radius_m)
            for vertex in polyline
        )
    return corridors


def build_geofence_payload(
    area_names: Sequence[str],
    inner_corners_utm: Sequence[Sequence[Point]],
    bridge_tracks: Sequence[dict],
    utm_zone: Sequence[object],
    expansion_radius_m: float = 0.2,
    *,
    area_expansion_radius_m: float | None = None,
    bridge_expansion_radius_m: float | None = None,
    bridge_turn_pad_radius_m: float | None = None,
) -> dict:
    """Build JSON-compatible fence metadata from legacy planner geometry.

    ``bridge_turn_pad_radius_m`` adds a larger circular turn pad at the first
    and last surveyed bridge point while the straight corridor keeps
    ``bridge_expansion_radius_m``. Omitted/zero disables the pads.
    """
    area_radius = (
        expansion_radius_m
        if area_expansion_radius_m is None
        else area_expansion_radius_m
    )
    bridge_radius = (
        expansion_radius_m
        if bridge_expansion_radius_m is None
        else bridge_expansion_radius_m
    )
    if not math.isfinite(float(area_radius)) or float(area_radius) < 0.0:
        raise ValueError("area_expansion_radius_m must be finite and non-negative")
    if not math.isfinite(float(bridge_radius)) or float(bridge_radius) < 0.0:
        raise ValueError("bridge_expansion_radius_m must be finite and non-negative")
    area_radius = float(area_radius)
    bridge_radius = float(bridge_radius)
    turn_pad_radius = (
        0.0 if bridge_turn_pad_radius_m is None
        else float(bridge_turn_pad_radius_m)
    )
    if not math.isfinite(turn_pad_radius) or turn_pad_radius < 0.0:
        raise ValueError(
            "bridge_turn_pad_radius_m must be finite and non-negative"
        )
    if 0.0 < turn_pad_radius < bridge_radius - 1e-9:
        raise ValueError(
            "bridge_turn_pad_radius_m must be no smaller than "
            "bridge_expansion_radius_m"
        )
    areas = []
    placeholder_tracks = []
    for name, corners in zip(area_names, inner_corners_utm):
        if abs(_signed_area(corners)) < 1e-6:
            # A=C collapses a cleaning rectangle into a passage. It still
            # needs its own corridor, even when no other region is connected.
            if corners:
                start, end = max(
                    ((a, b) for a in corners for b in corners),
                    key=lambda pair: math.hypot(
                        pair[1][0] - pair[0][0], pair[1][1] - pair[0][1]
                    ),
                )
                placeholder_tracks.append({
                    "name": name,
                    "from_area": name,
                    "to_area": name,
                    "centerline_utm": [start, end],
                })
            continue
        boundary = expand_convex_polygon(corners, area_radius)
        areas.append({
            "name": name,
            "boundary_utm": [list(point) for point in boundary],
        })

    bridges = []
    for bridge in [*placeholder_tracks, *bridge_tracks]:
        centerline = bridge["centerline_utm"]
        corridors = build_polyline_corridor(centerline, bridge_radius)
        turn_pads = []
        if turn_pad_radius > 0.0 and centerline:
            for point in (centerline[0], centerline[-1]):
                pad = (float(point[0]), float(point[1]))
                if all(math.dist(pad, existing) > 1e-6 for existing in turn_pads):
                    turn_pads.append(pad)
        bridges.append({
            "name": bridge["name"],
            "from_area": bridge["from_area"],
            "to_area": bridge["to_area"],
            "centerline_utm": [list(point) for point in centerline],
            "expansion_radius_m": bridge_radius,
            "turn_pad_radius_m": turn_pad_radius if turn_pads else 0.0,
            "turn_pads_utm": [list(point) for point in turn_pads],
            "corridors_utm": [
                [list(point) for point in corridor]
                for corridor in corridors
            ],
        })
    return {
        "version": 1,
        # Keep the legacy key as the cleaning-area radius for old readers.
        "expansion_radius_m": area_radius,
        "area_expansion_radius_m": area_radius,
        "bridge_expansion_radius_m": bridge_radius,
        "bridge_turn_pad_radius_m": turn_pad_radius,
        "utm_zone": list(utm_zone),
        "areas": areas,
        "bridges": bridges,
    }


def _bridge_turn_pads(bridge: dict, payload: dict):
    """Return ``(radius, [centers])`` for a bridge's optional turn pads."""
    radius = float(bridge.get(
        "turn_pad_radius_m",
        payload.get("bridge_turn_pad_radius_m", 0.0),
    ) or 0.0)
    centers = bridge.get("turn_pads_utm", [])
    if radius <= 0.0 or not centers:
        return None
    return radius, centers


def _point_in_turn_pad(
    point: Point, bridge: dict, payload: dict, clearance_m: float = 0.0
) -> bool:
    pads = _bridge_turn_pads(bridge, payload)
    if pads is None:
        return False
    radius, centers = pads
    allowed_radius = radius - clearance_m
    if allowed_radius < 0.0:
        return False
    return any(
        math.hypot(point[0] - center[0], point[1] - center[1])
        <= allowed_radius + 1e-6
        for center in centers
    )


def load_geofence_payload(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as fence_file:
        payload = json.load(fence_file)
    if not isinstance(payload, dict):
        raise ValueError("geofence sidecar must contain a JSON object")
    return payload


def point_allowed_by_payload(point: Point, payload: dict) -> bool:
    for area in payload.get("areas", []):
        if point_in_convex_polygon(point, area.get("boundary_utm", [])):
            return True
    for bridge in payload.get("bridges", []):
        centerline = bridge.get("centerline_utm", [])
        radius = float(bridge.get(
            "expansion_radius_m",
            payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
        ))
        if len(centerline) >= 2 and point_to_polyline_distance(point, centerline) <= radius + 1e-6:
            return True
        for corridor in bridge.get("corridors_utm", []):
            if point_in_convex_polygon(point, corridor):
                return True
        if _point_in_turn_pad(point, bridge, payload):
            return True
    return False


def point_allowed_with_clearance(
    point: Point, payload: dict, clearance_m: float
) -> bool:
    """Require a point to remain inside the fence with geometric clearance."""
    if not math.isfinite(clearance_m) or clearance_m < 0.0:
        return False
    for area in payload.get("areas", []):
        polygon = area.get("boundary_utm", [])
        if (point_in_convex_polygon(point, polygon)
                and min(
                    _point_to_segment_distance(
                        point, vertex, polygon[(index + 1) % len(polygon)]
                    )
                    for index, vertex in enumerate(polygon)
                ) >= clearance_m):
            return True
    for bridge in payload.get("bridges", []):
        centerline = bridge.get("centerline_utm", [])
        radius = float(bridge.get(
            "expansion_radius_m",
            payload.get("bridge_expansion_radius_m", payload.get("expansion_radius_m", 0.0)),
        ))
        if (len(centerline) >= 2 and radius >= clearance_m
                and point_to_polyline_distance(point, centerline)
                <= radius - clearance_m + 1e-6):
            return True
        for corridor in bridge.get("corridors_utm", []):
            if (point_in_convex_polygon(point, corridor)
                    and min(
                        _point_to_segment_distance(
                            point, vertex, corridor[(index + 1) % len(corridor)]
                        )
                        for index, vertex in enumerate(corridor)
                    ) >= clearance_m):
                return True
        if _point_in_turn_pad(point, bridge, payload, clearance_m):
            return True
    return False


def validate_convex_polygon(polygon: Sequence[Point]) -> None:
    if len(polygon) < 3 or not all(
        len(point) == 2 and all(math.isfinite(float(value)) for value in point)
        for point in polygon
    ):
        raise ValueError("area requires at least three finite XY coordinates")
    turns = []
    for index, point in enumerate(polygon):
        next_point = polygon[(index + 1) % len(polygon)]
        following = polygon[(index + 2) % len(polygon)]
        cross = ((next_point[0] - point[0]) * (following[1] - next_point[1])
                 - (next_point[1] - point[1]) * (following[0] - next_point[0]))
        if abs(cross) < 1e-9:
            raise ValueError("area has duplicate or collinear vertices")
        turns.append(cross > 0)
    if not all(turn == turns[0] for turn in turns):
        raise ValueError("area must be a simple convex polygon")
    edge_count = len(polygon)
    for first in range(edge_count):
        a, b = polygon[first], polygon[(first + 1) % edge_count]
        for second in range(first + 1, edge_count):
            if second in (first, (first + 1) % edge_count) or (second + 1) % edge_count == first:
                continue
            c, d = polygon[second], polygon[(second + 1) % edge_count]
            ab_c = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            ab_d = (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0])
            cd_a = (d[0] - c[0]) * (a[1] - c[1]) - (d[1] - c[1]) * (a[0] - c[0])
            cd_b = (d[0] - c[0]) * (b[1] - c[1]) - (d[1] - c[1]) * (b[0] - c[0])
            if ab_c * ab_d < 0 and cd_a * cd_b < 0:
                raise ValueError("area must be a simple convex polygon")


def _segment_polygon_interval(start: Point, end: Point, polygon: Sequence[Point]):
    if len(polygon) < 3 or abs(_signed_area(polygon)) < 1e-9:
        return None
    direction = (end[0] - start[0], end[1] - start[1])
    orientation = 1.0 if _signed_area(polygon) > 0 else -1.0
    lower, upper = 0.0, 1.0
    for vertex, following in zip(polygon, list(polygon[1:]) + [polygon[0]]):
        edge = (following[0] - vertex[0], following[1] - vertex[1])
        initial = orientation * (edge[0] * (start[1] - vertex[1])
                                 - edge[1] * (start[0] - vertex[0]))
        slope = orientation * (edge[0] * direction[1] - edge[1] * direction[0])
        if abs(slope) < 1e-12:
            if initial < -1e-8:
                return None
        elif slope > 0:
            lower = max(lower, -initial / slope)
        else:
            upper = min(upper, -initial / slope)
        if lower > upper:
            return None
    return lower, upper


def _segment_circle_interval(start: Point, end: Point, center: Point, radius: float):
    direction = (end[0] - start[0], end[1] - start[1])
    offset = (start[0] - center[0], start[1] - center[1])
    squared = direction[0] ** 2 + direction[1] ** 2
    if squared < 1e-18:
        return (0.0, 1.0) if math.hypot(*offset) <= radius else None
    projection = -(offset[0] * direction[0] + offset[1] * direction[1]) / squared
    closest_squared = (offset[0] + projection * direction[0]) ** 2 + (offset[1] + projection * direction[1]) ** 2
    remainder = radius ** 2 - closest_squared
    if remainder < 0:
        return None
    span = math.sqrt(remainder / squared)
    lower, upper = max(0.0, projection - span), min(1.0, projection + span)
    return (lower, upper) if lower <= upper else None


def segment_allowed_by_payload(start: Point, end: Point, payload: dict) -> bool:
    """Check complete line coverage by the union of fence polygons and corridors."""
    intervals = []
    for area in payload.get("areas", []):
        intervals.append(_segment_polygon_interval(start, end, area.get("boundary_utm", [])))
    for bridge in payload.get("bridges", []):
        radius = float(bridge.get(
            "expansion_radius_m",
            payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
        ))
        for corridor in bridge.get("corridors_utm", []):
            intervals.append(_segment_polygon_interval(start, end, corridor))
        centerline = bridge.get("centerline_utm", [])
        for first, second in zip(centerline, centerline[1:]):
            for corridor in build_polyline_corridor([first, second], radius):
                intervals.append(_segment_polygon_interval(start, end, corridor))
            intervals.append(_segment_circle_interval(start, end, first, radius))
            intervals.append(_segment_circle_interval(start, end, second, radius))
        pads = _bridge_turn_pads(bridge, payload)
        if pads is not None:
            pad_radius, centers = pads
            for center in centers:
                intervals.append(_segment_circle_interval(
                    start, end, center, pad_radius
                ))
    covered = 0.0
    for lower, upper in sorted(interval for interval in intervals if interval is not None):
        if lower > covered + 1e-9:
            return False
        covered = max(covered, upper)
        if covered >= 1.0 - 1e-9:
            return True
    return False


def nearest_recovery_target(
    point: Point, payload: dict, clearance_m: float = 0.0
) -> Point | None:
    candidates = []
    for area in payload.get("areas", []):
        polygon = area.get("boundary_utm", [])
        if len(polygon) >= 3:
            center = (sum(p[0] for p in polygon) / len(polygon),
                      sum(p[1] for p in polygon) / len(polygon))
            for start, end in zip(polygon, polygon[1:] + polygon[:1]):
                delta = (end[0] - start[0], end[1] - start[1])
                length_squared = delta[0] ** 2 + delta[1] ** 2
                if length_squared <= 1e-12:
                    continue
                ratio = max(0.0, min(1.0, ((point[0] - start[0]) * delta[0]
                                           + (point[1] - start[1]) * delta[1]) / length_squared))
                nearest = (start[0] + ratio * delta[0], start[1] + ratio * delta[1])
                inward = (center[0] - nearest[0], center[1] - nearest[1])
                distance = math.hypot(*inward)
                if distance > 1e-9:
                    scale = min(max(clearance_m, 0.1) / distance, 1.0)
                    candidates.append((nearest[0] + scale * inward[0],
                                       nearest[1] + scale * inward[1]))
    for bridge in payload.get("bridges", []):
        line = bridge.get("centerline_utm", [])
        for start, end in zip(line, line[1:]):
            delta = (end[0] - start[0], end[1] - start[1])
            length_squared = delta[0] ** 2 + delta[1] ** 2
            if length_squared <= 1e-12:
                continue
            ratio = max(0.0, min(1.0, ((point[0] - start[0]) * delta[0]
                                       + (point[1] - start[1]) * delta[1]) / length_squared))
            nearest = (start[0] + ratio * delta[0], start[1] + ratio * delta[1])
            candidates.append(nearest)
            center = (
                sum(item[0] for item in line) / len(line),
                sum(item[1] for item in line) / len(line),
            )
            inward = (center[0] - nearest[0], center[1] - nearest[1])
            distance = math.hypot(*inward)
            if distance > 1e-9:
                offset = min(max(clearance_m, 0.1), distance)
                candidates.append((
                    nearest[0] + inward[0] * offset / distance,
                    nearest[1] + inward[1] * offset / distance,
                ))
        pads = _bridge_turn_pads(bridge, payload)
        if pads is not None:
            _pad_radius, centers = pads
            candidates.extend(
                (float(center[0]), float(center[1])) for center in centers
            )
    candidates = [candidate for candidate in candidates
                  if all(math.isfinite(value) for value in candidate)
                  and point_allowed_by_payload(candidate, payload)
                  and point_allowed_with_clearance(candidate, payload, clearance_m)]
    return min(candidates, key=lambda candidate: math.hypot(
        candidate[0] - point[0], candidate[1] - point[1]), default=None)


def find_safe_path(
    start: Point, end: Point, payload: dict, clearance_m: float = 0.0,
    deadline: float | None = None,
) -> list[Point] | None:
    """Find a shortest visibility path fully covered by the fence union.

    ``deadline`` is a monotonic timestamp; when exceeded the search returns
    ``None`` so callers can fail fast instead of blocking navigation for
    tens of seconds on a dense fence.
    """
    if (not math.isfinite(clearance_m) or clearance_m < 0.0
            or not point_allowed_with_clearance(start, payload, clearance_m)
            or not point_allowed_with_clearance(end, payload, clearance_m)):
        return None
    if deadline is not None and time.monotonic() > deadline:
        return None

    if (segment_allowed_by_payload(start, end, payload)
            and _segment_has_clearance(
                start, end, payload, clearance_m, deadline=deadline
            )):
        return [start, end]

    candidates: list[Point] = []
    for area in payload.get("areas", []):
        polygon = area.get("boundary_utm", [])
        if len(polygon) < 3:
            continue
        center = (
            sum(point[0] for point in polygon) / len(polygon),
            sum(point[1] for point in polygon) / len(polygon),
        )
        inward_offset = max(0.05, clearance_m + 0.02)
        for point in polygon:
            inward = (center[0] - point[0], center[1] - point[1])
            length = math.hypot(*inward)
            if length > 1e-9:
                candidates.append((
                    point[0] + inward[0] * min(inward_offset / length, 1.0),
                    point[1] + inward[1] * min(inward_offset / length, 1.0),
                ))
        for first, second in zip(polygon, polygon[1:] + polygon[:1]):
            midpoint = ((first[0] + second[0]) / 2.0,
                        (first[1] + second[1]) / 2.0)
            inward = (center[0] - midpoint[0], center[1] - midpoint[1])
            length = math.hypot(*inward)
            if length > 1e-9:
                candidates.append((
                    midpoint[0] + inward[0] * min(inward_offset / length, 1.0),
                    midpoint[1] + inward[1] * min(inward_offset / length, 1.0),
                ))

    for bridge in payload.get("bridges", []):
        line = bridge.get("centerline_utm", [])
        candidates.extend(tuple(point[:2]) for point in line)
        candidates.extend(
            ((first[0] + second[0]) / 2.0, (first[1] + second[1]) / 2.0)
            for first, second in zip(line, line[1:])
        )
        pads = _bridge_turn_pads(bridge, payload)
        if pads is not None:
            _pad_radius, centers = pads
            candidates.extend(
                (float(center[0]), float(center[1])) for center in centers
            )

    candidates = sorted(
        candidates,
        key=lambda candidate: min(
            math.dist(candidate, start), math.dist(candidate, end)
        ),
    )[:24]
    nodes = [start, end]
    for candidate in candidates:
        if (all(math.isfinite(value) for value in candidate)
                and point_allowed_with_clearance(candidate, payload, clearance_m)
                and all(math.dist(candidate, node) > 0.01 for node in nodes)):
            nodes.append(candidate)

    distances = [math.inf] * len(nodes)
    previous = [None] * len(nodes)
    visited = set()
    distances[0] = 0.0
    while len(visited) < len(nodes):
        if deadline is not None and time.monotonic() > deadline:
            return None
        current = min(
            (index for index in range(len(nodes)) if index not in visited),
            key=distances.__getitem__,
        )
        if not math.isfinite(distances[current]) or current == 1:
            break
        visited.add(current)
        for neighbor, point in enumerate(nodes):
            if neighbor == current or neighbor in visited:
                continue
            if (not segment_allowed_by_payload(nodes[current], point, payload)
                    or not _segment_has_clearance(
                        nodes[current], point, payload, clearance_m,
                        deadline=deadline,
                    )):
                continue
            candidate_distance = distances[current] + math.dist(nodes[current], point)
            if candidate_distance < distances[neighbor]:
                distances[neighbor] = candidate_distance
                previous[neighbor] = current

    if not math.isfinite(distances[1]):
        return None
    path_indices = [1]
    while path_indices[-1] != 0:
        parent = previous[path_indices[-1]]
        if parent is None:
            return None
        path_indices.append(parent)
    return [nodes[index] for index in reversed(path_indices)]


def _segment_has_clearance(
    start: Point, end: Point, payload: dict, clearance_m: float,
    deadline: float | None = None, budget_sec: float | None = None,
) -> bool:
    if budget_sec is not None:
        local_deadline = time.monotonic() + max(0.0, float(budget_sec))
        deadline = local_deadline if deadline is None else min(
            deadline, local_deadline
        )
    distance = math.dist(start, end)
    sample_spacing = 0.02
    sample_count = max(1, math.ceil(distance / sample_spacing))
    sample_clearance = clearance_m + sample_spacing / 2.0
    for index in range(sample_count + 1):
        if (deadline is not None and index % 64 == 0
                and time.monotonic() > deadline):
            return False
        point = (
            start[0] + (end[0] - start[0]) * index / sample_count,
            start[1] + (end[1] - start[1]) * index / sample_count,
        )
        if _point_has_union_clearance(point, payload, sample_clearance):
            continue
        return False
    return True


def _point_has_union_clearance(
    point: Point, payload: dict, clearance_m: float
) -> bool:
    if clearance_m <= 0.0:
        return point_allowed_by_payload(point, payload)
    if not point_allowed_by_payload(point, payload):
        return False
    radius = clearance_m + 0.01
    for index in range(32):
        angle = 2.0 * math.pi * index / 32
        edge = (
            point[0] + radius * math.cos(angle),
            point[1] + radius * math.sin(angle),
        )
        if not point_allowed_by_payload(edge, payload):
            return False
    return True


def segment_allowed_with_clearance(
    start: Point, end: Point, payload: dict, clearance_m: float,
    deadline: float | None = None, budget_sec: float | None = None,
) -> bool:
    return (
        segment_allowed_by_payload(start, end, payload)
        and _segment_has_clearance(
            start, end, payload, clearance_m, deadline=deadline,
            budget_sec=budget_sec,
        )
    )


def segment_recovery_candidates(
    point: Point,
    segment_start: Point,
    segment_end: Point,
    margin_m: float,
    step_m: float = 0.15,
    max_candidates: int = 9,
) -> list[Point]:
    """Return nearest-first safe-point candidates along a calibrated segment.

    The current position is projected onto the segment and clamped so the
    candidate stays at least ``margin_m`` inside both ends. Additional points
    are generated along the segment to escape a local corridor edge without
    building a visibility graph.
    """
    direction = (
        segment_end[0] - segment_start[0],
        segment_end[1] - segment_start[1],
    )
    length = math.hypot(*direction)
    if length < 1e-6 or not math.isfinite(length):
        return []
    if not math.isfinite(margin_m) or margin_m < 0.0:
        return []
    margin = min(float(margin_m), length / 2.0)
    unit = (direction[0] / length, direction[1] / length)
    along = (
        (point[0] - segment_start[0]) * unit[0]
        + (point[1] - segment_start[1]) * unit[1]
    )
    if not math.isfinite(along):
        return []
    base = min(max(along, margin), length - margin)
    step = max(0.05, float(step_m))
    positions = [base]
    offset = step
    while offset <= length and len(positions) < max_candidates:
        for value in (base - offset, base + offset):
            if margin - 1e-9 <= value <= length - margin + 1e-9:
                if all(abs(value - existing) > 1e-6 for existing in positions):
                    positions.append(value)
        offset += step
    candidates = [
        (segment_start[0] + unit[0] * value, segment_start[1] + unit[1] * value)
        for value in positions
    ]
    candidates.sort(key=lambda candidate: math.hypot(
        candidate[0] - point[0], candidate[1] - point[1]
    ))
    return candidates


def utm_to_latlon(point: Point, utm_zone: Sequence[object]) -> tuple[float, float]:
    """Convert WGS84 UTM easting/northing to latitude/longitude degrees."""
    if len(utm_zone) < 2:
        raise ValueError("UTM zone requires a number and hemisphere")
    zone_number = int(utm_zone[0])
    zone_letter = str(utm_zone[1]).upper()
    if not 1 <= zone_number <= 60 or zone_letter < "C" or zone_letter > "X":
        raise ValueError("invalid UTM zone")
    northern_hemisphere = zone_letter >= "N"

    easting, northing = map(float, point)
    if not math.isfinite(easting) or not math.isfinite(northing):
        raise ValueError("UTM coordinates must be finite")
    semi_major = 6378137.0
    eccentricity_squared = 0.0066943799901413165
    second_eccentricity_squared = eccentricity_squared / (1.0 - eccentricity_squared)
    scale = 0.9996
    x = easting - 500000.0
    y = northing - (0.0 if northern_hemisphere else 10000000.0)
    meridional_arc = y / scale
    mu = meridional_arc / (
        semi_major * (1.0 - eccentricity_squared / 4.0
                      - 3.0 * eccentricity_squared ** 2 / 64.0
                      - 5.0 * eccentricity_squared ** 3 / 256.0)
    )
    e1 = (1.0 - math.sqrt(1.0 - eccentricity_squared)) / (
        1.0 + math.sqrt(1.0 - eccentricity_squared)
    )
    footprint = (
        mu
        + (3.0 * e1 / 2.0 - 27.0 * e1 ** 3 / 32.0) * math.sin(2.0 * mu)
        + (21.0 * e1 ** 2 / 16.0 - 55.0 * e1 ** 4 / 32.0) * math.sin(4.0 * mu)
        + (151.0 * e1 ** 3 / 96.0) * math.sin(6.0 * mu)
        + (1097.0 * e1 ** 4 / 512.0) * math.sin(8.0 * mu)
    )
    sin_footprint = math.sin(footprint)
    cos_footprint = math.cos(footprint)
    tangent = math.tan(footprint)
    prime_vertical = semi_major / math.sqrt(
        1.0 - eccentricity_squared * sin_footprint ** 2
    )
    meridian_radius = semi_major * (1.0 - eccentricity_squared) / (
        1.0 - eccentricity_squared * sin_footprint ** 2
    ) ** 1.5
    tangent_squared = tangent ** 2
    c1 = second_eccentricity_squared * cos_footprint ** 2
    d = x / (prime_vertical * scale)
    latitude = footprint - (prime_vertical * tangent / meridian_radius) * (
        d ** 2 / 2.0
        - (5.0 + 3.0 * tangent_squared + 10.0 * c1
           - 4.0 * c1 ** 2 - 9.0 * second_eccentricity_squared) * d ** 4 / 24.0
        + (61.0 + 90.0 * tangent_squared + 298.0 * c1
           + 45.0 * tangent_squared ** 2 - 252.0 * second_eccentricity_squared
           - 3.0 * c1 ** 2) * d ** 6 / 720.0
    )
    longitude = math.radians((zone_number - 1) * 6 - 180 + 3) + (
        d - (1.0 + 2.0 * tangent_squared + c1) * d ** 3 / 6.0
        + (5.0 - 2.0 * c1 + 28.0 * tangent_squared - 3.0 * c1 ** 2
           + 8.0 * second_eccentricity_squared
           + 24.0 * tangent_squared ** 2) * d ** 5 / 120.0
    ) / cos_footprint
    return math.degrees(latitude), math.degrees(longitude)
