"""CPU-bound electronic-fence planning helpers for the navigation worker process."""

import math
import time

from rtk_nav.geofence_geometry import (
    find_safe_path,
    segment_allowed_with_clearance,
)

# 起点允许比桥架中心线多出该容差，覆盖回边后车体中心的小幅偏移。
BRIDGE_EXIT_CORRIDOR_TOLERANCE_M = 0.05
# 单次候选路径规划的时间上限；密集围栏下宁可快速返回 blocked，
# 避免导航在 MOVE 状态静默等待数十秒。
RECOVERY_PLAN_BUDGET_SEC = 2.0


def _nearest_bridge_recovery_target(point, payload, max_distance):
    best = None
    for bridge in (payload or {}).get("bridges", []):
        centerline = bridge.get("centerline_utm", [])
        for start, end in zip(centerline, centerline[1:]):
            dx = end[0] - start[0]
            dy = end[1] - start[1]
            length_squared = dx * dx + dy * dy
            if length_squared <= 1e-12:
                continue
            ratio = max(
                0.0,
                min(
                    1.0,
                    (
                        (point[0] - start[0]) * dx
                        + (point[1] - start[1]) * dy
                    )
                    / length_squared,
                ),
            )
            projection = (
                start[0] + ratio * dx,
                start[1] + ratio * dy,
            )
            distance = math.hypot(
                point[0] - projection[0], point[1] - projection[1]
            )
            if best is None or distance < best[0]:
                best = (distance, projection)
    if best is None or best[0] > max_distance:
        return None
    return best[1]


def _project_on_centerline(point, centerline):
    """Return (projection, segment_index, distance) on the closest segment."""
    best = None
    for index, (start, end) in enumerate(zip(centerline, centerline[1:])):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length_squared = dx * dx + dy * dy
        if length_squared <= 1e-12:
            continue
        ratio = max(
            0.0,
            min(
                1.0,
                (
                    (point[0] - start[0]) * dx
                    + (point[1] - start[1]) * dy
                )
                / length_squared,
            ),
        )
        projection = (start[0] + ratio * dx, start[1] + ratio * dy)
        distance = math.hypot(
            point[0] - projection[0], point[1] - projection[1]
        )
        if best is None or distance < best[2]:
            best = (projection, index, distance)
    return best


def _path_length(path):
    return sum(
        math.dist(first, second) for first, second in zip(path, path[1:])
    )


def _bridge_centerline_exit_paths(
    start, target, payload, clearance_m, start_clearance_m, deadline
):
    """Traverse a surveyed bridge centerline to an exit before joining the target.

    A direct segment check can fail when the vehicle stopped near a bridge
    junction and the straight line to the waypoint grazes the corridor edge.
    Walking the calibrated centerline first keeps the whole recovery inside the
    surveyed corridor; both exit directions are tried and the shortest safe
    candidate is kept. The first lateral leg may use the bridge confirmation
    clearance because the recovery confirmation allows the vehicle center to
    sit near the corridor edge; following the calibrated centerline from there
    is still safe.
    """
    candidates = []
    for bridge in (payload or {}).get("bridges", []):
        if time.monotonic() > deadline:
            break
        centerline = [tuple(point) for point in bridge.get("centerline_utm", [])]
        if len(centerline) < 2:
            continue
        projected = _project_on_centerline(start, centerline)
        if projected is None:
            continue
        projection, segment_index, distance = projected
        radius = float(bridge.get(
            "expansion_radius_m",
            payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
        ))
        if distance > radius + BRIDGE_EXIT_CORRIDOR_TOLERANCE_M:
            continue
        exits = (
            [projection, *centerline[segment_index + 1:]],
            [projection, *reversed(centerline[:segment_index + 1])],
        )
        for exit_points in exits:
            path = [start]
            for point in exit_points:
                if math.dist(path[-1], point) <= 1e-6:
                    continue
                leg_clearance = (
                    start_clearance_m if len(path) == 1 else clearance_m
                )
                if not segment_allowed_with_clearance(
                    path[-1], point, payload, leg_clearance, deadline=deadline
                ):
                    path = None
                    break
                path.append(point)
            if not path or len(path) < 2:
                continue
            tail = find_safe_path(
                path[-1], target, payload, clearance_m, deadline=deadline
            )
            if tail is None:
                continue
            candidates.append(path[:-1] + tail)
    return candidates


def compute_recovery_plan(request):
    """Compute one complete waypoint recovery plan outside the ROS executor."""
    start = tuple(request["start"])
    target = tuple(request["target"])
    route_payload = request.get("route_payload") or {}
    safety_payload = request.get("safety_payload") or route_payload
    clearance = float(request.get("clearance_m", 0.0))
    start_clearance = float(
        request.get("bridge_start_clearance_m", clearance)
    )
    max_bridge_distance = float(request.get("bridge_reentry_max_dist", 1.5))
    budget = float(request.get("budget_sec", RECOVERY_PLAN_BUDGET_SEC))
    deadline = time.monotonic() + max(0.0, budget)

    # 起点位于桥架走廊时，优先沿中心线退出到端点，再接入普通航点；
    # 不能只检查“当前位置→航点”的整段直线后直接放弃。
    exit_paths = _bridge_centerline_exit_paths(
        start, target, safety_payload, clearance, start_clearance, deadline
    )
    if exit_paths:
        return {
            "status": "ready",
            "path": min(exit_paths, key=_path_length),
        }
    if time.monotonic() > deadline:
        return {"status": "blocked", "path": None, "timeout": True}

    path = find_safe_path(
        start, target, route_payload, clearance_m=clearance, deadline=deadline
    )
    if path:
        return {"status": "ready", "path": path}
    if time.monotonic() > deadline:
        return {"status": "blocked", "path": None, "timeout": True}

    bridge_point = _nearest_bridge_recovery_target(
        start, safety_payload, max_bridge_distance
    )
    if bridge_point is None:
        return {"status": "blocked", "path": None}

    bridge_path = find_safe_path(
        start, bridge_point, safety_payload, clearance_m=clearance,
        deadline=deadline,
    )
    target_path = find_safe_path(
        bridge_point, target, safety_payload, clearance_m=clearance,
        deadline=deadline,
    )
    if time.monotonic() > deadline:
        return {"status": "blocked", "path": None, "timeout": True}
    if not bridge_path or not target_path:
        return {"status": "blocked", "path": None}
    return {
        "status": "ready",
        "path": bridge_path[:-1] + target_path,
    }


def evaluate_post_calib_recovery(request):
    """Check the full lookahead and limited bridge candidates off the ROS thread."""
    payload = request.get("payload") or {}
    start = tuple(request["start"])
    clearance = float(request.get("clearance_m", 0.0))
    full_end = tuple(request["full_end"])
    budget = float(request.get("budget_sec", RECOVERY_PLAN_BUDGET_SEC))
    deadline = time.monotonic() + max(0.0, budget)
    if find_safe_path is None:
        return {"status": "blocked"}

    if segment_allowed_with_clearance(
        start, full_end, payload, clearance, deadline=deadline
    ):
        return {"status": "full"}
    if not request.get("candidate_enabled", True):
        return {"status": "blocked"}
    for candidate in request.get("candidates", []):
        if time.monotonic() > deadline:
            return {"status": "blocked", "timeout": True}
        if segment_allowed_with_clearance(
            start,
            tuple(candidate["end"]),
            payload,
            clearance,
            deadline=deadline,
        ):
            return {
                "status": "limited",
                "bearing": float(candidate["bearing"]),
                "correction": float(candidate["correction"]),
                "lookahead": float(candidate["lookahead"]),
            }
    if time.monotonic() > deadline:
        return {"status": "blocked", "timeout": True}
    return {"status": "blocked"}
