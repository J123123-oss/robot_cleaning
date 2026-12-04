"""CPU-bound electronic-fence planning helpers for the navigation worker process."""

import math

from rtk_nav.geofence_geometry import find_safe_path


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


def compute_recovery_plan(request):
    """Compute one complete waypoint recovery plan outside the ROS executor."""
    start = tuple(request["start"])
    target = tuple(request["target"])
    route_payload = request.get("route_payload") or {}
    safety_payload = request.get("safety_payload") or route_payload
    clearance = float(request.get("clearance_m", 0.0))
    max_bridge_distance = float(request.get("bridge_reentry_max_dist", 1.5))

    path = find_safe_path(start, target, route_payload, clearance_m=clearance)
    if path:
        return {"status": "ready", "path": path}

    bridge_point = _nearest_bridge_recovery_target(
        start, safety_payload, max_bridge_distance
    )
    if bridge_point is None:
        return {"status": "blocked", "path": None}

    bridge_path = find_safe_path(
        start, bridge_point, safety_payload, clearance_m=clearance
    )
    target_path = find_safe_path(
        bridge_point, target, safety_payload, clearance_m=clearance
    )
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
    if find_safe_path is None:
        return {"status": "blocked"}

    from rtk_nav.geofence_geometry import segment_allowed_with_clearance

    if segment_allowed_with_clearance(start, full_end, payload, clearance):
        return {"status": "full"}
    if not request.get("candidate_enabled", True):
        return {"status": "blocked"}
    for candidate in request.get("candidates", []):
        if segment_allowed_with_clearance(
            start,
            tuple(candidate["end"]),
            payload,
            clearance,
        ):
            return {
                "status": "limited",
                "bearing": float(candidate["bearing"]),
                "correction": float(candidate["correction"]),
                "lookahead": float(candidate["lookahead"]),
            }
    return {"status": "blocked"}
