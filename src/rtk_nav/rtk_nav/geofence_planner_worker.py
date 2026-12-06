"""CPU-bound electronic-fence planning helpers for the navigation worker process."""

import time

from rtk_nav.geofence_geometry import segment_allowed_with_clearance

# 单次候选路径评估的时间上限；超时返回 blocked，避免导航定时器等待。
RECOVERY_PLAN_BUDGET_SEC = 2.0


def evaluate_post_calib_recovery(request):
    """Check the full lookahead and limited bridge candidates off the ROS thread."""
    payload = request.get("payload") or {}
    start = tuple(request["start"])
    clearance = float(request.get("clearance_m", 0.0))
    full_end = tuple(request["full_end"])
    budget = float(request.get("budget_sec", RECOVERY_PLAN_BUDGET_SEC))
    deadline = time.monotonic() + max(0.0, budget)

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
