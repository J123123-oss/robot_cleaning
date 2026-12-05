import ast
import multiprocessing
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from rtk_nav.geofence_planner_worker import (
    compute_recovery_plan,
    evaluate_post_calib_recovery,
)


PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE_PATH = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"


def _rectangle(x0, x1, y0, y1):
    return {
        "boundary_utm": [
            (x0, y0),
            (x1, y0),
            (x1, y1),
            (x0, y1),
        ]
    }


def test_worker_returns_direct_safe_path_without_intermediate_nodes():
    payload = {"areas": [_rectangle(0.0, 10.0, 0.0, 10.0)], "bridges": []}

    result = compute_recovery_plan({
        "start": (1.0, 5.0),
        "target": (9.0, 5.0),
        "route_payload": payload,
        "safety_payload": payload,
        "clearance_m": 0.15,
        "bridge_reentry_max_dist": 1.5,
    })

    assert result["status"] == "ready"
    assert result["path"] == [(1.0, 5.0), (9.0, 5.0)]


def test_worker_rejects_path_when_no_safe_route_exists():
    payload = {"areas": [_rectangle(0.0, 1.0, 0.0, 1.0)], "bridges": []}

    result = compute_recovery_plan({
        "start": (0.5, 0.5),
        "target": (3.0, 3.0),
        "route_payload": payload,
        "safety_payload": payload,
        "clearance_m": 0.15,
        "bridge_reentry_max_dist": 1.5,
    })

    assert result["status"] == "blocked"
    assert result["path"] is None


def test_worker_exits_bridge_along_centerline_before_joining_target():
    payload = {
        "areas": [_rectangle(0.0, 10.0, 4.0, 7.0)],
        "bridges": [{
            "name": "bridge-test",
            "centerline_utm": [[-5.0, 5.0], [0.0, 5.0]],
            "expansion_radius_m": 0.3,
        }],
        "bridge_expansion_radius_m": 0.3,
    }

    result = compute_recovery_plan({
        "start": (-4.0, 5.2),
        "target": (5.0, 5.9),
        "route_payload": payload,
        "safety_payload": payload,
        "clearance_m": 0.15,
        "bridge_start_clearance_m": 0.05,
        "bridge_reentry_max_dist": 1.5,
    })

    assert result["status"] == "ready"
    assert result["path"][0] == (-4.0, 5.2)
    assert (-4.0, 5.0) in result["path"]
    assert result["path"][-1] == (5.0, 5.9)
    assert result["path"].index((-4.0, 5.0)) < result["path"].index((0.0, 5.0))


def test_worker_returns_timeout_instead_of_blocking_navigation():
    payload = {"areas": [_rectangle(0.0, 10.0, 0.0, 10.0)], "bridges": []}
    started = time.monotonic()

    result = compute_recovery_plan({
        "start": (1.0, 5.0),
        "target": (9.0, 5.0),
        "route_payload": payload,
        "safety_payload": payload,
        "clearance_m": 0.15,
        "bridge_reentry_max_dist": 1.5,
        "budget_sec": 0.0,
    })

    assert time.monotonic() - started < 1.0
    assert result["status"] == "blocked"
    assert result["timeout"] is True


def test_worker_selects_limited_post_calibration_candidate():
    payload = {"areas": [_rectangle(0.0, 10.0, 0.0, 10.0)], "bridges": []}

    result = evaluate_post_calib_recovery({
        "start": (5.0, 5.0),
        "full_end": (11.0, 5.0),
        "payload": payload,
        "clearance_m": 0.15,
        "candidate_enabled": True,
        "candidates": [
            {
                "end": (9.0, 5.0),
                "bearing": 90.0,
                "correction": -5.0,
                "lookahead": 0.5,
            }
        ],
    })

    assert result == {
        "status": "limited",
        "bearing": 90.0,
        "correction": -5.0,
        "lookahead": 0.5,
    }


def test_worker_runs_in_spawned_process():
    payload = {"areas": [_rectangle(0.0, 10.0, 0.0, 10.0)], "bridges": []}
    context = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=1, mp_context=context) as executor:
        result = executor.submit(
            compute_recovery_plan,
            {
                "start": (1.0, 5.0),
                "target": (9.0, 5.0),
                "route_payload": payload,
                "safety_payload": payload,
                "clearance_m": 0.15,
                "bridge_reentry_max_dist": 1.5,
            },
        ).result(timeout=10.0)

    assert result["status"] == "ready"


def test_navigation_generator_uses_nonblocking_recovery_planner():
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
        and item.name == "multi_waypoint_nav_generator"
    )
    source = ast.unparse(method)

    assert "_service_geofence_recovery_plan" in source
    assert "'pending'" in source
    assert "yield (0.0, 0.0)" in source
