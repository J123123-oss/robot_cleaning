import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from rtk_nav.geofence_planner_worker import evaluate_post_calib_recovery


def _rectangle(x0, x1, y0, y1):
    return {
        "boundary_utm": [
            (x0, y0),
            (x1, y0),
            (x1, y1),
            (x0, y1),
        ]
    }


def test_worker_accepts_full_post_calibration_lookahead():
    payload = {"areas": [_rectangle(0.0, 10.0, 0.0, 10.0)], "bridges": []}

    result = evaluate_post_calib_recovery({
        "start": (5.0, 5.0),
        "full_end": (9.0, 5.0),
        "payload": payload,
        "clearance_m": 0.15,
        "candidate_enabled": True,
        "candidates": [],
    })

    assert result == {"status": "full"}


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
