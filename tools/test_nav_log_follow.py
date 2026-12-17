from base64 import b64decode
from contextlib import closing
import time

from nav_log_follow import follow
from plot_nav_log import Projector
from serve_nav_preview import coordinates


def test_live_points_include_body_heading_even_when_paused_or_reversing():
    block = (
        "[1796458410] [状态快照] AUTO_CLEANING/PAUSE(geofence_stop) "
        "pos=111.47,35.68 yaw=-86.6 tilt=1/2\n"
        "[1796458411] [底盘心跳] AUTO_CLEANING/WAYPOINT_MOVE "
        "pos=111.47,35.68 yaw=0 v=0\n"
        "[1796458412] [导航心跳] state=WAYPOINT_MOVE pos=(111.47,35.68) "
        "hdg_err=-0.2° path_dir=-91.5° imu=+88.5° cmd=(20,-20)\n"
    )
    points = coordinates(block.encode(), Projector(None))
    assert [point[3:] for point in points] == [
        ["pause", "geofence_stop", -86.6],
        ["sample", "", 0.0],
        ["sample", "", 88.5],
    ]


def test_live_points_keep_position_without_guessing_missing_heading():
    block = (
        "[1796458410] [导航心跳] state=PAUSE pos=(111.47,35.68) path_dir=+35.0°\n"
        "[1796458411] [底盘心跳] ENABLE/IDLE pos=111.47,35.68 yaw=-\n"
        "[1796458412] [状态快照] ENABLE/IDLE pos=111.47,35.68 yaw=nan\n"
    )
    points = coordinates(block.encode(), Projector(None))
    assert [point[3:] for point in points] == [
        ["pause", "", None],
        ["sample", "", None],
        ["sample", "", None],
    ]


def test_resume_across_numbered_parts_and_midnight(tmp_path):
    first = tmp_path / "run20261215.9.log"
    first.write_bytes(b"old\n")
    with closing(follow(tmp_path, ("", 0))) as initial:
        assert next(initial) == [first.name, 4, ""]
    with first.open("ab") as stream:
        stream.write(b"late\n")
    (tmp_path / "run20261215.10.log").write_bytes(b"part\n")
    (tmp_path / "run20261216.log").write_bytes(b"day\n")
    with closing(follow(tmp_path, (first.name, 4))) as resumed:
        assert [b64decode(next(resumed)[2]) for _ in range(3)] == [
            b"late\n", b"part\n", b"day\n"
        ]


def test_follower_delivers_new_lines_without_batch_delay(tmp_path, monkeypatch):
    import nav_log_follow

    path = tmp_path / "run20261215.9.log"
    path.write_bytes(b"old\n")
    monkeypatch.setattr(nav_log_follow.time, "sleep", lambda _: None)
    with closing(follow(tmp_path, (path.name, path.stat().st_size))) as stream:
        next(stream)
        start = time.monotonic()
        path.open("ab").write(b"new\n")
        assert b64decode(next(stream)[2]) == b"new\n"
        assert time.monotonic() - start < 0.25


def test_follower_does_not_publish_partial_lines(tmp_path, monkeypatch):
    import nav_log_follow

    path = tmp_path / "run20261215.9.log"
    path.write_bytes(b"old\n")
    monkeypatch.setattr(nav_log_follow.time, "sleep", lambda _: None)
    with closing(follow(tmp_path, (path.name, path.stat().st_size))) as stream:
        next(stream)
        path.open("ab").write(b"partial")
        next(stream)
        path.open("ab").write(b" line\n")
        assert b64decode(next(stream)[2]) == b"partial line\n"
