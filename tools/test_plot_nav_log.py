import json
import socket
import sys
import threading
from pathlib import Path
from unittest.mock import patch

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))
sys.path.insert(0, str(TOOLS_DIR.parent / "src" / "rtk_nav" / "rtk_nav"))

import plot_nav_log  # noqa: E402
import serve_nav_preview  # noqa: E402
import nav_mqtt_follow  # noqa: E402


def _write_fixture(tmp_path):
    fence = {
        "version": 1,
        "expansion_radius_m": 0.6,
        "area_expansion_radius_m": 0.6,
        "bridge_expansion_radius_m": 0.45,
        "bridge_turn_pad_radius_m": 0.45,
        "utm_zone": [49, "S"],
        "areas": [
            {
                "name": "test-area",
                "boundary_utm": [
                    [542600.0, 3948930.0],
                    [542610.0, 3948930.0],
                    [542610.0, 3948940.0],
                    [542600.0, 3948940.0],
                ],
            }
        ],
        "bridges": [
            {
                "name": "bridge-4-6-end",
                "from_area": "bridge-4-6-end",
                "to_area": "bridge-4-6-end",
                "centerline_utm": [[542609.0, 3948934.0], [542609.6, 3948938.5]],
                "expansion_radius_m": 0.3,
                "turn_pad_radius_m": 0.45,
                "turn_pads_utm": [[542609.0, 3948934.0], [542609.6, 3948938.5]],
                "corridors_utm": [],
            }
        ],
    }
    fence_path = tmp_path / "test.fence.json"
    fence_path.write_text(json.dumps(fence), encoding="utf-8")
    route_path = tmp_path / "test.txt"
    route_path.write_text(
        "序号,经度,纬度,航向角(度)\n"
        "1,111.47088784,35.68338189,6.12\n"
        "2,111.47089444,35.68343185,264.18\n",
        encoding="utf-8",
    )
    log_path = tmp_path / "run.log"
    log_path.write_text(
        "\n".join([
            "[motor_control-2] [INFO] [1796458410.000000000] [motor_control_node]: "
            "[状态快照] AUTO_CLEANING/PAUSE(geofence_stop) bat=50%/50V pos=111.4708872,35.6834199 yaw=-86.6",
            "[rtk_nav-6] [INFO] [1796458412.000000000] [rtk_nav]: "
            "[导航心跳] state=PAUSE wp=4/22 dist=1.0m pos=(111.4708872,35.6834199) pause=geofence_stop",
            "[motor_control-2] [WARN] [1796458414.000000000] [motor_control_node]: "
            "[RTKNavStatus] 自动恢复暂停: geofence_stop，保持AUTO_CLEANING并输出零速度",
            "[motor_control-2] [INFO] [1796458445.000000000] [motor_control_node]: "
            "[状态快照] AUTO_CLEANING/PAUSE(geofence_stop) bat=50%/50V pos=111.4708872,35.6834199 yaw=-86.6",
            "[motor_control-2] [INFO] [1796458448.000000000] [motor_control_node]: "
            "[状态快照] AUTO_CLEANING/WAYPOINT_MOVE bat=50%/50V pos=111.47089444,35.68343185 yaw=-88.0",
            "[rtk_nav-6] [ERROR] [1796458450.000000000] [rtk_nav]: "
            "[电子围栏] 保持AUTO并上报故障码: 1024",
            "[rtk_nav-6] [WARN] [1796458452.000000000] [rtk_nav]: "
            "[电子围栏] 新可信定位在允许区域外：sample=1, car_center=(111.47088934,35.68341984)，先停车复核",
        ]) + "\n",
        encoding="utf-8",
    )
    return log_path, fence_path, route_path


def test_pause_episodes_merge_across_sparse_samples():
    samples = [
        plot_nav_log.Sample(t=0.0, lon=111.47, lat=35.68, state="AUTO_CLEANING", sub="PAUSE", reason="geofence_stop"),
        plot_nav_log.Sample(t=30.0, lon=111.47, lat=35.68, state="AUTO_CLEANING", sub="PAUSE", reason="auto_heading_gate"),
        plot_nav_log.Sample(t=60.0, lon=111.47, lat=35.68, state="AUTO_CLEANING", sub="WAYPOINT_MOVE"),
        plot_nav_log.Sample(t=90.0, lon=111.47, lat=35.68, state="AUTO_CLEANING", sub="PAUSE", reason="rtk_timeout"),
    ]
    parsed = plot_nav_log.ParsedLog(samples=samples)
    pauses = plot_nav_log.build_pauses(parsed)
    assert len(pauses) == 2
    assert pauses[0].reason == "geofence_stop"
    assert pauses[0].reasons == ["geofence_stop", "auto_heading_gate"]
    assert pauses[1].reason == "rtk_timeout"


def test_generate_html_contains_track_fence_and_pauses(tmp_path):
    log_path, fence_path, route_path = _write_fixture(tmp_path)
    output = tmp_path / "track.html"
    code = plot_nav_log.main([
        "--log", str(log_path),
        "--fence", str(fence_path),
        "--route", str(route_path),
        "--output", str(output),
    ])
    assert code == 0
    html = output.read_text(encoding="utf-8")
    assert "geofence_stop" in html
    assert "1024" in html
    assert "bridge-4-6-end" in html
    assert '"pad_radius":0.45' in html
    assert "完整轨迹（含心跳采样）" in html
    assert "定位到完整轨迹" in html
    assert 'id="show-full-track"' in html
    assert 'id="pause-search"' in html
    assert 'id="sidebar-toggle"' in html
    assert 'id="opacity"' not in html
    assert 'maxZoom:12' in html
    assert '"full_track"' in html


def test_live_coordinates_render_before_browser_storage_finishes():
    handler = plot_nav_log.HTML_TEMPLATE.split("function connectLive(){", 1)[1].split(
        "\n}\n\nfunction stopLive()", 1
    )[0]
    assert handler.index("drawLivePoints(points)") < handler.index(
        "liveStore.transaction(['points', 'cursor'], 'readwrite')"
    )


def test_mqtt_status_becomes_live_map_point_with_route_and_heading():
    projector = plot_nav_log.Projector(None)
    points, route = serve_nav_preview.mqtt_coordinates(
        '{"current_lon":111.4708872,"current_lat":35.6834199,'
        '"imu_yaw":275.9,"route_id":"009-3Bay-N"}',
        projector,
    )
    assert route == "009-3Bay-N"
    assert points[0][3:] == ["route", "009-3Bay-N"]
    assert points[1][3:] == ["sample", "", 275.9]
    assert abs(points[1][1] - 542600) < 100


def test_mqtt_status_rejects_invalid_position():
    points, route = serve_nav_preview.mqtt_coordinates(
        '{"current_lon":null,"current_lat":35.6,"route_id":"bad"}',
        plot_nav_log.Projector(None),
        "existing-route",
    )
    assert points == []
    assert route == "existing-route"


def test_mqtt_message_event_becomes_live_map_points():
    payload = ('{"current_lon":111.4708872,"current_lat":35.6834199,'
               '"imu_yaw":275.9,"route_id":"009-3Bay-N"}')
    lines = [
        (json.dumps({"event": "starting"}) + "\n").encode(),
        (json.dumps({"event": "message", "payload": payload}) + "\n").encode(),
    ]
    events = list(serve_nav_preview.live_events(lines, plot_nav_log.Projector(None)))
    assert events[0][0] == "status"
    assert events[1][0] == "points"
    assert events[1][1][0][3:] == ["route", "009-3Bay-N"]
    assert events[1][1][1][3:] == ["sample", "", 275.9]


def test_sse_disconnect_stops_follow_process():
    class Proc:
        killed = False

        def poll(self):
            return 0 if self.killed else None

        def kill(self):
            self.killed = True

    connection, browser = socket.socketpair()
    try:
        proc = Proc()
        watcher = threading.Thread(
            target=serve_nav_preview.stop_when_client_leaves,
            args=(connection, proc),
        )
        watcher.start()
        browser.close()
        watcher.join(5)
        assert not watcher.is_alive(), "浏览器断开后应结束 SSE 会话"
        assert proc.killed
    finally:
        connection.close()


def test_mqtt_worker_reads_ros_parameters_with_one_cli_call():
    dump = '''/mqtt:\n  ros__parameters:\n    broker: broker.example\n    port: 1883\n    topic_status: robot/QUWO_Fuyu/status\n'''
    with patch.object(nav_mqtt_follow.subprocess, "check_output", return_value=dump) as call:
        parameters = nav_mqtt_follow.ros_parameters()
    call.assert_called_once_with(
        ["ros2", "param", "dump", "/mqtt"],
        stderr=nav_mqtt_follow.subprocess.DEVNULL,
        text=True,
        timeout=8,
    )
    assert parameters["topic_status"] == "robot/QUWO_Fuyu/status"


def test_multi_log_route_and_date_filters(tmp_path):
    logs = []
    for route_id, epoch, lon in (
        ("route-a", 1796458410.0, 111.4708872),
        ("route-b", 1796372010.0, 111.4709000),
    ):
        route_file = tmp_path / f"{route_id}.txt"
        route_file.write_text(
            f"1,{lon},{35.6834199},90\n", encoding="utf-8"
        )
        log_path = tmp_path / f"{route_id}.log"
        log_path.write_text(
            f"[rtk_nav-6] [INFO] [{epoch:.9f}] [rtk_nav]: "
            f"[RTKNav] 成功加载路径文件: {route_file}, 共 1 个航点（第一个航点已就绪）\n"
            f"[motor_control-2] [INFO] [{epoch + 2:.9f}] [motor_control_node]: "
            f"[状态快照] AUTO_CLEANING/WAYPOINT_MOVE bat=50%/50V "
            f"pos={lon},{35.6834199} route={route_id}:area#-\n",
            encoding="utf-8",
        )
        logs.append(log_path)

    output = tmp_path / "multi.html"
    code = plot_nav_log.main([
        "--log", *[str(path) for path in logs],
        "--output", str(output),
    ])
    assert code == 0
    html = output.read_text(encoding="utf-8")
    assert "route-a" in html
    assert "route-b" in html
    assert plot_nav_log.format_date(1796458410.0) in html
    assert plot_nav_log.format_date(1796372010.0) in html
    assert 'id="date-filters"' in html
    assert 'id="route-filters"' in html


def test_auto_detect_fence_and_route_from_log(tmp_path):
    log_path, fence_path, route_path = _write_fixture(tmp_path)
    log_text = log_path.read_text(encoding="utf-8")
    log_text = (
        f"[rtk_nav-6] [INFO] [1796458408.000000000] [rtk_nav]: "
        f"[电子围栏] 已加载 {fence_path}: areas=1, bridges=1\n"
        f"[rtk_nav-6] [INFO] [1796458408.100000000] [rtk_nav]: "
        f"成功加载路径文件: {route_path}, 共 2 个航点（第一个航点已就绪）\n"
        + log_text
    )
    log_path.write_text(log_text, encoding="utf-8")
    output = tmp_path / "auto.html"
    code = plot_nav_log.main(["--log", str(log_path), "--output", str(output)])
    assert code == 0
    html = output.read_text(encoding="utf-8")
    assert fence_path.name in html
    assert route_path.name in html
