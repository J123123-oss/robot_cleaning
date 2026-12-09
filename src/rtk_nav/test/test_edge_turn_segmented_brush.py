"""围栏边缘掉头停刷与分段转向（enable_calib_position_correction）的联动测试。

分段转向把 90° 掉头拆成两段 45° 转角，并在段间停车/平移回位。
停刷判定必须在进入航点终点校准时按总转角做一次，之后每一段的转向、
SEGMENT_CHECK 停车和平移回位都不能把滚刷重新拉起来。
"""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from test_calib_position_correction import load_navigation, make_node


BRUSH_METHODS = {
    "_publish_motor_speed",
    "_get_motion_brush_speed",
    "_get_motion_direction_from_speed",
    "_motion_brush_action",
    "_brush_interval_active",
    "_keep_brush_during_waypoint_stop",
    "_post_calib_brush_held_off",
    "_edge_turn_brush_off_active",
    "_edge_turn_brush_reverse_active",
    "_mark_edge_turn_brush_reverse_hold_pending",
    "_activate_edge_turn_brush_reverse_hold",
    "_clear_edge_turn_brush_reverse_hold",
    "_edge_turn_brush_reverse_hold_valid",
    "_evaluate_edge_turn_brush_off",
    "get_path_heading",
}


class MotionCommand(SimpleNamespace):
    DISABLE = 0
    HOLD_ZERO = 1
    RUN = 2


def make_brush_node(brush_off_on_edge_turn=True):
    node = make_node()
    brush = load_navigation(BRUSH_METHODS)
    brush.update({
        "RtkMotionCommand": MotionCommand,
        "Vector3": SimpleNamespace,
        "bisect_right": __import__("bisect").bisect_right,
    })
    navigation = brush["Navigation"]
    for name in BRUSH_METHODS:
        setattr(node, name, getattr(navigation, name).__get__(node))
    namespace = brush
    node.nav_state_enum = namespace["NavState"]
    node.calib_origin_enum = namespace["CalibOrigin"]

    # 第 2 段终点（索引 3）向北 0°，下一段向东 90°：围栏边缘掉头。
    node.waypoints = [(0.0, 0.0, 0.0)] * 3 + [(0.0, 0.0, 90.0)] * 5
    node.waypoint_areas = [""] * len(node.waypoints)
    node.edge_turn_brush_area_modes = {}
    node.current_waypoint_idx = 3
    node.cross_file_last_waypoint = None
    node.imu_calibration_offset = 0.0
    node.return_to_loading_added = False
    node.brush_start_indices = [1]
    node.brush_stop_indices = [7]
    node.brush_speed_rpm = 70.0
    node.brush_active = True
    node.brush_off_on_edge_turn = brush_off_on_edge_turn
    node.brush_off_turn_threshold_deg = 30.0
    node.last_gps_status = 4
    node._last_brush_drive_direction = "FORWARD"
    node._boundary_stop_stamp_ns = None
    node._is_calibration_boundary_active = lambda: False
    node._boundary_motion_inhibited = lambda now: False
    node._boundary_blocks_motion = lambda motion: False
    node.motor_speed_pub = Mock()
    node.motion_command_pub = Mock()

    clock_now = node.clock.now
    node.clock.now = lambda: _with_msg(clock_now())
    return node


def _with_msg(stamp):
    stamp.to_msg = lambda: SimpleNamespace(sec=0, nanosec=0)
    return stamp


def enter_final_calibration(node):
    """复刻到达航点后的入口：先按总转角判定一次，再进入 WAYPOINT_FINAL 校准。"""
    target_heading = node.get_path_heading(node.waypoints[node.current_waypoint_idx])
    node.nav_context = {
        "nav_state": node.nav_state_enum.WAYPOINT_CALIB,
        "calib_origin": node.calib_origin_enum.WAYPOINT_FINAL,
    }
    node.nav_context["calib_edge_turn_brush_off"] = (
        node._evaluate_edge_turn_brush_off(target_heading)
    )
    return target_heading


def drive(node, generator, step):
    """执行一帧：生成器输出的轮速全部经由统一出口发布，并返回该帧记录。"""
    left, right = next(generator)
    node._publish_motor_speed(left, right, stop=not (left or right))
    legacy = node.motor_speed_pub.publish.call_args.args[0]
    command = node.motion_command_pub.publish.call_args.args[0]
    step(node)
    return left, right, legacy.z, command.brush_rpm, command.brush_action


def run_segmented_edge_turn(node):
    """按真实分段校准流程推进 90° 掉头，返回每一帧 (phase, left, right, z, rpm, action)。"""
    target_heading = enter_final_calibration(node)
    generator = node.calibrate_heading_at_waypoint(
        target_heading, node.waypoints[node.current_waypoint_idx],
        enable_position_correction=True,
    )
    frames = []

    def record(phase, frame):
        frames.append((phase,) + frame)

    # 第 1 段转向。
    record("turn_1", drive(node, generator, lambda n: None))

    # 转到 45.5° 触发段间 STOP_SETTLE，并制造 0.2m 漂移以触发平移回位。
    def finish_segment_1(n):
        n.imu_yaw = 45.5
        n.clock.advance(1.0)

    finish_segment_1(node)
    record("stop_settle", drive(node, generator, lambda n: None))

    heading_rad = math.radians(node.imu_yaw)
    node.current_gps = (-0.2 * math.sin(heading_rad), -0.2 * math.cos(heading_rad))
    node.clock.advance(0.31)
    record("segment_check", drive(node, generator, lambda n: None))

    node.clock.advance(0.1)
    record("translation", drive(node, generator, lambda n: None))

    node.current_gps = (0.0, 0.0)
    node.clock.advance(0.1)
    record("translation_done", drive(node, generator, lambda n: None))

    node.clock.advance(0.31)
    record("segment_check_2", drive(node, generator, lambda n: None))

    # 第 2 段转向。
    record("turn_2", drive(node, generator, lambda n: None))
    return frames


def test_segmented_edge_turn_keeps_brush_off_in_every_phase():
    node = make_brush_node()
    frames = run_segmented_edge_turn(node)

    assert node.nav_context["calib_edge_turn_brush_off"] is True
    phases = {phase: (left, right) for phase, left, right, *_ in frames}
    # 确认确实走到了分段流程的各个阶段，而不是一次性大角度转向。
    assert phases["turn_1"][0] < 0 < phases["turn_1"][1] or phases["turn_1"] != (0.0, 0.0)
    assert phases["stop_settle"] == (0.0, 0.0)
    assert phases["segment_check"] == (0.0, 0.0)
    assert phases["translation"][0] < 0 < phases["translation"][1]
    assert phases["turn_2"] != (0.0, 0.0)

    for phase, _left, _right, legacy_z, brush_rpm, action in frames:
        assert legacy_z == 0.0, phase
        assert brush_rpm == 0.0, phase
        assert action != MotionCommand.RUN, phase
    # 停刷只是本次校准内的抑制，不应清掉滚刷区间的使能状态。
    assert node.brush_active is True


def test_segmented_mid_route_turn_keeps_brush_running_as_control():
    """对照组：关闭边缘停刷时，同一分段流程中滚刷保持运转，证明上面的 0 来自停刷逻辑。"""
    node = make_brush_node(brush_off_on_edge_turn=False)
    frames = run_segmented_edge_turn(node)

    assert node.nav_context["calib_edge_turn_brush_off"] is False
    for phase, _left, _right, legacy_z, brush_rpm, action in frames:
        assert abs(legacy_z) == 70.0, phase
        assert abs(brush_rpm) == 70.0, phase
        assert action == MotionCommand.RUN, phase


def test_segmented_edge_turn_reverse_mode_assists_while_wheels_move():
    """配置 reverse 的区域，有轮速的转向/回位帧滚刷反向运转，停车帧保持关闭。"""
    node = make_brush_node()
    node.waypoint_areas = ["slope"] * len(node.waypoints)
    node.edge_turn_brush_area_modes = {"slope": "reverse"}
    frames = run_segmented_edge_turn(node)

    assert node.nav_context["calib_edge_turn_brush_off"] is True
    moving_phases = {"turn_1", "translation", "turn_2"}
    for phase, _left, _right, legacy_z, brush_rpm, action in frames:
        if phase in moving_phases:
            assert legacy_z == -70.0, phase
            assert brush_rpm == -70.0, phase
            assert action == MotionCommand.RUN, phase
        else:
            assert legacy_z == 0.0, phase
            assert brush_rpm == 0.0, phase
            assert action == MotionCommand.HOLD_ZERO, phase


def test_edge_turn_reverse_only_applies_to_configured_area():
    """未配置 reverse 的区域保持原有边缘停刷状态。"""
    node = make_brush_node()
    node.waypoint_areas = ["other"] * 3 + ["15-94-143-92_start"] + ["other"] * 4
    node.edge_turn_brush_area_modes = {"15-94-143-92_start": "reverse"}
    node.current_waypoint_idx = 3
    enter_final_calibration(node)
    assert node._edge_turn_brush_reverse_active() is True

    node.current_waypoint_idx = 4
    assert node._edge_turn_brush_reverse_active() is False


def test_reverse_brush_hold_extends_into_post_turn_short_move():
    """转向结束后换边短距离内继续反向滚刷，到下一航点后恢复正常。"""
    node = make_brush_node()
    node.waypoint_areas = ["slope"] * len(node.waypoints)
    node.edge_turn_brush_area_modes = {"slope": "reverse"}
    enter_final_calibration(node)

    # 转向期间有轮速：反向助力，并登记换边延长。
    assert node._get_motion_brush_speed(-10.0, 10.0) == -70.0
    assert node.nav_context.get("edge_turn_brush_reverse_hold_pending") is True
    assert not node.nav_context.get("edge_turn_brush_reverse_hold_active")

    # 转向结束，进入换边短距离：第一帧启动延长窗口，保持反向。
    node.nav_context["nav_state"] = node.nav_state_enum.WAYPOINT_MOVE
    node.nav_context["calib_edge_turn_brush_off"] = False
    node.current_waypoint_idx = 4
    node.waypoints[4] = (0.0, 0.9, 90.0)
    assert node._get_motion_brush_speed(-20.0, 20.0) == -70.0
    assert node.nav_context.get("edge_turn_brush_reverse_hold_active") is True

    # 到达下一航点清除保持后恢复正常方向。
    node._clear_edge_turn_brush_reverse_hold()
    assert node._get_motion_brush_speed(-20.0, 20.0) == 70.0


def test_reverse_brush_hold_clears_after_extend_distance():
    """换边后超过 1.5m 自动恢复，不能一直等到 10s 超时。"""
    node = make_brush_node()
    node.waypoint_areas = ["slope"] * len(node.waypoints)
    node.edge_turn_brush_area_modes = {"slope": "reverse"}
    node.latlon_to_utm = lambda lat, lon: (
        lon * 111320.0, lat * 110540.0
    )
    node.current_gps = (111.471153, 35.682826)
    enter_final_calibration(node)
    assert node._get_motion_brush_speed(-10.0, 10.0) == -70.0

    node.nav_context["nav_state"] = node.nav_state_enum.WAYPOINT_MOVE
    node.nav_context["calib_edge_turn_brush_off"] = False
    node.current_waypoint_idx = 4
    assert node._get_motion_brush_speed(-20.0, 20.0) == -70.0

    # 北移约 2m，超过 1.5m 延长距离，应恢复正常正转。
    node.current_gps = (111.471153, 35.682826 + 2.0 / 110540.0)
    assert node._get_motion_brush_speed(-20.0, 20.0) == 70.0
