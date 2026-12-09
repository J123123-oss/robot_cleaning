"""验证进仓 GPS 阶段检测磁条后切换到磁导航。"""

import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


def _load_methods():
    path = Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    node_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "MotorControlNode"
    )
    names = {
        "_magnetic_center_candidate",
        "_magnetic_takeover_sample",
        "_update_loading_gps_magnetic_count",
        "_loading_nav_direction",
        "_loading_nav_drive_heading",
        "_lock_pos_recover_heading",
        "_handoff_to_magnetic_loading_if_ready",
        "_magnetic_search_phase_from_mask",
        "_magnetic_search_duration_from_mask",
        "handle_loading_step",
    }
    methods = [
        node for node in node_class.body
        if isinstance(node, ast.FunctionDef) and node.name in names
    ]
    namespace = {
        "time": SimpleNamespace(time=lambda: 20.1, monotonic=lambda: 20.1),
        "Tuple": tuple,
        "NAV_ARRIVE_THRESHOLD": 0.03,
    }
    exec(
        compile(ast.Module(body=methods, type_ignores=[]), str(path), "exec"),
        namespace,
    )
    return namespace


@pytest.fixture
def controller():
    namespace = _load_methods()
    node = SimpleNamespace(
        current_status="LOADING",
        is_in_bin_process=True,
        bin_process_paused=False,
        enable_magnetic_navigation=True,
        magnetic_mask_update_time=20.0,
        magnetic_raw_mask=0x18,
        loading_phase="LOADING_TURN",
        _nav_use_backward=True,
        magnetic_gps_exit_count=0,
        magnetic_gps_exit_required=3,
        magnetic_takeover_error_limit=2.0,
        magnetic_takeover_heading_tol=5.0,
        magnetic_takeover_max_dist=0.30,
        _pos_recover_drift_count=0,
        _pos_recover_locked_heading=None,
        _pos_recover_bearing_trust_dist=0.20,
        magnetic_search_duration=5.0,
        magnetic_search_active_duration=5.0,
        magnetic_precise_error_threshold=0.4,
        set_motors_speed=Mock(),
        loading_direct_start_time=None,
        loading_direct_elapsed=4.0,
        loading_direct_last_update_time=None,
        loading_direct_motion_active=True,
        magnetic_search_phase="LEFT_SEARCH",
        magnetic_search_phase_start=12.0,
        magnetic_search_reference_yaw=1.0,
        magnetic_search_recover_target_yaw=2.0,
        imu_yaw_deg=-72.0,
        loading_turn_target_deg=-72.0,
        magnetic_gps_exit_heading_tol=10.0,
        magnetic_gps_exit_max_dist=1.0,
        yaw_diff_min=0.3,
        yaw_stable_count=3,
        loading_gps=(0.0, 0.0, 0.0),
        current_lon=0.0,
        current_lat=0.0,
        bearing_to_target=Mock(return_value=108.0),
        haversine_distance=Mock(return_value=0.02),
        get_logger=Mock(return_value=Mock()),
    )
    node.get_heading_error = lambda target: (
        (target - node.imu_yaw_deg + 180.0) % 360.0 - 180.0
    )
    for name in (
        "_magnetic_center_candidate",
        "_magnetic_takeover_sample",
        "_update_loading_gps_magnetic_count",
        "_loading_nav_direction",
        "_loading_nav_drive_heading",
        "_lock_pos_recover_heading",
        "_handoff_to_magnetic_loading_if_ready",
        "_magnetic_search_phase_from_mask",
        "_magnetic_search_duration_from_mask",
        "handle_loading_step",
    ):
        method = namespace.get(name)
        if method is None:
            continue
        setattr(node, name, method.__get__(node))
    return node


def test_gps_phase_hands_off_after_three_centered_samples(controller):
    controller.loading_phase = "LOADING_NAV_TO_GPS"
    controller.imu_yaw_deg = -72.0
    controller.loading_turn_target_deg = -72.0
    controller.haversine_distance = Mock(return_value=0.8)

    controller._update_loading_gps_magnetic_count(0x18)
    assert controller.magnetic_gps_exit_count == 1
    assert not controller._handoff_to_magnetic_loading_if_ready(20.0)

    controller._update_loading_gps_magnetic_count(0x18)
    assert controller.magnetic_gps_exit_count == 2
    assert not controller._handoff_to_magnetic_loading_if_ready(20.05)
    controller._update_loading_gps_magnetic_count(0x18)

    assert controller._handoff_to_magnetic_loading_if_ready(20.1)

    assert controller.loading_phase == "LOADING_DIRECT_BACKWARD"
    assert controller.loading_direct_start_time == 20.1
    assert controller.loading_direct_elapsed == 0.0
    assert controller.loading_direct_last_update_time == 20.1
    assert not controller.loading_direct_motion_active
    assert controller.magnetic_search_phase == "RIGHT_SEARCH"
    controller.set_motors_speed.assert_called_once_with(0.0, 0.0)


def test_edge_only_sample_does_not_count_for_loading_handoff(controller):
    controller.loading_phase = "LOADING_NAV_TO_GPS"
    controller._update_loading_gps_magnetic_count(0x80)
    controller._update_loading_gps_magnetic_count(0x80)

    assert controller.magnetic_gps_exit_count == 0
    assert not controller._handoff_to_magnetic_loading_if_ready(20.0)
    assert controller.loading_phase == "LOADING_NAV_TO_GPS"


@pytest.mark.parametrize("override", [
    {"magnetic_mask_update_time": 19.0},
    {"magnetic_mask_update_time": None},
    {"magnetic_raw_mask": 0},
    {"enable_magnetic_navigation": False},
    {"bin_process_paused": True},
])
def test_stale_disabled_or_paused_never_handoffs(controller, override):
    controller.magnetic_gps_exit_count = 2
    for name, value in override.items():
        setattr(controller, name, value)
    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_TURN"


@pytest.mark.parametrize("phase", [
    "LOADING_DIRECT_BACKWARD",
    "COMPLETE",
    None,
])
def test_other_loading_phases_do_not_accumulate_gps_handoff_samples(controller, phase):
    controller.loading_phase = phase

    controller._update_loading_gps_magnetic_count(0x08)
    controller._update_loading_gps_magnetic_count(0x18)

    assert controller.magnetic_gps_exit_count == 0


def test_magnetic_handoff_requires_loading_heading(controller):
    controller.magnetic_gps_exit_count = 2
    controller.imu_yaw_deg = 100.0

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_TURN"


def test_magnetic_handoff_requires_loading_distance(controller):
    controller.magnetic_gps_exit_count = 2
    controller.haversine_distance = Mock(return_value=0.031)

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_TURN"


def test_magnetic_handoff_waits_until_gps_arrival_turn_phase(controller):
    controller.loading_phase = "LOADING_NAV_TO_GPS"
    controller.magnetic_gps_exit_count = 0
    controller.haversine_distance = Mock(return_value=0.02)

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_NAV_TO_GPS"


def test_handoff_uses_heading_error_not_yaw_stable_count(controller):
    """转向阶段的内部计数在位置恢复阶段永远不累加，不能作为接管前提。"""
    controller.loading_phase = "LOADING_POS_RECOVER"
    controller.yaw_stable_count = 0
    controller.magnetic_gps_exit_count = 3

    assert controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_DIRECT_BACKWARD"
    assert controller.magnetic_heading_target_yaw == controller.loading_turn_target_deg
    controller.set_motors_speed.assert_called_once_with(0.0, 0.0)
    assert controller._pos_recover_locked_heading is None


@pytest.mark.parametrize("distance,heading,count", [
    (0.31, -72.0, 3),   # 超出磁条捕获区
    (0.02, -80.0, 3),   # 车头偏离进仓航向 8°
    (0.02, -72.0, 2),   # 磁条样本还没连续到阈值
])
def test_handoff_rejects_unsafe_conditions(controller, distance, heading, count):
    controller.loading_phase = "LOADING_POS_RECOVER"
    controller.haversine_distance = Mock(return_value=distance)
    controller.imu_yaw_deg = heading
    controller.magnetic_gps_exit_count = count

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_POS_RECOVER"


def test_position_recovery_hands_off_on_edge_signal_inside_array(controller):
    """0x06（阵列内侧边缘）属于可纠正范围，位置恢复阶段应让位给磁导航。"""
    controller.loading_phase = "LOADING_POS_RECOVER"
    controller.magnetic_raw_mask = 0x06
    controller.imu_yaw_deg = -72.0
    controller.yaw_stable_count = 0
    controller.haversine_distance = Mock(return_value=0.05)

    controller._update_loading_gps_magnetic_count(0x06)
    controller._update_loading_gps_magnetic_count(0x06)
    assert controller.magnetic_gps_exit_count == 2
    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_POS_RECOVER"

    controller._update_loading_gps_magnetic_count(0x06)
    assert controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_DIRECT_BACKWARD"
    assert controller.magnetic_search_phase == "LEFT_SEARCH"
    assert controller.magnetic_search_active_duration == controller.magnetic_search_duration
    assert controller.magnetic_gps_exit_count == 0
    controller.set_motors_speed.assert_called_once_with(0.0, 0.0)


@pytest.mark.parametrize("mask", [0x01, 0x80, 0x02, 0x40, 0x03, 0xC0])
def test_outermost_edge_signals_are_not_trackable(controller, mask):
    """纯最外侧/阵列外信号靠边缘回正会左右摆，必须交回 GPS 处理。"""
    assert not controller._magnetic_takeover_sample(mask)


@pytest.mark.parametrize("mask", [0x04, 0x20, 0x06, 0x60, 0x0C, 0x18, 0x0F])
def test_inner_or_centered_samples_are_trackable(controller, mask):
    assert controller._magnetic_takeover_sample(mask)


def test_takeover_streak_breaks_on_lost_signal(controller):
    controller.loading_phase = "LOADING_POS_RECOVER"
    controller.magnetic_raw_mask = 0x06

    controller._update_loading_gps_magnetic_count(0x06)
    controller._update_loading_gps_magnetic_count(0x06)
    assert controller.magnetic_gps_exit_count == 2

    controller._update_loading_gps_magnetic_count(0x00)
    assert controller.magnetic_gps_exit_count == 0


def test_edge_signal_below_loading_point_counts_in_turn_phase(controller):
    controller.loading_phase = "LOADING_TURN"

    controller._update_loading_gps_magnetic_count(0x06)
    controller._update_loading_gps_magnetic_count(0x06)
    controller._update_loading_gps_magnetic_count(0x06)

    assert controller.magnetic_gps_exit_count == 3
    assert controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_DIRECT_BACKWARD"


def test_position_recovery_edge_handoff_requires_distance_window(controller):
    controller.loading_phase = "LOADING_POS_RECOVER"
    controller.magnetic_raw_mask = 0x06
    controller.magnetic_gps_exit_count = 0
    controller.haversine_distance = Mock(return_value=0.31)

    controller._update_loading_gps_magnetic_count(0x06)
    controller._update_loading_gps_magnetic_count(0x06)
    controller._update_loading_gps_magnetic_count(0x06)

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_POS_RECOVER"


def test_handoff_picks_search_phase_from_current_mask(controller):
    controller.magnetic_raw_mask = 0x60
    controller.magnetic_gps_exit_count = 3
    controller.haversine_distance = Mock(return_value=0.05)

    assert controller._handoff_to_magnetic_loading_if_ready(20.1)

    assert controller.magnetic_search_phase == "RIGHT_SEARCH"


def test_lock_recovery_heading_near_target_uses_configured_dock_heading(controller):
    controller.loading_turn_target_deg = -86.0
    controller.imu_yaw_deg = -86.0
    controller.bearing_to_target = Mock(return_value=94.0)

    controller._lock_pos_recover_heading(0.04)

    assert controller._pos_recover_locked_heading == -86.0


def test_lock_recovery_heading_far_uses_live_bearing(controller):
    controller.loading_turn_target_deg = -86.0
    controller.imu_yaw_deg = -86.0
    controller.bearing_to_target = Mock(return_value=94.0)

    controller._lock_pos_recover_heading(0.40)

    assert controller._pos_recover_locked_heading == pytest.approx(-86.0)
    assert controller._pos_recover_use_backward

    controller.bearing_to_target = Mock(return_value=274.0)
    controller._lock_pos_recover_heading(0.40)

    assert controller._pos_recover_locked_heading == pytest.approx(-86.0)
    assert not controller._pos_recover_use_backward


def test_magnetic_handoff_locks_configured_loading_heading(controller):
    controller.magnetic_gps_exit_count = 3
    controller.loading_turn_target_deg = -86.0
    controller.imu_yaw_deg = -86.0

    assert controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_DIRECT_BACKWARD"
    assert controller.magnetic_heading_target_yaw == -86.0


def test_gps_handoff_requires_reverse_approach_heading(controller):
    controller.loading_phase = "LOADING_NAV_TO_GPS"
    controller.magnetic_gps_exit_count = 3
    controller._nav_use_backward = True
    controller.imu_yaw_deg = 20.0
    controller.loading_turn_target_deg = -86.0
    controller.haversine_distance = Mock(return_value=0.8)

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_NAV_TO_GPS"


def test_gps_handoff_is_rejected_beyond_approach_window(controller):
    controller.loading_phase = "LOADING_NAV_TO_GPS"
    controller.magnetic_gps_exit_count = 3
    controller.haversine_distance = Mock(return_value=1.01)

    assert not controller._handoff_to_magnetic_loading_if_ready(20.1)
    assert controller.loading_phase == "LOADING_NAV_TO_GPS"


def test_nav_direction_backs_toward_loading_point_while_facing_dock_heading(controller):
    controller.loading_turn_target_deg = -86.0
    controller.imu_yaw_deg = -86.0

    use_backward, align_error = controller._loading_nav_direction(94.0)

    assert use_backward
    assert align_error == pytest.approx(0.0)


def test_nav_direction_drives_forward_when_target_is_ahead(controller):
    controller.loading_turn_target_deg = -86.0
    controller.imu_yaw_deg = -86.0

    use_backward, align_error = controller._loading_nav_direction(274.0)

    assert not use_backward
    assert align_error == pytest.approx(0.0)


def test_nav_direction_aligns_vehicle_backward_toward_loading_point(controller):
    controller.loading_turn_target_deg = -86.0
    controller.imu_yaw_deg = -64.2

    use_backward, align_error = controller._loading_nav_direction(115.8)

    assert use_backward
    assert align_error == pytest.approx(0.0, abs=0.2)


def test_reverse_drive_heading_tracks_true_loading_point_bearing(controller):
    controller._nav_use_backward = True

    drive_heading = controller._loading_nav_drive_heading(118.5)

    assert drive_heading == pytest.approx(-61.5)


def test_forward_drive_heading_tracks_true_loading_point_bearing(controller):
    controller._nav_use_backward = False

    drive_heading = controller._loading_nav_drive_heading(274.0)

    assert drive_heading == pytest.approx(-86.0)


def test_loading_entry_does_not_flip_dock_heading():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")

    assert "loading_turn_target_deg + 180" not in source
    assert "magnetic_heading_target_yaw = self.loading_turn_target_deg" in source


def test_loading_gps_drive_locks_approach_heading_until_realign():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")

    assert "self._nav_drive_heading = self._loading_nav_drive_heading(" in source
    assert "drive_target_heading = self._nav_drive_heading" in source
    assert "self._nav_drive_heading = None" in source


def test_realign_threshold_is_above_rtk_noise():
    """再对准阈值必须高于 RTK 抖动，完成阈值必须低于触发值形成迟滞。"""
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")

    assert "self._pos_recover_gps_drift_limit = 0.10" in source
    assert "self._pos_recover_gps_drift_done = 0.05" in source
    assert "self._pos_recover_drift_confirm = 2" in source


def test_handoff_is_evaluated_before_phase_dispatch():
    """接管判定必须排在阶段分派之前，磁条可用时不再进入GPS再对准。"""
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")

    handoff_index = source.index(
        "if self._handoff_to_magnetic_loading_if_ready(current_time):"
    )
    dispatch_index = source.index("# ========== 阶段0：导航到进仓目标GPS点")
    assert handoff_index < dispatch_index


def test_handoff_no_longer_requires_yaw_stable_count():
    """yaw_stable_count 只在转向阶段累加，不能作为接管前提。"""
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    handoff_body = source.split("def _handoff_to_magnetic_loading_if_ready", 1)[1]
    handoff_body = handoff_body.split("\n    def ", 1)[0]

    assert 'getattr(self, "yaw_stable_count", 0) < 2' not in handoff_body
    assert "self.magnetic_takeover_heading_tol" in handoff_body
