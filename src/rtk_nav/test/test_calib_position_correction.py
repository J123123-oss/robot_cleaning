import ast
import math
import time
from unittest.mock import Mock
from pathlib import Path
from types import SimpleNamespace
from typing import Generator, Optional, Tuple

PACKAGE_ROOT = Path(__file__).parents[1]
SOURCE_PATH = PACKAGE_ROOT / "rtk_nav" / "rtk_nav.py"
LAUNCH_PATH = PACKAGE_ROOT / "launch" / "run.launch.py"


def load_navigation(method_names):
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    node_class = next(
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name == "RTKNavControlNode"
    )
    body = [
        item for item in tree.body
        if isinstance(item, (ast.Assign, ast.AnnAssign))
    ]
    body += [
        item
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name in {"ControlMode", "NavState", "CalibOrigin"}
    ]
    body.append(
        ast.ClassDef(
            name="Navigation",
            bases=[],
            keywords=[],
            decorator_list=[],
            body=[
                item
                for item in node_class.body
                if isinstance(item, ast.FunctionDef)
                and item.name in method_names
            ],
        )
    )
    namespace = {
        "math": math,
        "time": time,
        "Optional": Optional,
        "Tuple": Tuple,
        "Generator": Generator,
        "rclpy": SimpleNamespace(ok=lambda: True),
    }
    module = ast.fix_missing_locations(ast.Module(body=body, type_ignores=[]))
    exec(compile(module, str(SOURCE_PATH), "exec"), namespace)
    return namespace


class FakeClockTime:
    def __init__(self, seconds=0.0):
        self.seconds = seconds

    @property
    def nanoseconds(self):
        return int(self.seconds * 1e9)

    def __sub__(self, other):
        return FakeClockTime(self.seconds - other.seconds)


class FakeClock:
    def __init__(self):
        self.current = FakeClockTime()

    def now(self):
        return FakeClockTime(self.current.seconds)

    def advance(self, seconds):
        self.current.seconds += seconds


class FakeLogger:
    def debug(self, *args, **kwargs):
        pass

    def info(self, *args, **kwargs):
        pass

    def warn(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


def make_node():
    namespace = load_navigation({
        "normalize_angle",
        "calculate_bearing",
        "get_heading_error",
        "get_adaptive_turn_speed",
        "get_speed_correction",
        "_select_roof_escape_direction",
        "_roof_heading_progress",
        "_calibration_position_drift",
        "_calibration_along_heading_error",
        "_can_continue_after_calibration",
        "calculate_lateral_error",
        "_projection_recovery_threshold",
        "_post_calib_lateral_recovery_effective_trigger",
        "_post_calib_lateral_recovery_trigger_for_current_area",
        "_roof_ridge_turning_per_feedback",
        "calibrate_heading_at_waypoint",
    })
    node = namespace["Navigation"]()
    node.nav_context = {}
    node.current_gps = (0.0, 0.0)
    node.imu_yaw = 0.0
    node.last_wtrtk_time = time.monotonic()
    node.last_orientation_status = 4
    node.rtk_solution_ready = True
    node._position_sample_trusted = True
    node._position_trusted_time = time.monotonic()
    node._fallback_age = lambda now, stamp: now - stamp if stamp is not None else float("inf")
    node._boundary_io_timed_out = lambda now: False
    node._boundary_chassis_stopped = lambda: True
    node.current_control_mode = namespace["ControlMode"].AUTO_CLEANING
    node.last_yaw_error = 0.0
    node.clock = FakeClock()
    node.get_clock = lambda: node.clock
    node.get_logger = lambda: FakeLogger()
    node.clear_rtk_error_bits = lambda *args: None
    node.set_rtk_error_bits = lambda *args: None
    node.calc_distance_to_waypoint = lambda waypoint: math.hypot(
        waypoint[0] - node.current_gps[0],
        waypoint[1] - node.current_gps[1],
    )
    node.latlon_to_utm = lambda lat, lon: (lon, lat)
    return node


def test_launch_exposes_position_correction_switch():
    source = LAUNCH_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    declarations = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "DeclareLaunchArgument"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and node.args[0].value == "enable_calib_position_correction"
    ]
    assert len(declarations) == 1
    default_value = next(
        keyword.value
        for keyword in declarations[0].keywords
        if keyword.arg == "default_value"
    )
    default_text = next(
        keyword.value.value
        for keyword in default_value.keywords
        if keyword.arg == "text"
    )
    assert default_text == "true"
    assert "LaunchConfiguration('enable_calib_position_correction')" in source
    assert source.count(
        "'enable_calib_position_correction': ParameterValue("
    ) == 1
    assert "ld.add_action(declare_enable_calib_position_correction_arg)" in source


def test_navigation_declares_position_correction_enabled_by_default():
    tree = ast.parse(SOURCE_PATH.read_text(encoding="utf-8"))
    declarations = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "declare_parameter"
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and node.args[0].value == "enable_calib_position_correction"
    ]
    assert declarations
    assert declarations[0].args[1].value is True


def test_parameter_callback_is_registered():
    source = SOURCE_PATH.read_text(encoding="utf-8")
    assert "self.add_on_set_parameters_callback(self.update_boundary_parameter)" in source
    assert "# self.add_on_set_parameters_callback(self.update_boundary_parameter)" not in source


def test_dynamic_parameter_callback_updates_calibration_switches():
    namespace = load_navigation({"update_boundary_parameter"})
    namespace["SetParametersResult"] = (
        lambda successful: SimpleNamespace(successful=successful)
    )
    node = namespace["Navigation"]()
    node.get_logger = Mock()
    node.enable_calib_position_correction = False
    node.enable_calib_slip_compensation = False

    result = node.update_boundary_parameter([
        SimpleNamespace(name="enable_calib_position_correction", value=True),
        SimpleNamespace(name="enable_calib_slip_compensation", value=True),
    ])

    assert result.successful is True
    assert node.enable_calib_position_correction is True
    assert node.enable_calib_slip_compensation is True


def test_dynamic_parameter_callback_tolerates_undeclared_clearance_members():
    """声明 geofence 参数时回调先于成员赋值触发，不得抛 AttributeError。"""
    namespace = load_navigation({"update_boundary_parameter"})
    namespace["SetParametersResult"] = (
        lambda successful: SimpleNamespace(successful=successful)
    )
    node = namespace["Navigation"]()
    node.get_logger = Mock()

    result = node.update_boundary_parameter([
        SimpleNamespace(name="geofence_recovery_clearance_m", value=0.15),
    ])

    assert result.successful is True
    assert node.geofence_recovery_clearance_m == 0.15


def test_dynamic_parameter_callback_rejects_target_below_path_clearance():
    namespace = load_navigation({"update_boundary_parameter"})
    namespace["SetParametersResult"] = (
        lambda successful, reason="": SimpleNamespace(successful=successful, reason=reason)
    )
    node = namespace["Navigation"]()
    node.get_logger = Mock()
    node.geofence_recovery_clearance_m = 0.3
    node.geofence_recovery_target_clearance_m = 0.5

    result = node.update_boundary_parameter([
        SimpleNamespace(name="geofence_recovery_clearance_m", value=0.6),
    ])

    assert result.successful is False
    assert node.geofence_recovery_clearance_m == 0.3


def test_position_correction_is_limited_to_final_and_initial_alignment():
    source = ast.unparse(ast.parse(SOURCE_PATH.read_text(encoding="utf-8")))
    start = source.index("def _use_calibration_position_correction")
    end = source.index("def _calibration_position_drift", start)
    block = source[start:end]
    assert "CalibOrigin.WAYPOINT_FINAL" in block
    assert "CalibOrigin.INITIAL_ALIGN" in block
    assert "CalibOrigin.HEADING_RECOVERY" in block
    assert "CalibOrigin.FORCE_BEARING" in block


def test_segmented_turn_stops_and_translates_back_to_start():
    node = make_node()
    generator = node.calibrate_heading_at_waypoint(
        90.0, (0.0, 0.0, 90.0), enable_position_correction=True
    )

    assert next(generator) != (0.0, 0.0)

    node.imu_yaw = 45.5
    node.clock.advance(1.0)
    assert next(generator) == (0.0, 0.0)

    heading_rad = math.radians(node.imu_yaw)
    node.current_gps = (
        -0.2 * math.sin(heading_rad),
        -0.2 * math.cos(heading_rad),
    )
    node.clock.advance(0.31)
    assert next(generator) == (0.0, 0.0)

    node.clock.advance(0.1)
    translation = next(generator)
    assert translation[0] < 0 < translation[1]

    node.current_gps = (0.0, 0.0)
    node.clock.advance(0.1)
    assert next(generator) == (0.0, 0.0)

    node.clock.advance(0.31)
    assert next(generator) == (0.0, 0.0)

    resumed_turn = next(generator)
    assert resumed_turn[0] < 0 and resumed_turn[1] < 0


def test_final_alignment_skips_return_only_when_next_segment_is_safe():
    node = make_node()
    node._can_continue_after_calibration = Mock(return_value=True)
    generator = node.calibrate_heading_at_waypoint(
        30.0, (0.0, 0.0, 30.0), enable_position_correction=True
    )
    next(generator)
    node.imu_yaw = 30.0
    node.current_gps = (-0.2, -0.2)
    node.clock.advance(1.0)
    assert next(generator) == (0.0, 0.0)
    node.clock.advance(0.31)
    try:
        next(generator)
        assert False, "final alignment should complete without returning"
    except StopIteration as result:
        assert result.value is True


def test_next_segment_requires_trusted_inputs_and_safe_fence():
    node = make_node()
    node.waypoints = [(0.0, 0.0, 0.0), (0.0, 2.0, 0.0)]
    node.current_waypoint_idx = 0
    node.nav_context = {"calib_origin": node._can_continue_after_calibration.__func__.__globals__["CalibOrigin"].WAYPOINT_FINAL}
    node.position_data_valid = True
    node.last_gps_status = 4
    node.last_io_time = time.monotonic()
    node._is_bridge_entry_waypoint = lambda index: False
    node._is_calibration_boundary_active = lambda: False
    node.enable_geofence = True
    node.geofence_payload = {}
    node._can_continue_after_calibration.__func__.__globals__["segment_allowed_by_payload"] = lambda *args: True
    assert node._can_continue_after_calibration(node.waypoints[0], 0.2)
    node.post_calib_lateral_recovery_trigger_m = 0.30
    node.current_gps = (0.36, 0.0)
    assert not node._can_continue_after_calibration(node.waypoints[0], 0.32)
    node.current_gps = (-0.35, 0.0)
    assert node._can_continue_after_calibration(node.waypoints[0], 0.32)
    node.waypoint_areas = ["old", "next"]
    node.post_calib_lateral_recovery_trigger_areas = {"old": 0.35, "next": 0.50}
    node.current_gps = (-0.36, 0.0)
    assert node._can_continue_after_calibration(node.waypoints[0], 0.32)
    assert node.current_waypoint_idx == 0
    node.post_calib_lateral_recovery_trigger_areas = {"old": 0.50, "next": 0.35}
    assert not node._can_continue_after_calibration(node.waypoints[0], 0.32)
    node.current_gps = (0.0, 0.0)
    node.last_io_time = None
    assert not node._can_continue_after_calibration(node.waypoints[0], 0.2)
    node.last_io_time = time.monotonic()
    node._can_continue_after_calibration.__func__.__globals__["segment_allowed_by_payload"] = lambda *args: False
    assert not node._can_continue_after_calibration(node.waypoints[0], 0.2)


def _drive_segmented_calibration(node, target, disturb, limit_s=45.0):
    """按下发轮速积分航向；disturb(node) 在接近目标时注入一次坡面滑移/超调。"""
    generator = node.calibrate_heading_at_waypoint(
        target, (0.0, 0.0, target), enable_position_correction=True
    )
    elapsed = 0.0
    turning_frames = 0
    disturbed = False
    try:
        while elapsed < limit_s:
            left, right = next(generator)
            if left * right > 0.0:  # 原地转向：两轮同号
                turning_frames += 1
                node.imu_yaw += -math.copysign(1.0, left) * abs(left) * 0.06
            if not disturbed and abs(node.get_heading_error(target)) < 0.9:
                disturb(node)
                disturbed = True
            node.clock.advance(0.1)
            elapsed += 0.1
    except StopIteration as finished:
        return finished.value, elapsed, turning_frames
    return None, elapsed, turning_frames


def _overshoot_node(start):
    node = make_node()
    node._can_continue_after_calibration = Mock(return_value=False)
    node._roof_ridge_turning_per_feedback = lambda: None
    node.imu_yaw = start
    return node


def test_segmented_calibration_turns_back_after_overshooting_target():
    """现场航点77：越过目标 3.2° 后必须反向回正，不能原地等 40s 超时报 2048。"""
    node = _overshoot_node(-172.1)

    def overshoot(n):
        n.imu_yaw -= 3.2

    result, elapsed, _ = _drive_segmented_calibration(node, -175.3, overshoot)

    assert result is True
    assert elapsed < 10.0
    assert abs(node.get_heading_error(-175.3)) <= 1.0


def test_segmented_calibration_recovers_from_slide_back_past_start():
    """坡面反向滑过起始航向时，无符号进度会误判段已转完；须继续朝目标转。"""
    node = _overshoot_node(-172.1)

    def slide_back(n):
        n.imu_yaw += 6.5

    result, elapsed, _ = _drive_segmented_calibration(node, -175.3, slide_back)

    assert result is True
    assert elapsed < 10.0


def test_segmented_calibration_still_stops_at_segment_boundaries_without_overshoot():
    node = _overshoot_node(-100.0)
    generator = node.calibrate_heading_at_waypoint(
        -175.3, (0.0, 0.0, -175.3), enable_position_correction=True
    )
    first = next(generator)
    assert first[0] > 0 and first[1] > 0  # 向左（逆时针）转

    node.imu_yaw = -145.2  # 朝目标方向转满第一段 45°，未越过目标
    node.clock.advance(1.0)
    assert next(generator) == (0.0, 0.0)
