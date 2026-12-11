#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from threading import Timer
import serial
import struct
import time
import os
import sys
import math
import importlib
from typing import Optional, List, Dict, Tuple
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, UInt8, Float32, Float32MultiArray, UInt16, UInt16MultiArray, Int16, Bool
from geometry_msgs.msg import Vector3
import traceback
import json
import subprocess
import threading
from enum import Enum
from sensor_msgs.msg import NavSatFix
import collections  # 用于创建固定长度的双端队列
from std_srvs.srv import Trigger
from custom_msgs.srv import ChargeControl  # 导入自定义充电控制服务类型
from custom_msgs.msg import RtkMotionCommand, WTRTK

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# AIMotor 文件名保留了括号，不能使用普通 import 语法；运行节点必须加载
# 与 AIMotor 手册匹配的 CANopen 驱动，而不是旧版 RS02 驱动。
CanMotorDriver = importlib.import_module(
    "motor_control.motor_driver(AIMotor)"
).CanMotorDriver
from motor_control.remote_control import SBUSRemoteController
from motor_control.charging import Charging485Node
from motor_control.stall_protection import CurrentStallMonitor, TotalCurrentMonitor
from motor_control.rtk_point_recorder import record_rtk_point
from motor_control.loading_timing import advance_active_elapsed
from motor_control.kinco_brush_control import BrushAction, KincoBrushControl
from motor_control.magnetic_navigation import calculate_magnetic_error

# -------------------------- 全局配置与枚举 --------------------------
class RobotStateKey(Enum):
    HOLD = "h"
    ENABLE = "x"
    FORWARD = "w"
    BACKWARD = "s"
    LEFT = "a"
    RIGHT = "d"
    OFFSET_LEFT = "OFFSET_LEFT"
    OFFSET_RIGHT = "OFFSET_RIGHT"
    LOADING = "l"
    START = "u"
    AUTO_CLEANING = "r"
    DISABLE = "z"  # 完全失能状态（区别于HOLD的停止但保持使能）


STATE_DICT = {e.value: e.name for e in RobotStateKey}  # {'h':'HOLD', 'x':'ENABLE', 'u':'START'...}

WHEEL_RADIUS = 0.05  # 驱动轮有效半径（m）。
MAX_LINEAR_SPEED_MPS = 0.35  # 允许的最大车体线速度（m/s）。
WHEEL_RPM_TO_MPS = 2.0 * math.pi * WHEEL_RADIUS / 60.0  # 轮子输出轴 r/min -> m/s。
MAX_SPEED = MAX_LINEAR_SPEED_MPS / WHEEL_RPM_TO_MPS  # 遥控器最大轮速（r/min）。
MIN_SPEED = -MAX_SPEED  # 遥控器最大反向轮速（r/min）。
# 最终下发硬上限高于人工控制最大轮速，给自动导航差速纠偏留出余量。
WHEEL_HARD_LIMIT_MPS = 0.40  # 单轮最终下发线速度上限（m/s）。
WHEEL_HARD_LIMIT_RPM = WHEEL_HARD_LIMIT_MPS / WHEEL_RPM_TO_MPS  # 单轮最终下发上限（r/min）。
MANUAL_DRIVE_SPEED_SCALE = 0.8  # 普通模式前进/后退速度相对最大轮速的比例。
MAX_MANUAL_DRIVE_SPEED_SCALE = 1.0  # 参数允许的最大比例；默认仍为0.8。
MANUAL_TURN_SPEED_SCALE = 0.25  # 普通模式原地转向速度相对最大轮速的比例。
AIMOTOR_DEFAULT_BRUSH_SPEED_RPM = 70.0
KINCO_DEFAULT_BRUSH_SPEED_RPM = 100.0
ENABLE_BRUSH_TEST_MAX_AGE = 0.5
RTK_MOTION_MAX_AGE = 2.0
# 遥控轮速超过该值时，视为摇杆主动接管，自动恢复RC控制权。
RC_MANUAL_TAKEOVER_MIN_RPM = 1.0
# 人工接管确认只接受新鲜的底盘反馈，避免把旧缓存的零速当成已停稳。
MANUAL_TAKEOVER_MAX_FEEDBACK_AGE_SEC = 0.25
MANUAL_TAKEOVER_MAX_WHEEL_RPM = 0.5
# 导航节点可能因自身停稳判据更严而拒绝单次确认，需按间隔重发；
# 2026-12-09 现场：HOLD 后 0.2s 发出的确认被拒，随后不再重发，
# 导致 waypoint_recovery_diverge 无法解除。耗尽次数后等新的手动操作。
MANUAL_TAKEOVER_RETRY_INTERVAL_SEC = 1.0
MANUAL_TAKEOVER_MAX_ATTEMPTS = 8
# RC_DISABLE仅恢复静止或可安全接管的模式，运动状态一律回到HOLD。
RC_DISABLE_RESTORE_STATES = ("HOLD", "ENABLE", "DISABLE", "AUTO_CLEANING")
# 保留旧名称作为兼容别名；当前输入单位已是轮子输出轴 r/min。
SPEED_CMD_TO_MPS = WHEEL_RPM_TO_MPS  # 轮子输出轴 r/min -> m/s。
# 历史名称保留兼容旧代码；AIMotor 的 actual_velocity 当前按 r/min 解释，不是 rad/s。
MOTOR_RAD_S_TO_MPS = WHEEL_RPM_TO_MPS  # 轮子输出轴 r/min -> m/s。
CH2_SENSITIVITY = 1.0  # 前进后退灵敏度

# 防跌落输入在首个有效采样即触发；传感器释放需连续稳定确认
BOUNDARY_TRIGGER_CONFIRM_FRAMES = 1
BOUNDARY_CLEAR_CONFIRM_FRAMES = 2
BOUNDARY_CLEAR_STABLE_SEC = 0.3
CH3_SENSITIVITY = 0.5  # 左右旋转灵敏度
DEAD_ZONE = 0.08       # 控制死区
RC_CH_MAX_VALUE = 1722

LASER_DATA_TIMEOUT = 1.0
UNLOADING_MIN_BATTERY = 90.0
AUTO_CLEANING_LOW_BATTERY_THRESHOLD = 20.0
UNLOADING_SETTLE_DURATION = 2.0

# 进仓目标GPS坐标和最大允许距离（实际值从 launch 参数 loading_gps 读取）
LOADING_GPS_MAX_DIST = 25.0  # 距目标点超过此距离（米）拒绝进仓
NAV_LOW_DISTANCE = 1.5       # 减速起始距离（米），参考 rtk_nav LOW_DISTANCE
NAV_SPEED_BASE = 33.422538  # 导航基础速度（轮子输出轴 r/min）。
NAV_ARRIVE_THRESHOLD = 0.03  # 到达真实进仓点的GPS精度阈值（米）
# 手动LOADING先到进仓前置点，与RTK清扫结束追加的前置航点一致；
# 前置点精度放宽到0.20m，避免近点GPS噪声导致绕点；真实进仓点仍用0.03m。
LOADING_APPROACH_ARRIVE_THRESHOLD = 0.20
# 前置点航向对准超时后允许放行的残余误差（真实进仓点不放宽）。
LOADING_APPROACH_ALIGN_ACCEPT_DEG = 5.0
EARTH_RADIUS_M = 6378137.0


def offset_latlon_by_heading(
    lon: float, lat: float, heading_deg: float, distance_m: float
) -> Tuple[float, float]:
    """沿真北顺时针航向偏移经纬度，与 rtk_nav 前置点计算保持一致。"""
    if distance_m == 0.0:
        return (float(lon), float(lat))
    heading_rad = math.radians(float(heading_deg))
    latitude_rad = math.radians(float(lat))
    north_m = float(distance_m) * math.cos(heading_rad)
    east_m = float(distance_m) * math.sin(heading_rad)
    offset_lat = north_m / EARTH_RADIUS_M
    offset_lon = east_m / (EARTH_RADIUS_M * math.cos(latitude_rad))
    return (
        float(lon) + math.degrees(offset_lon),
        float(lat) + math.degrees(offset_lat),
    )
NAV_REALIGN_DIST = 1.0      # DRIVE阶段距离<此值时暂停重对准，避免GPS漂移冲过头
NAV_DRIVE_KP = 0.534761  # DRIVE航向纠偏增益（r/min/deg）。
NAV_DRIVE_MAX_CORR = 13.369015  # DRIVE纠偏最大修正量（r/min）。
NAV_DRIVE_DEADZONE = 0.3     # DRIVE纠偏死区（度），小于此误差不纠偏
# NAV_USE_FIXED_HEADING_DIST = 1.0  # 近距离用进仓预设航向——实际进仓方向不固定，固定航向反而降低精度

ERROR_MOTOR_FAULT = 1
ERROR_LASER_TIMEOUT = 2
ERROR_RTK_NOT_FIXED = 4
ERROR_RTK_TIMEOUT = 8  # RTK断流/零角度超过10s，或运行中航向误差>15°持续15s；恢复仅检查数据新鲜度
ERROR_LOW_BATTERY = 16
ERROR_LOADING_TIMEOUT = 32  # 进仓导航超时
ERROR_HEADING_STABILITY_TIMEOUT = 64  # AUTO航向稳定门控超时
ERROR_CALIB_TIMEOUT = 128  # 航向校准卡滞/超时（来自RTK）
ERROR_TOTAL_OVERCURRENT = 256  # 电池总电流持续超限
ERROR_AUTO_CLEANING_LOW_BATTERY = 512  # 清扫中途低电量，已切换HOLD
ERROR_GEOFENCE_OUTSIDE = 1024  # 电子围栏连续越界，已切换HOLD
ERROR_CALIB_HEADING_NOT_REACHED = 2048  # 航向校准超时且残余误差>2°（来自RTK）


def should_pause_auto_cleaning_for_low_battery(
    control_mode: str,
    battery_remaining: Optional[float],
    threshold: float,
    already_paused: bool,
    manual_override: bool = False,
) -> bool:
    """判断是否应首次锁停自动清扫，避免低电量反复触发状态切换。

    手动应急续扫（RESUME 后 AUTO）会置位 manual_override，此时只保留
    电量显示和故障码，不再自动切 HOLD，直到任务 COMPLETED 或人工 HOLD。
    """
    if manual_override:
        return False
    if already_paused or control_mode != "AUTO_CLEANING" or battery_remaining is None:
        return False
    try:
        return math.isfinite(float(battery_remaining)) and float(battery_remaining) <= float(threshold)
    except (TypeError, ValueError, OverflowError):
        return False


TOTAL_CURRENT_STALL_THRESHOLD = 8.0  # 总电流保护阈值（A）。
TOTAL_CURRENT_STALL_DURATION = 5.0  # 总电流超过阈值的持续时间（s）。
BRUSH_CURRENT_STALL_THRESHOLD = 4.0  # 单个滚刷电机电流保护阈值（A）。
BRUSH_CURRENT_STALL_DURATION = 5.0  # 滚刷电流超过阈值的持续时间（s）。
BRUSH_CURRENT_SAMPLE_MAX_AGE_SEC = 2.0  # 超过此年龄的电流样本不参与保护。
BRUSH_CURRENT_ANOMALY_LOG_INTERVAL_SEC = 5.0  # 滚刷异常电流日志限频间隔。

# PID 参数中的输出修正量与左右轮速度使用同一 r/min 单位。
MAX_CORRECTION = 5.347606  # 航向纠偏输出上限（r/min）。


def brush_motor_ids_for_count(brush_motor_count: int) -> Tuple[int, ...]:
    """将滚刷数量映射为实际使用的 CANopen 节点 ID。"""
    if brush_motor_count not in (0, 1, 2):
        raise ValueError("brush_motor_count must be 0, 1, or 2")
    if brush_motor_count == 0:
        return ()
    if brush_motor_count == 1:
        return (3,)
    return (3, 4)


def limit_kinco_brush_speed(brush_speed: float, maximum_speed: float) -> float:
    """Limit Kinco brush output rpm while preserving the command direction."""
    try:
        brush_speed = float(brush_speed)
        maximum_speed = float(maximum_speed)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("Kinco brush speeds must be numeric") from exc
    if not math.isfinite(brush_speed) or not math.isfinite(maximum_speed):
        raise ValueError("Kinco brush speeds must be finite")
    if maximum_speed < 0.0:
        raise ValueError("Kinco brush speed limit must be non-negative")
    if maximum_speed == 0.0:
        return brush_speed
    return max(-maximum_speed, min(maximum_speed, brush_speed))


def format_state_summary(state):
    """把 /robot_state 载荷压缩成一行日志；时间戳由 ROS 日志自带，故省略。

    bat=电量%/电压V/电流A/温度℃ rtk=定位/定向 pos=经度,纬度 yaw=IMU航向
    tilt=x/y倾角 rpm=左/右/滚刷 v=线速度 io=边界/对接 laser=左/右
    chg=充电电压/电流/故障 mf=电机故障 mi=电机电流 done=完成 rc=续充次数
    """
    def num(value):
        if isinstance(value, (list, tuple)):
            return ",".join(num(item) for item in value) or "-"
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return f"{value:g}"
        return "-" if value is None else str(value)

    def seq(values):
        return "/".join(num(item) for item in (values or []))

    rtk = str(state.get("rtk_status") or "").replace(" / Ori ", "/")
    lon, lat = state.get("current_lon"), state.get("current_lat")
    pos = "-" if lon is None or lat is None else f"{lon:.7f},{lat:.7f}"
    ang = state.get("angular_velocity") or {}
    act = state.get("acceleration") or {}
    nav_status = state.get("nav_status")
    pause_reason = state.get("rtk_pause_reason")
    nav_label = (
        f"{nav_status}({pause_reason})"
        if pause_reason and nav_status == "PAUSE"
        else f"{nav_status}"
    )
    return (
        f"{state.get('status')}/{nav_label} "
        f"bat={num(state.get('battery'))}%/"
        f"{num(state.get('battery_total_voltage'))}V/"
        f"{num(state.get('battery_current'))}A/"
        f"{num(state.get('battery_temperatures'))}C "
        f"err={state.get('error')} rtk={rtk} pos={pos} "
        f"yaw={num(state.get('imu_yaw'))} "
        f"tilt={num(ang.get('x'))}/{num(ang.get('y'))} "
        f"route={state.get('route_id')}:{state.get('areas')}"
        f"#{num(state.get('rtk_point_seq'))} "
        f"rpm={num(act.get('x'))}/{num(act.get('y'))}/{num(act.get('z'))} "
        f"v={num(state.get('velocity'))} "
        f"io={state.get('sensors_status')}/{state.get('dock_sensors')} "
        f"laser={num(state.get('laser_left'))}/{num(state.get('laser_right'))} "
        f"chg={num(state.get('charging_v'))}V/{num(state.get('charging_i'))}A/"
        f"{state.get('charging_fault')} "
        f"mf={seq(state.get('motor_fault'))} mi={seq(state.get('motor_current'))} "
        f"done={int(bool(state.get('complete_state')))} "
        f"rc={state.get('resume_charge')}"
    )


def round_state_payload(value):
    """复制状态载荷并递归舍入浮点数至两位小数，经纬度及非浮点值保持原样。"""
    if isinstance(value, dict):
        return {
            key: item if key in ("current_lon", "current_lat")
            else round_state_payload(item)
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple)):
        return [round_state_payload(item) for item in value]
    if isinstance(value, float):
        return round(value, 2)
    return value


def parse_motor_feedback_values(values, motor_count):
    """解析旧版 5 字段或带电流的 8 字段 AIMOTOR 反馈。"""
    try:
        motor_count = int(motor_count)
        numeric_values = [float(value) for value in values]
    except (TypeError, ValueError, OverflowError):
        return None
    if motor_count <= 0 or len(numeric_values) not in (
        motor_count * 5,
        motor_count * 8,
    ):
        return None
    if not all(math.isfinite(value) for value in numeric_values):
        return None

    fields_per_motor = len(numeric_values) // motor_count
    feedback = []
    for offset in range(0, len(numeric_values), fields_per_motor):
        motor = {
            "id": int(numeric_values[offset]),
            "actual_position": numeric_values[offset + 1],
            "actual_velocity": numeric_values[offset + 2],
            "actual_torque": numeric_values[offset + 3],
            "actual_temperature": numeric_values[offset + 4],
            "actual_current": None,
            "current_sample_age_sec": -1.0,
            "manufacturer_fault_code": 0,
        }
        if fields_per_motor == 8:
            current = numeric_values[offset + 5]
            sample_age = numeric_values[offset + 6]
            motor["actual_current"] = current if sample_age >= 0.0 else None
            motor["current_sample_age_sec"] = sample_age
            motor["manufacturer_fault_code"] = int(
                numeric_values[offset + 7]
            )
        feedback.append(motor)
    return feedback


def build_motor_fault_details(
    motor_feedback, motor_fault_codes, current_sample_max_age_sec
):
    """Build JSON-safe motor fault and fresh-current details for MQTT."""
    fault_details = []
    for index, motor in enumerate(motor_feedback):
        try:
            sample_age = float(motor.get("current_sample_age_sec", -1.0))
            current = motor.get("actual_current")
            current = None if current is None else float(current)
        except (TypeError, ValueError, OverflowError):
            sample_age = -1.0
            current = None
        current_is_fresh = (
            math.isfinite(sample_age)
            and 0.0 <= sample_age <= current_sample_max_age_sec
            and current is not None
            and math.isfinite(current)
        )
        if index < len(motor_fault_codes):
            fault_code = int(motor_fault_codes[index])
        else:
            fault_code = int(motor.get("fault_code", 0))
        fault_details.append(
            {
                "motor_id": int(motor.get("id", index + 1)),
                "cia402_fault_code": fault_code,
                "manufacturer_fault_code": int(
                    motor.get("manufacturer_fault_code", 0)
                ),
                "actual_current": current if current_is_fresh else None,
                "current_sample_age_sec": (
                    sample_age if current_is_fresh else None
                ),
            }
        )
    return fault_details


def build_motor_fault_payload(
    motor_feedback, motor_fault_codes, current_sample_max_age_sec
):
    """Build the compact motor fault array for MQTT status."""
    return {"motor_fault": [int(code) for code in motor_fault_codes]}


def build_motor_current_payload(
    motor_feedback, current_sample_max_age_sec
):
    """Build a compact current array ordered by the motor feedback list."""
    currents = []
    for motor in motor_feedback:
        try:
            sample_age = float(motor.get("current_sample_age_sec", -1.0))
            current = motor.get("actual_current")
            current = None if current is None else float(current)
        except (TypeError, ValueError, OverflowError):
            sample_age = -1.0
            current = None
        if (
            current is None
            or not math.isfinite(current)
            or not math.isfinite(sample_age)
            or sample_age < 0.0
            or sample_age > current_sample_max_age_sec
        ):
            currents.append(None)
        else:
            currents.append(current)
    return currents


# -------------------------- 电机控制节点（独立ROS2节点） --------------------------
class MotorControlNode(Node):
    def __init__(self, node_name='motor_control_node'):
        """初始化电机控制节点、AIMotor 驱动、传感器订阅和控制定时器。"""
        super().__init__(node_name)

        self.declare_parameter("manual_drive_speed_scale", MANUAL_DRIVE_SPEED_SCALE)
        self.manual_drive_speed_scale = float(
            self.get_parameter("manual_drive_speed_scale").value
        )
        if not 0.01 <= self.manual_drive_speed_scale <= MAX_MANUAL_DRIVE_SPEED_SCALE:
            raise ValueError(
                "manual_drive_speed_scale must be between 0.01 and "
                f"{MAX_MANUAL_DRIVE_SPEED_SCALE}"
            )
        self._manual_drive_speed_parameter_callback = (
            self.add_on_set_parameters_callback(
                self._validate_manual_drive_speed_parameter
            )
        )

        # 声明RTK路径参数，用于获取route_id
        self.declare_parameter("enable_geofence", True)
        self.enable_geofence = bool(self.get_parameter("enable_geofence").value)
        self.declare_parameter("rtk_path_file", "/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/cleaning_path/test_bridge6-11.txt")
        self.declare_parameter("rtk_points_file", "/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/config/rtk_points.md")
        self.rtk_points_file = self.get_parameter("rtk_points_file").value
        self.rtk_point_seq = None
        rtk_path_file = self.get_parameter("rtk_path_file").value
        self.rtk_path_file = str(rtk_path_file or "")
        self.get_logger().info(f"[ROSNode] 获取到rtk_path_file参数: {rtk_path_file}")
        # 从路径中提取文件名作为route_id
        if rtk_path_file:
            self.route_id = os.path.splitext(os.path.basename(rtk_path_file))[0]
        else:
            self.route_id = "default"
        self.get_logger().info(f"[ROSNode] 初始化route_id: {self.route_id}")

        self.declare_parameter("enable_magnetic_navigation", True)
        self.declare_parameter("magnetic_test_loading_direct", False)
        self.declare_parameter("unloading_use_magnetic_navigation", True)
        # 清扫完成后是否自动进入LOADING；关闭时保持当前位置HOLD。
        self.declare_parameter("auto_cleaning_finish_to_loading", False)
        self.auto_cleaning_finish_to_loading = bool(
            self.get_parameter("auto_cleaning_finish_to_loading").value
        )
        self.declare_parameter("cleaning_low_battery_threshold", UNLOADING_MIN_BATTERY)
        self.declare_parameter(
            "auto_cleaning_low_battery_threshold",
            AUTO_CLEANING_LOW_BATTERY_THRESHOLD,
        )
        self.enable_magnetic_navigation = bool(self.get_parameter("enable_magnetic_navigation").value)
        self.magnetic_test_loading_direct = bool(self.get_parameter("magnetic_test_loading_direct").value)
        self.unloading_use_magnetic_navigation = bool(
            self.get_parameter("unloading_use_magnetic_navigation").value
        )
        self.magnetic_test_unloading_active = False
        self._magnetic_unloading_request_pending = False
        self.cleaning_low_battery_threshold = float(self.get_parameter("cleaning_low_battery_threshold").value)
        self.auto_cleaning_low_battery_threshold = float(
            self.get_parameter("auto_cleaning_low_battery_threshold").value
        )
        self.magnetic_error = None
        self.magnetic_mask = 0
        # 充电只使用话题原始采样；后退纠偏会复用magnetic_mask，不能作为到位证据。
        self.magnetic_raw_mask = 0
        self.magnetic_mask_update_time = None  # monotonic秒；未收到样本时禁止充电。
        self.magnetic_valid = False
        self.magnetic_center_count = 0
        self.magnetic_tracking_ready = False
        self.magnetic_center_lost_count = 0
        self.magnetic_loading_zero_count = 0
        self.magnetic_loading_zero_required = 3
        self.magnetic_loading_complete_pending = False
        self.magnetic_loading_end_count = 0
        self.magnetic_loading_end_count_required = 3
        self.magnetic_loading_end_active_bits = 6
        self._magnetic_enabled_dock_count = 0
        self.magnetic_center_lost_limit = 5
        self.magnetic_precise_count = 0
        self.magnetic_precise_ready = False
        self.magnetic_precise_ready_time = None
        self.magnetic_precise_lost_count = 0
        self.magnetic_precise_lost_limit = 3
        # 窄线中心信号可能只持续两个采样周期，连续两次即可锁定。
        self.magnetic_precise_required = 2
        # 1cm磁条只能按加权位置误差判断中心，不能要求固定bit组合。
        self.magnetic_precise_error_threshold = 0.4
        self.magnetic_heading_target_yaw = None
        self.magnetic_center_ready_time = None
        self.magnetic_centering_start_time = None
        self.magnetic_centering_timeout = 3.0
        self.magnetic_last_log_time = 0.0
        self.magnetic_search_direction = 1
        self.magnetic_search_last_switch_time = 0.0
        self.magnetic_search_no_edge_since = None
        self.magnetic_search_motion_phase = "BACKWARD"
        self.magnetic_search_motion_since = 0.0
        self.magnetic_search_phase = "RIGHT_SEARCH"
        self.magnetic_search_phase_start = 0.0
        self.magnetic_search_reference_yaw = None
        self.magnetic_search_recover_target_yaw = None
        self.magnetic_search_recover_timeout = 8.0
        # 无信号时扩大左右摆幅，增加后退扫线距离。
        self.magnetic_search_duration = 5.0
        self.magnetic_search_active_duration = self.magnetic_search_duration
        self.magnetic_search_turn_speed = 2.0
        self.magnetic_search_recover_turn_speed = 1.0
        self.magnetic_search_failure_logged = False
        self.magnetic_search_retry_count = 0
        self.magnetic_search_retry_max = 1
        self.magnetic_search_retry_backward_duration = 3.0
        self.magnetic_gps_exit_count = 0
        self.magnetic_gps_exit_required = 3
        # 磁条接管统一判据：磁条一旦落到阵列内侧可纠正范围内就交给磁导航。
        # 不再要求先出现"中心"样本——车还没进仓时磁条本来就不在中心，
        # 要求中心会让接管窗口只剩一个采样周期，结果被GPS再对准抢走。
        # 也不能接受纯最外侧单点（0x01/0x80 之类）：那种偏差无法靠
        # 差速纠偏拉回，正是早期"边缘信号回正失败"的工况。
        self.magnetic_takeover_error_limit = 2.0
        self.magnetic_takeover_heading_tol = 5.0
        self.magnetic_takeover_max_dist = 0.30
        # NAV_TO_GPS 阶段更严：只在已倒车接近、航向已对准时接管。
        self.magnetic_gps_exit_heading_tol = 10.0
        self.magnetic_gps_exit_max_dist = 1.0
        self.magnetic_last_nonzero_mask = 0
        self.magnetic_last_nonzero_time = 0.0
        self.magnetic_search_min_hold_sec = 0.5
        self.magnetic_last_error = 0.0
        self.magnetic_last_time = 0.0
        self.magnetic_fallback_last_log_time = 0.0
        # 进仓磁导航只做小幅纠偏，避免误差被放大成大角度转向。
        self.magnetic_kp = 2.0
        self.magnetic_max_correction = 4.0
        self.magnetic_loading_filtered_correction = 0.0

        # 声明进仓GPS参数，第三项直接表示后退进仓时的车头目标航向
        self.declare_parameter("loading_gps", [120.07062241027482, 30.321026884224207, 172.86])
        loading_gps = self.get_parameter("loading_gps").value
        if loading_gps and len(loading_gps) >= 3:
            self.loading_gps = [float(v) for v in loading_gps[:3]]
            loading_gps_heading = float(loading_gps[2])
            self.loading_turn_target_deg = (loading_gps_heading + 180.0) % 360.0 - 180.0
            self.get_logger().info(f"[ROSNode] 获取到loading_gps参数: {self.loading_gps}，进仓转向目标角={self.loading_turn_target_deg:.2f}°")
        else:
            self.get_logger().warn(f"[ROSNode] loading_gps参数无效")

        # 手动LOADING的进仓前置点距离，需与 rtk_nav 的同名参数一致。
        self.declare_parameter("loading_approach_distance_m", 0.0)
        self.loading_approach_distance_m = self._load_loading_approach_distance(
            self.get_parameter("loading_approach_distance_m").value
        )
        self.loading_approach_point = None
        self._loading_approach_pending = False

        # 循环频率：10Hz（兼容原有逻辑，可调整）
        self.rate = self.create_rate(20)
        self.last_yaw_error = 0.0  # 上一次的航向误差
        # MQTT点按方向定时器
        self.direction_timer = None
        self.offset_phase = None
        self.offset_phase_start_time = 0.0
        self.offset_phase_duration = 2.0
        self.brush_speed = 0.0  # 当前滚刷输出轴速度（r/min）。
        self.current_left_speed = 0.0  # 当前左轮输出轴速度（r/min）。
        self.current_right_speed = 0.0  # 当前右轮输出轴速度（r/min）。
        self.mqtt_control_speed = MAX_SPEED  # MQTT控制速度（r/min）。

        # 滚刷配置：0表示现场未安装滚刷，1/2分别激活3号/3、4号节点。
        self.declare_parameter("brush_motor_count", 2)
        try:
            brush_motor_count = int(self.get_parameter("brush_motor_count").value)
        except (TypeError, ValueError):
            brush_motor_count = 2
            self.get_logger().warn("brush_motor_count无效，回退为双滚刷")
        if brush_motor_count not in (0, 1, 2):
            self.get_logger().warn(
                f"brush_motor_count={brush_motor_count}无效，仅支持0、1或2，回退为2"
            )
            brush_motor_count = 2
        self.brush_motor_count = brush_motor_count
        self.brush_motor_ids = list(brush_motor_ids_for_count(brush_motor_count))
        self.declare_parameter("brush_use_kinco", False)
        self.brush_use_kinco = bool(
            self.get_parameter("brush_use_kinco").value
        )
        self.declare_parameter("motor_auto_enable", True)
        self.motor_auto_enable = bool(
            self.get_parameter("motor_auto_enable").value
        )
        self.declare_parameter("enable_brush_test", False)
        self.enable_brush_test = self.get_parameter("enable_brush_test").value
        self._enable_brush_test_active = False
        self._brush_test_armed = False
        self._brush_test_wheel_hold = False
        kinco_defaults = {
            "kinco_encoder_resolution": 65536,
            "kinco_reduction_ratio": 10.0,
            "kinco_acceleration_rps2": 100.0,
            "kinco_deceleration_rps2": 10.0,
            "kinco_peak_current_a": 47.9,
            "kinco_guard_time_ms": 100,
            "kinco_guard_life_factor": 5,
        }
        for name, default in kinco_defaults.items():
            self.declare_parameter(name, default)
        self.declare_parameter("kinco_brush_speed_rpm", 110.0)
        try:
            self.kinco_brush_speed_rpm = float(
                self.get_parameter("kinco_brush_speed_rpm").value
            )
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("kinco_brush_speed_rpm must be numeric") from exc
        if (
            not math.isfinite(self.kinco_brush_speed_rpm)
            or self.kinco_brush_speed_rpm < 0.0
        ):
            raise ValueError(
                "kinco_brush_speed_rpm must be finite and non-negative"
            )

        # AIMotor 双滚刷模式下，opposite 仅对 4 号滚刷目标转速取反。
        self.declare_parameter("aimotor_brush_direction_mode", "same")
        aimotor_brush_direction_mode = str(
            self.get_parameter("aimotor_brush_direction_mode").value
        ).strip().lower()
        if aimotor_brush_direction_mode not in ("same", "opposite"):
            self.get_logger().warn(
                f"aimotor_brush_direction_mode={aimotor_brush_direction_mode!r}无效，回退为same"
            )
            aimotor_brush_direction_mode = "same"
        self.aimotor_brush_direction_mode = aimotor_brush_direction_mode

        # AIMotor 速度模式参数：加减速度单位为电机侧 Pul/s^2，方向取 1 或 -1。
        self.declare_parameter(
            "profile_acceleration", CanMotorDriver.DEFAULT_PROFILE_ACCELERATION
        )
        self.declare_parameter(
            "profile_deceleration", CanMotorDriver.DEFAULT_PROFILE_DECELERATION
        )
        profile_acceleration = self.get_parameter("profile_acceleration").value
        profile_deceleration = self.get_parameter("profile_deceleration").value
        for motor_id in range(1, 5):
            self.declare_parameter(
                f"motor_direction_{motor_id}",
                CanMotorDriver.DEFAULT_MOTOR_DIRECTION,
            )
        for motor_id in (3, 4):
            self.declare_parameter(
                f"kinco_motor_direction_{motor_id}",
                -1,
            )

        # UNLOADING parameters
        self.declare_parameter("unloading_forward_duration_sec", 14.0)
        self.unloading_forward_duration_sec = float(
            self.get_parameter("unloading_forward_duration_sec").value
        )
        if (not math.isfinite(self.unloading_forward_duration_sec)
                or self.unloading_forward_duration_sec <= 0.0):
            raise ValueError("unloading_forward_duration_sec must be finite and positive")
        self.unloading_turn_start_time = None
        self.unloading_turn_time_max = 30.0
        self.unloading_phase = None  # None/"FORWARD"/"UNLOADING_TURN"/"COMPLETE"
        self.unloading_start_time = 0.0  # 出仓开始时间
        self.unloading_settle_start_time = None  # 出仓后停止结算开始时间
        self.unloading_command_hold = False  # MQTT UNLOADING仅出仓并保持HOLD
        self.unloading_turn_target_deg = 0.0  # 出仓转向目标角
        self.unloading_timer: Optional[Timer] = None  # 出仓专用定时器

        self.loading_backward_threshold = 10.0  # 进仓后退时长（秒）
        self.loading_turn_time = 60.0
        self.loading_phase = None
        self.loading_start_time = 0.0
        self.loading_timer: Optional[Timer] = None
        self.loading_backward_start_time = 0.0
        self.loading_turn_slow_started_at = None
        self.loading_turn_slow_reference_yaw = None
        self.loading_turn_speed_boosted = False
        self.loading_turn_slow_timeout = 5.0
        self.loading_turn_min_yaw_change = 2.0
        self.loading_direct_start_time = None
        self.loading_countdown_started = False
        self.loading_direct_elapsed = 0.0
        self.loading_direct_last_update_time = None
        self.loading_direct_motion_active = False
        self.loading_direct_timeout = 40.0
        self.loading_nav_start_time = 0.0  # LOADING_NAV_TO_GPS 阶段开始时间
        self.loading_nav_timeout = 120.0    # 导航到进仓点超时（秒）
        self.loading_skip_dock_check = False  # 跳过dock传感器门控检测（限位+归位），GPS导航照常执行
        self._nav_sub_phase = "ALIGN"      # NAV_TO_GPS 子阶段: ALIGN(航向对准) / DRIVE(直线行驶)
        self._nav_align_stable_count = 0   # 航向对准稳定计数
        self._nav_align_start_time = 0.0   # 航向对准子阶段开始时间
        self._nav_align_timeout = 60.0     # 航向对准超时（秒）
        self._nav_use_backward = False   # 目标在后方时后退行驶，不调头
        self._nav_drive_heading = None   # 每次GPS对准后锁定，避免近点bearing跳变
        self._nav_realign_done = False   # 近距离重对准是否已完成（防重复触发）

        # 进仓转向后位置恢复（二次判距，分离旋转/平移，避免边走边转的振荡）
        self._pos_recover_sub_phase = "ALIGN_BEARING"  # ALIGN_BEARING / MOVE_TO_TARGET
        self._pos_recover_start = 0.0
        self._pos_recover_align_count = 0
        # 再对准触发阈值必须明显高于 RTK 噪声（定位与定向都固定时仍有
        # 2~3cm 抖动）。原 0.03m 等于"必然误触发"：日志里第一次触发就是
        # 0.030x m，于是刚对准完就被拉去重新对准，磁条信号被丢掉。
        # 0.10m 对应磁导航差速纠偏仍能拉回的范围，超过才值得动用GPS。
        self._pos_recover_gps_drift_limit = 0.10
        self._pos_recover_gps_drift_done = 0.05   # 恢复完成阈值，低于触发值形成迟滞
        self._pos_recover_drift_confirm = 2       # 连续超阈值样本数，滤掉单帧跳点
        self._pos_recover_drift_count = 0
        # 2~4cm 基线上的方位角完全由噪声支配，必须锁定目标航向；
        # 只有偏移超过此值时实时方位才可信。
        self._pos_recover_bearing_trust_dist = 0.20
        self._pos_recover_locked_heading = None
        self._pos_recover_retry_count = 0
        self._pos_recover_max_retries = 3       # 位置恢复最大重试次数，防止死循环
        self._pos_recover_abort_dist = 0.30     # 重试耗尽后GPS偏移超过此值(m)放弃进仓
        self._pos_recover_timeout = 60.0
        self._pos_recover_use_backward = False
        self._pos_recover_min_distance = None
        self._last_turn_log_time = 0.0

        self.state_publish_timer: Optional[Timer] = None  # 定时发布状态
        self._disable_publish_countdown = 0  # DISABLE状态完成消息补发计数

        self.last_state = None  # 上一次的状态（用于偏转回正逻辑）

        # self.loading_adjust_phase = ""  # 大幅差值调整阶段：DEFLECT/RETREAT/CHECK
        # self.last_deflect_phase = ""  # 新增：记录上次的偏转方向（LEFT_DEFLECT/RIGHT_DEFLECT）
        # self.loading_adjust_start = 0.0  # 调整阶段开始时间
        # self.loading_stable_count = 0    # 对正稳定计数（需连续3次达标）
        # self.loading_max_stable = 3      # 稳定达标次数

        self.yaw_diff_min = 0.3 # 0.1 degree
        # 新增：IMU角度更新时间戳，用于过滤旧数据
        self.last_imu_update_time = 0.0
        self.imu_update_interval = 0.2  # 要求IMU至少100ms更新一次（适配常见IMU发布频率）

        self.nav_status = None
        self.rtk_pause_reason = None
        self._last_rtk_nav_state_seq = -1
        self._last_rtk_auto_pause_reason = None
        self._rtk_post_calib_recovery_terminal = False
        self._rtk_post_calib_recovery_retry_count = 0
        self._last_post_calib_auto_reject_log = 0.0
        self._last_published_state_signature = None
        self._last_state_heartbeat_time = 0.0
        self._rtk_auto_pause = False
        self.cleaning_area = ""
        self.complete_state = False
        self.is_charging = None # 新增：电池是否正在充电
        self.rc_control = False # 新增：是否遥控器控制（优先级最高）
        self.rc_previous_status = None  # 新增：遥控器接管时上一次显示状态

        # Web 遥控器速度缓存（由 /web_rc/motor_speed 回调更新）
        self.web_rc_left_speed = 0.0
        self.web_rc_right_speed = 0.0
        self.web_rc_brush_speed = 0.0
        self.web_rc_last_update = 0.0
        self.web_rc_timeout = 1.0  # 超时阈值（秒）

        # Web 遥控器独占控制标志（由 /web_rc/control_active 回调更新）
        self.web_control_active = False

        # 现场测试专用底盘速度入口；只在 NORMAL 且已使能/保持状态下工作。
        self.boundary_test_control_active = False
        self.boundary_test_left_speed = 0.0
        self.boundary_test_right_speed = 0.0
        self.boundary_test_direction = None
        self.boundary_test_last_update = 0.0
        self.boundary_test_timeout = 0.35
        self.last_io_update_time = 0.0

        self.battery_total_voltage = None  # 电池总电压
        self.battery_current = None  # 电池电流
        self.declare_parameter(
            "total_current_stall_threshold", TOTAL_CURRENT_STALL_THRESHOLD
        )
        self.declare_parameter(
            "total_current_stall_duration", TOTAL_CURRENT_STALL_DURATION
        )
        self.total_current_monitor = TotalCurrentMonitor(
            threshold=float(self.get_parameter("total_current_stall_threshold").value),
            duration=float(self.get_parameter("total_current_stall_duration").value),
        )
        self.declare_parameter(
            "brush_current_stall_threshold", BRUSH_CURRENT_STALL_THRESHOLD
        )
        self.declare_parameter(
            "brush_current_stall_duration", BRUSH_CURRENT_STALL_DURATION
        )
        self.declare_parameter(
            "brush_current_sample_max_age_sec",
            BRUSH_CURRENT_SAMPLE_MAX_AGE_SEC,
        )
        self.declare_parameter(
            "brush_current_anomaly_log_interval_sec",
            BRUSH_CURRENT_ANOMALY_LOG_INTERVAL_SEC,
        )
        brush_current_threshold = float(
            self.get_parameter("brush_current_stall_threshold").value
        )
        brush_current_duration = float(
            self.get_parameter("brush_current_stall_duration").value
        )
        self.brush_current_monitors = {
            motor_id: CurrentStallMonitor(
                threshold=brush_current_threshold,
                duration=brush_current_duration,
            )
            for motor_id in self.brush_motor_ids
        }
        self.brush_current_sample_max_age_sec = float(
            self.get_parameter("brush_current_sample_max_age_sec").value
        )
        self.brush_current_anomaly_log_interval_sec = float(
            self.get_parameter("brush_current_anomaly_log_interval_sec").value
        )
        if (
            not math.isfinite(self.brush_current_sample_max_age_sec)
            or self.brush_current_sample_max_age_sec <= 0.0
        ):
            raise ValueError("brush_current_sample_max_age_sec must be finite and positive")
        if (
            not math.isfinite(self.brush_current_anomaly_log_interval_sec)
            or self.brush_current_anomaly_log_interval_sec <= 0.0
        ):
            raise ValueError(
                "brush_current_anomaly_log_interval_sec must be finite and positive"
            )
        self._brush_current_anomaly_last_log_time = {}
        self.current_stall_fault = False
        self.geofence_fault_latched = False
        self.geofence_recovery_ready = False
        self.geofence_recovery_active = False
        self.geofence_recovery_last_time = 0.0
        self.declare_parameter("geofence_recovery_heartbeat_timeout_sec", 1.0)
        self.geofence_recovery_heartbeat_timeout_sec = max(
            0.5,
            float(self.get_parameter("geofence_recovery_heartbeat_timeout_sec").value),
        )
        self.total_current_fault = False
        self.total_current_fault_current = 0.0
        self.current_stall_fault_source = None
        self.current_stall_fault_motor_id = None
        self.current_stall_fault_current = 0.0
        self.battery_remaining = None # 电池百分比
        self.battery_temperatures = [] # 电池温度，共3个
        self.low_battery_warning = False
        self.auto_cleaning_low_battery_fault = False
        # 低电量应急续扫：仅由人工 RESUME + AUTO 触发，不做自动恢复。
        self._manual_resume_pending = False
        self._manual_resume_override_armed = False
        self._low_battery_manual_override = False
        self.sensors_status = 0b0000  # 4个传感器状态位（初始全无障碍）
        # 防跌落边界触发状态
        self.confirmed_sensors = set()     # 已确认触发的传感器名（经debounce后）
        self.blocked_directions = set()    # 基于confirmed_sensors计算的禁止方向
        self.boundary_active_count = 0
        self.boundary_clear_count = 0
        self.boundary_clear_since = None

        self._dock_sensor_blocked_logged_unloading = False
        self._dock_sensor_blocked_logged_loading = False
        self._loading_gps_rejected_logged = False  # GPS距离检查拒绝去重
        self._charge_start_pending = False
        self._charge_start_last_attempt = 0.0
        self._charge_start_retry_interval = 30.0
        self.charging_v = 0.0 # 停机仓充电电压
        self.charging_i = 0.0 # 停机仓充电电流
        self.charging_fault = 0 # 停机仓充电故障代码
        self.motor_fault_codes = [0, 0, 0]  # 创建驱动后按实际电机数量重置
        self.loading_timeout_error = False  # 进仓导航超时故障标志
        self.last_charging_fault = 0  # 上一次的充电故障代码（用于检测故障码变化）
        # self.battery_full_charge = False
        self.charge_resume_threshold = 90   #old:98 # 恢复充电的电量阈值（百分比）
        self.is_charge_paused = True  # 充电是否已暂停（充满后暂停）
        self.last_charge_stop_time = 0.0  # 上次停止充电的时间戳
        self.charge_resume_count = 0  # 恢复充电的次数
        self.last_charge_resume_time = 0.0  # 上次尝试恢复充电的时间戳

        # 1. 初始化电机控制模块
        motor_ids = (1, 2) + tuple(self.brush_motor_ids)
        motor_directions = {
            motor_id: self.get_parameter(
                f"kinco_motor_direction_{motor_id}"
                if self.brush_use_kinco and motor_id in (3, 4)
                else f"motor_direction_{motor_id}"
            ).value
            for motor_id in motor_ids
        }
        driver_class = CanMotorDriver
        driver_options = {}
        if self.brush_use_kinco:
            driver_class = importlib.import_module(
                "motor_control.motor_driver_kinco"
            ).CanMotorDriver
            driver_options = {
                name: self.get_parameter(name).value for name in kinco_defaults
            }
        self.motor_ctrl = driver_class(
            node_name='can_motor_driver',
            channel='can0',
            interface='socketcan',
            # AIMOTOR 出厂默认 CAN 速率为 500 kbit/s，不能沿用旧 RS02 的 1 Mbit/s。
            baudrate=500000,
            motor_ids=motor_ids,
            # 编码器每转脉冲数，用于将 CANopen 反馈脉冲换算为电机轴转速。
            pulses_per_motor_rev=1000,
            # 未提供单独配置时使用的默认机械减速比。
            mechanical_reduction_ratio=40.0,
            # 1、2 号为左右轮减速器，3、4 号为滚刷减速器。
            mechanical_reduction_ratios={
                1: 50.0,
                2: 50.0,
                3: 40.0,
                4: 40.0,
            },
            profile_acceleration=profile_acceleration,
            profile_deceleration=profile_deceleration,
            motor_directions=motor_directions,
            **driver_options,
        )
        self.motor_fault_codes = [0] * len(self.motor_ctrl.motors)
        self._rtk_motion_stamp = -1
        self._rtk_motion_deadline = None
        self._rtk_motion_timeout_reported = False
        self._kinco_brush = (
            KincoBrushControl(
                self.motor_ctrl, self.brush_motor_ids,
                self._kinco_brush_can_run,
            )
            if self.brush_use_kinco and self.brush_motor_ids else None
        )
        self.get_logger().info("[ROSNode] 开始初始化CAN串口...")

        # 2. 初始化遥控器模块
        # self.sbus_remote = SBUSRemoteController()
        # if not self.sbus_remote.is_connected:
        #     self.get_logger().warn("[ROSNode] 遥控器串口初始化失败，仅支持RTK和键盘控制")

        self.current_location = None
        self.rtk_position_status = 0
        self.wtrtk_position_status = 0
        self.rtk_orientation_status = 0
        self.rtk_position_data_valid = False
        self.rtk_error_code = 0
        self.current_lon = 0.0
        self.current_lat = 0.0
        self.angle_x = 0.0   # RTK角度X(度)，来自 /wtrtk_data
        self.angle_y = 0.0   # RTK角度Y(度)，来自 /wtrtk_data
        # laser distance
        # 激光数据滤波配置
        self.laser_filter_window = 5  # 滤波窗口大小（取最近5次数据平均，可调整）
        self.laser_left_buffer = collections.deque(maxlen=self.laser_filter_window)  # 左激光缓存
        self.laser_right_buffer = collections.deque(maxlen=self.laser_filter_window)  # 右激光缓存
        self.laser_valid_min = 0  # 激光数据最小值（根据硬件调整）
        self.laser_valid_max = 5000  # 激光数据最大值（根据硬件调整）
        self.laser_distance = [0, 0]  # 滤波后的最终激光距离
        self.last_laser_update_time = 0.0
        self.laser_no_response = True
        self.last_laser_timeout_log_time = 0.0

        # 3. ROS2 订阅器
        self.keyboard_sub = self.create_subscription(
            String,
            "/keyboard/control",
            self.keyboard_callback,
            10  # QoS深度
        )
        if self.brush_use_kinco:
            self.rtk_speed_sub = self.create_subscription(
                RtkMotionCommand, "/rtk/motion_command", self.rtk_motion_callback, 1
            )
        else:
            self.rtk_speed_sub = self.create_subscription(
                Vector3, "/rtk/motor_speed", self.rtk_speed_callback, 10
            )
        self.rtk_nav_sub = self.create_subscription(
            String,
            "/rtk/nav_state",
            self.rtk_nav_status_callback,
            10
        )
        self.rtk_error_sub = self.create_subscription(
            Int16,
            "/rtk/error_status",
            self.rtk_error_callback,
            10
        )
        self.geofence_fault_sub = self.create_subscription(
            Int16,
            "/rtk/geofence_fault_code",
            self.geofence_fault_callback,
            10,
        )
        self.geofence_recovery_sub = self.create_subscription(
            Bool,
            "/rtk/geofence_recovery_ready",
            self.geofence_recovery_ready_callback,
            10,
        )
        self.geofence_recovery_active_sub = self.create_subscription(
            Bool, "/rtk/geofence_recovery_active", self.geofence_recovery_active_callback, 10
        )
        self.geofence_recovery_complete_sub = self.create_subscription(
            Bool, "/rtk/geofence_recovery_complete", self.geofence_recovery_complete_callback, 10
        )
        self.geofence_auto_recovery_request_sub = self.create_subscription(
            String,
            "/rtk/geofence_auto_recovery_request",
            self.geofence_auto_recovery_request_callback,
            10,
        )
        self.cleaning_area_sub = self.create_subscription(
            String,
            "/rtk/cleaning_area",
            self.cleaning_area_callback,
            10
        )
        # 与 rtk_nav 发布端保持一致，晚订阅也能收到最后一条路线 ID。
        route_id_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.current_route_sub = self.create_subscription(
            String,
            "/rtk/current_route_id",
            self.current_route_callback,
            route_id_qos
        )
        self.io_subscription = self.create_subscription(
            UInt8,
            "io_data",
            self.io_data_callback,
            10
        )
        self.magnetic_error_sub = self.create_subscription(Float32, "/magnetic/error", self.magnetic_error_callback, 10)
        self.magnetic_valid_sub = self.create_subscription(Bool, "/magnetic/valid", self.magnetic_valid_callback, 10)
        self.magnetic_mask_sub = self.create_subscription(UInt16, "/magnetic/mask", self.magnetic_mask_callback, 10)
        self.imu_heading_sub = self.create_subscription(
            Float32,
            "imu_heading",
            self.imu_heading_callback,
            10
        )
        self.battery_subscription = self.create_subscription(
            Float32MultiArray,
            "battery_data",
            self.battery_callback,
            10
        )
        self.laser_subscription = self.create_subscription(
            UInt16MultiArray,
            "laser_distance",
            self.laser_callback,
            10
        )
        self.charging_subscription = self.create_subscription(
            Float32MultiArray,
            "charging_volt_curr",
            self.charging_volt_curr_cb,
            10
        )
        self.charging_fault_subscription = self.create_subscription(
            Int16,
            "charging_fault_code",
            self.charging_fault_code_cb,
            10
        )
        self.motor_fault_subscription = self.create_subscription(
            Float32MultiArray,
            "motor_fault_codes",
            self.motor_fault_callback,
            10
        )
        # 电机反馈只保留最新一帧，避免状态节点处理积压的旧速度数据。
        self._motor_feedback_topic_lock = threading.RLock()
        self._motor_feedback_topic = []
        self._motor_feedback_topic_received_monotonic = 0.0
        self.motor_feedback_subscription = self.create_subscription(
            Float32MultiArray,
            "motor_feedback",
            self.motor_feedback_callback,
            1
        )
        # 4. ROS2 发布器
        self.state_pub = self.create_publisher(String, "/motor/state", 10)  # 电机状态
        self.speed_pub = self.create_publisher(Vector3, "/motor/current_speed", 10)  # 电机当前速度
        self.mode_pub = self.create_publisher(String, "/control/mode", 10)  # 当前控制模式
        self.route_change_pub = self.create_publisher(String, "/rtk/route_change", 10)  # 路径切换话题
        self.skip_area_pub = self.create_publisher(String, "/rtk/skip_to_area", 10)  # 区域跳转话题
        self.resume_progress_pub = self.create_publisher(String, "/rtk/resume_progress", 10)
        # 人工接管确认：导航处于人工介入暂停时，真实的手动操作即视为已人工处理。
        self.manual_intervention_ack_pub = self.create_publisher(
            String, "/rtk/manual_intervention_ack", 10
        )
        self._manual_takeover_pending = False
        self._manual_takeover_attempts = 0
        self._manual_takeover_last_ack_time = 0.0
        self.robot_state_pub = self.create_publisher(String, "/robot_state", 10)  # robot mqtt msg
        self.dock_state_pub = self.create_publisher(String, "/dock_state", 10)  # dock mqtt msg
        self.rc_channels_pub = self.create_publisher(Float32MultiArray, "/rc_channels", 10)
        self.gps_sub = self.create_subscription(NavSatFix, '/car_center_gps', self.gps_callback, 10)
        self.wtrtk_sub = self.create_subscription(WTRTK, '/wtrtk_data', self.wtrtk_callback, 10)
        self.web_rc_sub = self.create_subscription(
            Vector3,
            "/web_rc/motor_speed",
            self.web_rc_speed_callback,
            10
        )
        self.web_rc_control_sub = self.create_subscription(
            Bool,
            "/web_rc/control_active",
            self.web_rc_control_callback,
            10
        )
        self.boundary_test_speed_sub = self.create_subscription(
            Vector3,
            "/boundary_test/motor_speed",
            self.boundary_test_speed_callback,
            10,
        )
        self.boundary_test_control_sub = self.create_subscription(
            Bool,
            "/boundary_test/control_active",
            self.boundary_test_control_callback,
            10,
        )
        self.boundary_test_status_pub = self.create_publisher(
            String, "/boundary_test/status", 10
        )

        # 全局变量
        self.current_control_mode = "NORMAL"  # 默认普通模式
        self._rtk_points_push_running = False  # RTK 点位后台提交/推送互斥标志
        self.rtk_left_speed = 0.0  # 存储RTK订阅的左轮速度
        self.rtk_right_speed = 0.0 # 存储RTK订阅的右轮速度


        self.status_list = [
            "HOLD", "ENABLE", "FORWARD", "BACKWARD", "LOADING", "START", "UNLOADING",
            "LEFT", "RIGHT", "OFFSET_LEFT", "OFFSET_RIGHT", "PAUSE", "AUTO_CLEANING","DISABLE","RC_ENABLE"
        ]
        self.current_status = "ENABLE" if self.motor_auto_enable else self.status_list[0]

        # 新增：进出仓状态标记（用于优先级判断，解决速度穿插问题）
        self.is_in_bin_process = False  # True=正在进出仓，False=正常状态
        # 新增：进出仓暂停与来源模式（用于切换模式时暂停/恢复流程）
        self.bin_process_paused = False
        self.bin_process_origin_mode = None

        # 确保IMU航向默认值存在
        self.imu_yaw_deg = None
        if not self.motor_auto_enable:
            self.switch_state('z')

        self.timer = self.create_timer(0.1, self.timer_callback)  # 0.1秒 = 10Hz
        self.charge_resume_timer = self.create_timer(30.0, self.charge_resume_callback)  # 30秒检查一次恢复充电
        self.state_publish_timer = self.create_timer(1800.0, self.publish_state)

        # add mqtt
        self.main_board = True # 主控板状态MQTT
        self.imu_sensor = True # IMU传感器状态MQTT
        self.motor_driver = True # 电机驱动器状态MQTT

        self.robot_cmd_subscription = self.create_subscription(
            String,
            "robot_cmd",
            self.status_callback,
            10
        )
        # 1. 创建服务客户端（与charging.py中的服务名对应）
        # 充电控制服务客户端（自定义服务类型）
        self.cli_start_charge = self.create_client(ChargeControl, 'start_charging')
        self.cli_stop_charge = self.create_client(ChargeControl, 'stop_charging')

        # 数据查询服务客户端（标准Trigger服务类型）
        self.cli_query_volt_curr = self.create_client(Trigger, 'query_volt_curr')
        self.cli_query_fault = self.create_client(Trigger, 'query_fault_code')

        # 等待服务端上线（超时5秒）
        # self.wait_for_services()

        self.get_logger().info("电机控制节点启动成功，已连接充电服务")
        self.auto_enable_startup_motors()

    def auto_enable_startup_motors(self):
        """初始 ENABLE 状态下初始化电机并保持步科滚刷失能。"""
        if not self.motor_auto_enable:
            return
        motor_ids = tuple(self.motor_ctrl.motor_ids)
        if self._initialize_control_motors(motor_ids=motor_ids):
            self._configure_enabled_state()
            self.publish_state()
            self.get_logger().info("初始 ENABLE 状态下电机零速初始化完成")
        else:
            self.switch_state('z', urgent=True)
            self.get_logger().error("电机启动初始化失败，保持 DISABLE")

    def _initialize_control_motors(self, **options):
        if self.brush_use_kinco:
            options["enable_kinco"] = False
            if self._kinco_brush is not None:
                self._kinco_brush.request(BrushAction.DISABLE, urgent=True)
                self._kinco_brush.wait_idle()
        initialized = self.motor_ctrl.initialize_motors(**options)
        if initialized and self._kinco_brush is not None:
            self._kinco_brush.reset_fault()
        return initialized

    def _configure_enabled_state(self):
        """统一启动和手动 ENABLE 的状态标记、方向定时器及 0.5 秒发布周期。"""
        self._brush_test_armed = True
        self.complete_state = False
        self._disable_publish_countdown = 0
        if self.direction_timer is not None:
            self.direction_timer.cancel()
            self.direction_timer = None
        if self.state_publish_timer is not None:
            self.state_publish_timer.cancel()
        self.state_publish_timer = self.create_timer(0.5, self.publish_state)
        self.get_logger().info("[ROSNode] 进入ENABLE状态，状态发布周期为0.5秒")

    def wait_for_services(self):
        """等待所有充电服务上线"""
        services = [
            ('start_charging', self.cli_start_charge),
            ('stop_charging', self.cli_stop_charge),
            ('query_volt_curr', self.cli_query_volt_curr),
            ('query_fault_code', self.cli_query_fault)
        ]

        for srv_name, cli in services:
            if not cli.wait_for_service(timeout_sec=5.0):
                self.get_logger().warn(f"等待服务 {srv_name} 超时，继续运行（服务可能未启动）")
                # 移除 rclpy.shutdown() 以避免上下文无效
    def gps_callback(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            self.get_logger().warn("GPS信号无效")
            return

        status_map = {1: "弱", 2: "差分", 3: "RTK", 4: "RTK固定解"}
        if msg.status.status in status_map:
            self.get_logger().debug(f"GPS状态：{status_map[msg.status.status]}")

        self.rtk_position_status = msg.status.status
        self.current_lon = msg.longitude
        self.current_lat = msg.latitude

    def wtrtk_callback(self, msg: WTRTK) -> None:
        """订阅 /wtrtk_data，提取姿态与定位/定向状态。"""
        self.angle_x = msg.angle_x
        self.angle_y = msg.angle_y
        self.rtk_position_status = msg.position_status
        self.wtrtk_position_status = msg.position_status
        self.rtk_orientation_status = msg.fix_status
        self.rtk_position_data_valid = msg.position_data_valid

    def haversine_distance(self, lon1: float, lat1: float, lon2: float, lat2: float) -> float:
        """计算两个GPS坐标的大圆距离（米）"""
        R = 6371000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
        return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    def bearing_to_target(self, lon1: float, lat1: float, lon2: float, lat2: float) -> float:
        """计算从点1到点2的方位角（度，0=北，90=东）"""
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dlambda = math.radians(lon2 - lon1)
        y = math.sin(dlambda) * math.cos(phi2)
        x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
        bearing_rad = math.atan2(y, x)
        return (math.degrees(bearing_rad) + 360) % 360

    def is_laser_timeout(self) -> bool:
        if self.last_laser_update_time <= 0.0:
            return True
        return (time.time() - self.last_laser_update_time) > LASER_DATA_TIMEOUT

    def build_error_code(self) -> int:
        error = 0
        if any(code != 0 for code in self.motor_fault_codes):
            error |= ERROR_MOTOR_FAULT
        # if self.laser_no_response or self.is_laser_timeout():
        #     error |= ERROR_LASER_TIMEOUT
        error |= self.rtk_error_code & (
            ERROR_RTK_NOT_FIXED
            | ERROR_RTK_TIMEOUT
            | ERROR_HEADING_STABILITY_TIMEOUT
            | ERROR_CALIB_TIMEOUT
            | ERROR_CALIB_HEADING_NOT_REACHED
        )
        if self.low_battery_warning:
            error |= ERROR_LOW_BATTERY
        if self.auto_cleaning_low_battery_fault:
            error |= ERROR_AUTO_CLEANING_LOW_BATTERY
        if self.loading_timeout_error:
            error |= ERROR_LOADING_TIMEOUT
        if self.current_stall_fault:
            error |= ERROR_TOTAL_OVERCURRENT
        if self.geofence_fault_latched:
            error |= ERROR_GEOFENCE_OUTSIDE
        return error

    def _has_active_motor_command(self) -> bool:
        """Return whether any wheel or brush has a non-zero commanded speed."""
        return any(
            abs(float(speed)) > 0.1
            for speed in (
                self.current_left_speed,
                self.current_right_speed,
                self.brush_speed,
            )
        )

    def _check_total_current_protection(self) -> None:
        """Latch HOLD when battery output current stays above the safe limit."""
        if self.battery_current is None or self.current_stall_fault:
            self.total_current_monitor.reset()
            return
        enabled = self._has_active_motor_command() and self.current_status not in (
            "HOLD", "DISABLE"
        )
        triggered = self.total_current_monitor.update(
            self.battery_current,
            enabled=enabled,
            now=time.monotonic(),
        )
        if not triggered:
            return
        self._latch_current_stall_fault(
            source="battery_total",
            current=self.battery_current,
        )

    def _latch_current_stall_fault(
        self, source: str, current: float, motor_id: Optional[int] = None
    ) -> None:
        """Stop and latch the shared over-current protection state."""
        if self.current_stall_fault:
            return
        self.current_stall_fault = True
        self.current_stall_fault_source = source
        self.current_stall_fault_motor_id = motor_id
        self.current_stall_fault_current = abs(float(current))
        self.total_current_fault = source == "battery_total"
        self.total_current_fault_current = (
            self.current_stall_fault_current if self.total_current_fault else 0.0
        )
        if source == "battery_total":
            detail = "电池总电流"
            threshold = self.total_current_monitor.threshold
            duration = self.total_current_monitor.duration
        else:
            detail = f"滚刷电机{motor_id}电流"
            monitor = self.brush_current_monitors[motor_id]
            threshold = monitor.threshold
            duration = monitor.duration
        self.get_logger().error(
            f"[MotorProtection] {detail}超过{threshold:.2f}A并持续"
            f"{duration:.2f}s，"
            f"当前{self.current_stall_fault_current:.2f}A，停车并进入HOLD，"
            f"故障码=0x{ERROR_TOTAL_OVERCURRENT:02X}"
        )
        for monitor in self.brush_current_monitors.values():
            monitor.reset()
        self.total_current_monitor.reset()
        self.set_motors_speed(0.0, 0.0)
        self.set_brush_speed(0.0)
        self.switch_state("h")
        self.publish_state()

    def _clear_current_stall_fault(self) -> None:
        """Clear the latched current protection after an explicit recovery command."""
        self.current_stall_fault = False
        self.current_stall_fault_source = None
        self.current_stall_fault_motor_id = None
        self.current_stall_fault_current = 0.0
        self.total_current_fault = False
        self.total_current_fault_current = 0.0
        self.total_current_monitor.reset()
        for monitor in self.brush_current_monitors.values():
            monitor.reset()
        self._brush_current_anomaly_last_log_time.clear()

    def _check_brush_current_protection(self) -> None:
        """Monitor commanded brush motors using fresh AIMOTOR current samples."""
        if self.current_stall_fault:
            for monitor in self.brush_current_monitors.values():
                monitor.reset()
            return

        feedback_by_id = {
            int(motor["id"]): motor
            for motor in self.get_motor_feedback_snapshot()
            if "id" in motor
        }
        command_by_id = {}
        for motor in self.motor_ctrl.motors:
            try:
                command_by_id[int(motor["id"])] = float(
                    motor.get("velocity", self.brush_speed)
                )
            except (KeyError, TypeError, ValueError, OverflowError):
                continue

        now = time.monotonic()
        for motor_id, monitor in self.brush_current_monitors.items():
            feedback = feedback_by_id.get(motor_id, {})
            try:
                current = feedback.get("actual_current")
                current = None if current is None else float(current)
                sample_age = float(feedback.get("current_sample_age_sec", -1.0))
            except (TypeError, ValueError, OverflowError):
                current = None
                sample_age = -1.0
            sample_fresh = (
                current is not None
                and math.isfinite(current)
                and math.isfinite(sample_age)
                and 0.0 <= sample_age <= self.brush_current_sample_max_age_sec
            )
            enabled = abs(command_by_id.get(motor_id, 0.0)) > 0.1
            triggered = monitor.update(
                current if current is not None else 0.0,
                enabled=enabled,
                now=now,
                sample_fresh=sample_fresh,
            )

            if (
                enabled
                and sample_fresh
                and abs(current) > monitor.threshold
            ):
                last_log = self._brush_current_anomaly_last_log_time.get(
                    motor_id, float("-inf")
                )
                if now - last_log >= self.brush_current_anomaly_log_interval_sec:
                    self.get_logger().warn(
                        f"[MotorProtection] 滚刷电流异常：电机{motor_id} "
                        f"实际电流={current:+.2f}A，阈值={monitor.threshold:.2f}A，"
                        f"持续={monitor.elapsed(now):.1f}s/"
                        f"{monitor.duration:.1f}s"
                    )
                    self._brush_current_anomaly_last_log_time[motor_id] = now

            if triggered:
                self._latch_current_stall_fault(
                    source="brush_motor",
                    current=current,
                    motor_id=motor_id,
                )
                return

    def _check_current_protection(self) -> None:
        """Check the battery total current using one latched stop path.

        Individual brush current feedback remains available for telemetry, but
        it is not used for automatic stopping because the field readings are
        not reliable enough for protection decisions.
        """
        self._check_total_current_protection()


    def magnetic_error_callback(self, msg: Float32):
        self.magnetic_error = float(msg.data)
        self.magnetic_last_time = time.time()
        self.magnetic_valid = True

    @staticmethod
    def _magnetic_center_candidate(mask: int):
        """判断磁条是否进入纠偏中心区域，允许边缘传感器同时保持有效。"""
        center_bits = mask & 0x3C
        edge_bits = mask & 0xC3
        if not center_bits and not mask:
            return False, None

        weights = {
            0x01: -3.0,
            0x02: -1.0,
            0x04: -0.5,
            0x08: -0.2,
            0x10: 0.2,
            0x20: 0.5,
            0x40: 1.0,
            0x80: 3.0,
        }
        active_weights = [weight for bit, weight in weights.items() if mask & bit]
        if not active_weights:
            return False, None

        center_error = sum(active_weights) / len(active_weights)
        # 两侧最外缘传感器均未触发时，认为磁条已在可跟踪中心区域；
        # 即使只有0x04/0x20等单点，也继续行走并按误差向几何中心修正。
        if not edge_bits:
            return True, center_error
        # 0x04/0x20（误差±0.5）属于边缘信号，必须继续搜索中心；
        # 0x0C/0x1C/0x18等组合才进入中心跟踪和直线后退。
        return abs(center_error) <= 0.4, center_error

    def _magnetic_precise_candidate(self, mask: int, center_error: Optional[float]) -> bool:
        """按加权位置误差判断精准中心，兼容1cm窄线的相邻位组合。"""
        return (
            center_error is not None
            and bool(mask & 0x3C)
            and abs(center_error) <= self.magnetic_precise_error_threshold
        )

    def _magnetic_search_phase_from_mask(self, mask: int) -> str:
        """按磁条误差方向选择朝中心搜索的方向，覆盖内侧传感器信号。"""
        weights = {
            0x01: -3.0,
            0x02: -1.0,
            0x04: -0.5,
            0x08: -0.2,
            0x10: 0.2,
            0x20: 0.5,
            0x40: 1.0,
            0x80: 3.0,
        }
        active_weights = [weight for bit, weight in weights.items() if mask & bit]
        if active_weights:
            error = sum(active_weights) / len(active_weights)
            if error < -0.15:
                return "LEFT_SEARCH"
            if error > 0.15:
                return "RIGHT_SEARCH"
        return "RIGHT_SEARCH"

    def _magnetic_search_duration_from_mask(self, mask: int) -> float:
        """外侧信号需要更大的摆幅，避免一直贴在边缘。"""
        if ((mask & 0xC0) and not (mask & 0x3C)) or (
                (mask & 0x03) and not (mask & 0x3C)):
            return 4.0
        if mask in (0xC0, 0x03):
            return 3.0
        return self.magnetic_search_duration

    def _disable_if_docked_while_enabled(self, mask):
        """ENABLE 下连续满足末端磁条条件时复用进仓完成停机与充电流程。"""
        if (not self.enable_magnetic_navigation
                or self.current_status != "ENABLE"
                or mask.bit_count() < self.magnetic_loading_end_active_bits):
            self._magnetic_enabled_dock_count = 0
            return False
        self._magnetic_enabled_dock_count += 1
        if self._magnetic_enabled_dock_count < self.magnetic_loading_end_count_required:
            return False
        self._magnetic_enabled_dock_count = 0
        self.finish_loading_process()
        return True

    def _magnetic_takeover_sample(self, mask: int) -> bool:
        """磁条样本是否已可作为进仓的引导源。

        中心样本直接可用。边缘样本只有在同时满足"阵列内侧有响应"和
        "加权误差在可纠正范围内（≤2个传感器间距）"时才算可用：此时差速
        纠偏能把车体拉回中心；只剩最外侧单点（0x01/0x80 或 0x02/0x40
        单点）说明磁条已偏出一整个传感器间距，靠边缘信号回正会左右来回
        摆，必须交回 GPS/短距平移处理。
        """
        if not mask:
            return False
        center_candidate, center_error = self._magnetic_center_candidate(mask)
        if center_candidate:
            return True
        return (
            center_error is not None
            and bool(mask & 0x3C)
            and abs(center_error) <= self.magnetic_takeover_error_limit
        )

    def _update_loading_gps_magnetic_count(self, raw_mask: int) -> None:
        """累计GPS进仓阶段连续可用的磁条样本，其他阶段清零。

        NAV_TO_GPS 阶段沿用旧的严格判据（中心且误差≤0.4），因为该阶段
        车身还在倒车接近，接管过早会把远端磁条横向切开当成纵向磁条。
        到点后的阶段用统一的可跟踪判据。
        """
        gps_phases = {
            "LOADING_NAV_TO_GPS",
            "LOADING_TURN",
            "LOADING_POS_RECOVER",
        }
        if (
            not self.enable_magnetic_navigation
            or self.current_status != "LOADING"
            or not self.is_in_bin_process
            or self.bin_process_paused
            or getattr(self, "loading_phase", None) not in gps_phases
        ):
            self.magnetic_gps_exit_count = 0
            return
        sample = self._magnetic_takeover_sample(raw_mask)
        if self.loading_phase == "LOADING_NAV_TO_GPS":
            center_candidate, center_error = self._magnetic_center_candidate(raw_mask)
            sample = (
                center_candidate
                and center_error is not None
                and bool(raw_mask & 0x3C)
                and abs(center_error) <= self.magnetic_precise_error_threshold
            )
        self.magnetic_gps_exit_count = (
            self.magnetic_gps_exit_count + 1 if sample else 0
        )

    def _loading_nav_direction(
        self, target_bearing: float
    ) -> Tuple[bool, float]:
        """按进仓目标航向选择行驶方向，并返回航向对准误差。

        配置航向只用于判断前进/后退；实际对准方向取当前位置到目标点的
        运动方向，后退时将车头航向反向，避免近点 GPS 方位跳变造成绕点转向。
        """
        dock_heading = self.loading_turn_target_deg
        relative_bearing = (target_bearing - dock_heading + 180.0) % 360.0 - 180.0
        use_backward = abs(relative_bearing) > 90.0
        self._nav_use_backward = use_backward
        align_heading = self._loading_nav_drive_heading(target_bearing)
        align_error = self.get_heading_error(align_heading)
        return use_backward, align_error

    def _loading_nav_drive_heading(self, target_bearing: float) -> float:
        """Return the vehicle heading that moves toward the loading point."""
        reverse_offset = 180.0 if self._nav_use_backward else 0.0
        return (target_bearing + reverse_offset + 180.0) % 360.0 - 180.0

    def _load_loading_approach_distance(self, value) -> float:
        """解析进仓前置点距离，非法值回退为0米（不追加前置点）。"""
        try:
            distance_m = float(value)
        except (TypeError, ValueError):
            distance_m = 0.0
        if not math.isfinite(distance_m) or distance_m < 0.0:
            self.get_logger().warning(
                "[LOADING] loading_approach_distance_m无效，将使用0米"
            )
            return 0.0
        return distance_m

    def _build_loading_approach_point(self) -> Optional[Tuple[float, float]]:
        """沿 loading_gps 航向正方向生成前置点，与 rtk_nav 追加航点一致。"""
        distance_m = getattr(self, "loading_approach_distance_m", 0.0)
        if distance_m <= 0.0 or not getattr(self, "loading_gps", None):
            return None
        lon, lat, heading = self.loading_gps[:3]
        if lon == 0.0 and lat == 0.0:
            return None
        return offset_latlon_by_heading(lon, lat, heading, distance_m)

    def _loading_nav_target(self) -> Tuple[float, float]:
        """当前 LOADING_NAV_TO_GPS 目标：前置点阶段返回前置点，否则返回真实进仓点。"""
        if self._loading_approach_pending and self.loading_approach_point:
            return self.loading_approach_point
        return (self.loading_gps[0], self.loading_gps[1])

    def _loading_nav_arrive_threshold(self) -> float:
        if self._loading_approach_pending and self.loading_approach_point:
            return LOADING_APPROACH_ARRIVE_THRESHOLD
        return NAV_ARRIVE_THRESHOLD

    def _reset_loading_nav_align(self, current_time: float, gps_dist: float) -> None:
        self._nav_sub_phase = "ALIGN"
        self._nav_align_stable_count = 0
        self._nav_align_start_time = current_time
        self._nav_drive_heading = None
        self._nav_realign_done = gps_dist <= NAV_REALIGN_DIST

    def _lock_pos_recover_heading(self, gps_dist: float) -> None:
        """位置恢复进入时锁定一次目标航向，避免逐周期追噪声方位。

        前进/后退选择仍然来自实时方位（只看是否超过90°，对噪声不敏感）；
        目标航向在近距离改用配置的进仓航向，因为 2~4cm 基线上的方位角
        在 RTK 噪声下可以漂几十度，追它会让车头原地来回转直到超时。
        """
        target_bearing = self.bearing_to_target(
            self.current_lon, self.current_lat,
            self.loading_gps[0], self.loading_gps[1])
        use_backward, _ = self._loading_nav_direction(target_bearing)
        self._pos_recover_use_backward = use_backward
        if gps_dist < self._pos_recover_bearing_trust_dist:
            self._pos_recover_locked_heading = self.loading_turn_target_deg
        else:
            self._pos_recover_locked_heading = self._loading_nav_drive_heading(
                target_bearing
            )
        trust_live_bearing = gps_dist >= self._pos_recover_bearing_trust_dist
        self.get_logger().info(
            f"[LOADING] 位置恢复锁定目标航向{self._pos_recover_locked_heading:.1f}°"
            f"（偏移{gps_dist:.2f}m，"
            f"{'实时方位可信' if trust_live_bearing else '近距离用配置进仓航向'}），"
            f"{'后退' if use_backward else '前进'}"
        )

    def _handoff_to_magnetic_loading_if_ready(self, current_time: float) -> bool:
        """确认磁条可跟踪后切入磁导航后退阶段。

        判定顺序固定为"磁条优先"：只要磁条可用、车头已按进仓航向对准，
        就结束 GPS 寻点。位置恢复阶段不再要求 ``yaw_stable_count >= 2``
        （该计数只在转向阶段累加，进入位置恢复时被清零，永远不可能满足），
        改用当前航向误差直接判定，避免"有磁条却一直原地转"。
        """
        mask_age = (time.monotonic() - self.magnetic_mask_update_time
                    if self.magnetic_mask_update_time is not None else None)
        if (
            not self.enable_magnetic_navigation
            or self.bin_process_paused
            or self.loading_phase not in (
                "LOADING_NAV_TO_GPS", "LOADING_TURN", "LOADING_POS_RECOVER"
            )
            or mask_age is None or not 0.0 <= mask_age <= 0.5
            or not self.magnetic_raw_mask
            or self.imu_yaw_deg is None
        ):
            return False

        gps_dist = self.haversine_distance(
            self.current_lon, self.current_lat,
            self.loading_gps[0], self.loading_gps[1]
        )
        if self.magnetic_gps_exit_count < self.magnetic_gps_exit_required:
            return False
        if self.loading_phase == "LOADING_NAV_TO_GPS":
            target_bearing = self.bearing_to_target(
                self.current_lon, self.current_lat,
                self.loading_gps[0], self.loading_gps[1]
            )
            approach_heading = self._loading_nav_drive_heading(target_bearing)
            heading_error = abs(self.get_heading_error(approach_heading))
            if (not self._nav_use_backward
                    or gps_dist > self.magnetic_gps_exit_max_dist
                    or heading_error > self.magnetic_gps_exit_heading_tol):
                return False
        else:
            # 到点后的阶段：车头已按进仓航向对准、并且已在磁条捕获区内，
            # 磁导航才是比GPS更准的引导源。
            if gps_dist > self.magnetic_takeover_max_dist:
                return False
            heading_error = abs(self.get_heading_error(self.loading_turn_target_deg))
            if heading_error > self.magnetic_takeover_heading_tol:
                return False

        self.set_motors_speed(0.0, 0.0)
        handoff_phase = self.loading_phase
        self.magnetic_heading_target_yaw = self.loading_turn_target_deg
        self.loading_phase = "LOADING_DIRECT_BACKWARD"
        self.loading_direct_start_time = current_time
        self.loading_direct_elapsed = 0.0
        self.loading_direct_last_update_time = current_time
        self.loading_direct_motion_active = False
        self.loading_countdown_started = False
        self.magnetic_search_phase = self._magnetic_search_phase_from_mask(
            self.magnetic_raw_mask
        )
        self.magnetic_search_phase_start = current_time
        self.magnetic_search_reference_yaw = self.imu_yaw_deg
        self.magnetic_search_recover_target_yaw = None
        self.magnetic_search_active_duration = (
            self._magnetic_search_duration_from_mask(self.magnetic_raw_mask)
        )
        self.magnetic_gps_exit_count = 0
        self._pos_recover_drift_count = 0
        self._pos_recover_locked_heading = None
        self.get_logger().info(
            f"[LOADING] 磁条接管（{handoff_phase}阶段，"
            f"mask=0x{self.magnetic_raw_mask:02X}, 距进仓点={gps_dist:.2f}m, "
            f"航向误差={heading_error:.1f}°），结束GPS寻点，切换磁导航后退进仓"
        )
        return True

    def magnetic_mask_callback(self, msg: UInt16):
        raw_mask = int(msg.data) & 0xFF
        self.magnetic_raw_mask = raw_mask
        sample_time = time.monotonic()
        if (self.magnetic_mask_update_time is None
                or not 0.0 <= sample_time - self.magnetic_mask_update_time <= 0.5):
            self.magnetic_gps_exit_count = 0
        self.magnetic_mask_update_time = sample_time
        self._update_loading_gps_magnetic_count(raw_mask)
        if self.current_status == "LOADING" and self.loading_countdown_started:
            if raw_mask == 0:
                # 后退阶段复用最近一次有效磁条状态，持续后退纠偏；
                # 直到末端横向磁条连续3次、每次至少6点触发才允许完成。
                raw_mask = self.magnetic_last_nonzero_mask
            else:
                self.magnetic_loading_zero_count = 0
        self.magnetic_mask = raw_mask
        if self.magnetic_mask:
            self.magnetic_last_nonzero_mask = self.magnetic_mask
            self.magnetic_last_nonzero_time = time.time()
        if self._disable_if_docked_while_enabled(raw_mask):
            return
        # 进仓完成后会切到DISABLE；如果设备重启时已经停在末端横向磁条上，
        # 没有新的MQTT上升沿也应允许通过本地磁导航电平启动充电。
        dock_charge_blocked_after_full = (
            self.is_charge_paused
            and self.last_charge_stop_time > 0.0
        )
        if (
            self.current_status == "DISABLE"
            and self.magnetic_mask.bit_count() >= self.magnetic_loading_end_active_bits
            and not dock_charge_blocked_after_full
        ):
            self._request_charge_if_docked("本地磁导航末端电平")
        # 磁条搜索/中心判定只属于进仓流程。节点启动、DISABLE、ENABLE、
        # 出仓或普通遥控阶段仍保留最新 mask 供状态上报，但不得更新搜索
        # 阶段、中心稳定计数或触发纠偏，避免初始化时误打印并启动 RIGHT_SEARCH。
        if self.current_status != "LOADING" or not self.is_in_bin_process:
            return
        was_tracking_ready = self.magnetic_tracking_ready
        if (
            self.current_status == "LOADING"
            and self.loading_countdown_started
            and self.magnetic_mask.bit_count() >= self.magnetic_loading_end_active_bits
        ):
            self.magnetic_loading_end_count += 1
            if self.magnetic_loading_end_count >= self.magnetic_loading_end_count_required:
                self.magnetic_loading_complete_pending = True
        else:
            self.magnetic_loading_end_count = 0
        center_candidate, center_error = self._magnetic_center_candidate(self.magnetic_mask)
        # 中心区域用于持续纠偏；精准触发按加权位置误差判断，
        # 兼容窄线在相邻传感器之间跳变的情况。
        precise_candidate = self._magnetic_precise_candidate(
            self.magnetic_mask, center_error
        )
        # 窄磁条在相邻传感器之间跳变时，已建立的中心跟踪允许更宽的
        # 暂态误差滞回；否则 0x70 这类组合会在单个采样周期内直接触发搜索。
        if (
            was_tracking_ready
            and not center_candidate
            and center_error is not None
            and bool(self.magnetic_mask & 0x3C)
            and abs(center_error) <= 0.6
        ):
            center_candidate = True
        if center_candidate:
            self.magnetic_center_count += 1
            self.magnetic_center_lost_count = 0
            if self.magnetic_center_count >= 3:
                if not self.magnetic_tracking_ready:
                    self.magnetic_center_ready_time = time.time()
                self.magnetic_tracking_ready = True
        if precise_candidate:
            self.magnetic_precise_lost_count = 0
            self.magnetic_precise_count += 1
            if self.magnetic_precise_count >= self.magnetic_precise_required:
                if not self.magnetic_precise_ready:
                    self.magnetic_precise_ready_time = time.time()
                    # 精准中心确认后，车头必须对准配置的进仓航向再开始后退。
                    if self.magnetic_heading_target_yaw is None:
                        self.magnetic_heading_target_yaw = self.loading_turn_target_deg
                self.magnetic_precise_ready = True
        elif self.magnetic_precise_ready:
            # 窄线跨过相邻采样位时保留短暂锁定，避免后退控制在0x0C/0x1C间反复切换。
            self.magnetic_precise_lost_count += 1
            if self.magnetic_precise_lost_count >= self.magnetic_precise_lost_limit:
                self.magnetic_precise_count = 0
                self.magnetic_precise_ready = False
                self.magnetic_precise_ready_time = None
        else:
            self.magnetic_precise_count = 0
            self.magnetic_precise_ready = False
            self.magnetic_precise_ready_time = None
        now = time.time()
        if not center_candidate:
            # 只有完全无信号(mask=0)才做短暂保持；非零边缘信号必须立即进入
            # 对应方向搜索，避免把0x70/0x04这类边缘信号当成中心微调。
            keep_tracking = (
                was_tracking_ready
                and self.magnetic_mask == 0
                and self.magnetic_center_lost_count < self.magnetic_center_lost_limit
            )
            if keep_tracking:
                self.magnetic_center_lost_count += 1
                center_candidate = True
            else:
                if self.magnetic_mask:
                    desired_phase = self._magnetic_search_phase_from_mask(self.magnetic_mask)
                    # 同一边缘信号持续期间保持原搜索计时，不能每个采样周期重置，
                    # 否则搜索永远无法走到 recover 阶段。
                    if (
                        self.magnetic_search_phase not in (
                            "RIGHT_RECOVER", "LEFT_RECOVER", "BACKWARD_RETRY"
                        )
                        and (
                            self.magnetic_search_phase != desired_phase
                            or self.magnetic_search_phase_start <= 0.0
                        )
                    ):
                        self.magnetic_search_phase = desired_phase
                        self.magnetic_search_active_duration = (
                            self._magnetic_search_duration_from_mask(self.magnetic_mask)
                        )
                        self.magnetic_search_phase_start = now
                        self.magnetic_search_reference_yaw = self.imu_yaw_deg
                        self.magnetic_search_recover_target_yaw = None
                        self.get_logger().info(
                            f"[LOADING][MagneticSearch] 边缘信号mask=0x{self.magnetic_mask:02X}，"
                            f"立即开始{self.magnetic_search_phase}"
                        )
                self.magnetic_center_count = 0
                self.magnetic_center_lost_count = 0
                self.magnetic_tracking_ready = False
                self.magnetic_center_ready_time = None
                self.magnetic_precise_count = 0
                self.magnetic_precise_ready = False
                self.magnetic_precise_ready_time = None
                self.magnetic_precise_lost_count = 0
        if now - self.magnetic_last_log_time >= 0.5:
            self.get_logger().debug(
                f"[Magnetic] mask=0x{self.magnetic_mask:02X} "
                f"bits={self.magnetic_mask:08b} center_candidate={center_candidate} "
                f"error={center_error} "
                f"stable={self.magnetic_center_count}/3 ready={self.magnetic_tracking_ready} "
                f"precise_candidate={precise_candidate} "
                f"precise={self.magnetic_precise_count}/{self.magnetic_precise_required} "
                f"precise_ready={self.magnetic_precise_ready}"
            )
            self.magnetic_last_log_time = now

    def magnetic_error_data(self) -> str:
        bits = f"{self.magnetic_mask:08b}"
        return bits[::-1]

    def magnetic_valid_callback(self, msg: Bool):
        self.magnetic_valid = bool(msg.data)
        if not self.magnetic_valid:
            self.magnetic_error = None

    def get_magnetic_correction(self, reverse: bool = False) -> Optional[float]:
        """Return bounded correction for the two straight loading/unloading phases."""
        if not self.enable_magnetic_navigation or not self.magnetic_valid or self.magnetic_error is None:
            return None
        if time.time() - self.magnetic_last_time > 0.25:
            return None
        correction = self.magnetic_kp * self.magnetic_error
        if reverse:
            correction = -correction
        return max(-self.magnetic_max_correction, min(self.magnetic_max_correction, correction))

    def imu_heading_callback(self, msg:Float32):
        """IMU航向回调 - 新增时间戳，过滤旧数据"""
        self.imu_yaw_deg = msg.data
        self.last_imu_update_time = time.time()  # 记录最新更新时间
        # 确保角度归一化到[-180, 180]
        self.imu_yaw_deg = (self.imu_yaw_deg + 180) % 360 - 180

    def charge_resume_callback(self):
        # 充电停止条件判断（使用存储的传感器状态）
        if self.is_charging:
            # 条件1：电压电流条件
            if self.charging_v >= 54.2 and 1.0 <= self.charging_i <= 2.7:
                self.get_logger().info("[ROSNode] 充电完成（电压电流条件）")
                self.stop_charge_async()
                self.is_charge_paused = True
                self.last_charge_stop_time = self.get_clock().now().nanoseconds / 1e9
                self.get_logger().info(f"[ROSNode] 充电已暂停，等待电量低于{self.charge_resume_threshold}%时恢复充电")
            # 条件2：故障码从非9变为9（满充保护）
            elif self.charging_fault == 9 and self.last_charging_fault != 9:
                self.get_logger().info("[ROSNode] 充电完成（故障码9-满充保护）")
                # self.stop_charge_async()
                self.is_charging = False  # 更新充电状态
                self.is_charge_paused = True
                self.last_charge_stop_time = self.get_clock().now().nanoseconds / 1e9
                self.get_logger().info(f"[ROSNode] 充电已暂停，等待电量低于{self.charge_resume_threshold}%时恢复充电")

        if self.is_charge_paused and self.battery_remaining is not None:
            if self.current_status != "DISABLE":
                self.is_charge_paused = False
                self.charge_resume_count = 0
            elif self.battery_remaining <= self.charge_resume_threshold:
                current_time = self.get_clock().now().nanoseconds / 1e9
                if current_time - self.last_charge_stop_time >= 60.0:
                    if not self.is_charging:
                        if current_time - self.last_charge_resume_time >= 360.0:
                            if self.charging_i > 1.0:
                                self.get_logger().info(
                                    f"[ROSNode] 检测到充电电流{self.charging_i:.2f}A>1.0A，已在充电，跳过启动充电"
                                )
                                self.is_charge_paused = False
                            else:
                                self.get_logger().info(
                                    f"[ROSNode] 电量{self.battery_remaining}%低于阈值"
                                    f"{self.charge_resume_threshold}%，检查磁导航到位条件后尝试恢复充电"
                                    f"（第{self.charge_resume_count + 1}次）"
                                )
                                if self._request_charge_if_docked("电量恢复"):
                                    self.last_charge_resume_time = current_time
                    else:
                        self.get_logger().info("[ROSNode] 充电已在进行中，清除充电暂停标志")
                        self.is_charge_paused = False
    def _validate_manual_drive_speed_parameter(self, parameter):
        from rcl_interfaces.msg import SetParametersResult

        for item in parameter:
            if item.name != "manual_drive_speed_scale":
                continue
            value = float(item.value)
            if not 0.01 <= value <= MAX_MANUAL_DRIVE_SPEED_SCALE:
                return SetParametersResult(
                    successful=False,
                    reason=(
                        "manual_drive_speed_scale must be between 0.01 and "
                        f"{MAX_MANUAL_DRIVE_SPEED_SCALE}"
                    ),
                )
            self.manual_drive_speed_scale = value
        return SetParametersResult(successful=True)

    def timer_callback(self):
        self._service_manual_takeover()
        if (self.geofence_fault_latched and self.geofence_recovery_active
                and time.monotonic() - self.geofence_recovery_last_time
                > self.geofence_recovery_heartbeat_timeout_sec):
            self.geofence_recovery_active = False
            self.rtk_left_speed = self.rtk_right_speed = 0.0
            self.set_motors_speed(0.0, 0.0)
            self.switch_state("h")
        if getattr(self, "brush_use_kinco", False):
            self._service_kinco_motion()
        elif getattr(self, "_rtk_motion_deadline", None) is not None:
            self._service_legacy_rtk_motion()
        # 检查CAN串口是否正常打开
        if not self.motor_ctrl.bus:
            self.get_logger().warn("[ROSNode] CAN串口连接断开，尝试重连...")
            self.motor_ctrl.reconnect_can_bus()
        # AIMotor 驱动由当前控制节点主动轮询，并发布最新反馈话题。
        self.motor_ctrl.poll_feedback()
        # can_motor_driver 未加入执行器，其自身定时器不会运行；统一由控制
        # 节点推进里程计，持续发布 /odom 和 /motor/drive_twist。
        self.motor_ctrl.update_odometry()
        self._check_current_protection()
        if self.current_stall_fault:
            # 故障锁存期间屏蔽所有控制源，直到显式恢复命令清除故障。
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)
            state_msg = String()
            state_msg.data = str(self.current_status)
            self.state_pub.publish(state_msg)
            return
        brush_test_running = self._service_enable_brush_test()
        if self.is_laser_timeout():
            now = time.time()
            if now - self.last_laser_timeout_log_time >= 10.0:
                # self.get_logger().warn("[Laser] 激光距离话题超时，未收到最新laser_distance数据")
                self.last_laser_timeout_log_time = now

        # ═══════════════════════════════════════════════════════════
        # Web 遥控器 MANUAL 模式：最高优先级，独占控制
        # 收到 [Web] MANUAL 后激活，[Web] AUTO 后释放
        # 此模式下忽略所有其他控制来源（键盘/MQTT/RTK/rc_control）
        # ═══════════════════════════════════════════════════════════
        if self.web_control_active:
            if self.boundary_test_control_active:
                self._stop_boundary_test_control("WEB_REMOTE_TAKEOVER")
            self.current_control_mode = "WEB_REMOTE"

            # 防跌落边界保护：按实际轮速方向判断，不能依赖键盘状态；
            # Web 遥控速度独立于 current_status。
            if self._wheel_command_blocked_by_sensors(
                self.web_rc_left_speed, self.web_rc_right_speed
            ):
                self.set_motors_speed(0.0, 0.0)
                self.set_brush_speed(0.0)
            # 进出仓流程暂停
            elif self.is_in_bin_process:
                self.set_motors_speed(0.0, 0.0)
                self.set_brush_speed(0.0)
            else:
                # 应用 Web 遥控器速度（带超时保护）
                if time.time() - self.web_rc_last_update < self.web_rc_timeout:
                    self.set_motors_speed(self.web_rc_left_speed, self.web_rc_right_speed)
                    if not brush_test_running:
                        self.set_brush_speed(self.web_rc_brush_speed)
                else:
                    if self.current_left_speed != 0.0 or self.current_right_speed != 0.0:
                        self.get_logger().warn("[WebRC] 速度数据超时，自动停车")
                    self.set_motors_speed(0.0, 0.0)
                    if not brush_test_running:
                        self.set_brush_speed(
                            0.0 if self.brush_use_kinco else self.web_rc_brush_speed
                        )

            # 发布控制模式
            mode_msg = String()
            mode_msg.data = "WEB_REMOTE"
            self.mode_pub.publish(mode_msg)

            # 发布状态
            state_msg = String()
            state_msg.data = str(self.current_status)
            self.state_pub.publish(state_msg)
            return  # ★ 跳过所有后续控制逻辑

        # self.current_control_mode = self.sbus_remote.control_mode
        if self.rc_control:
            self.current_control_mode = "NORMAL"
        elif self.rc_control == False and self.current_control_mode != "AUTO_CLEANING":
            self.current_control_mode = "NORMAL"
            # self.get_logger().info(f"{self.current_control_mode}")

        # 1. 发布当前控制模式（给RTK节点）
        mode_msg = String()
        mode_msg.data = self.current_control_mode if isinstance(self.current_control_mode, str) else "NORMAL"
        self.mode_pub.publish(mode_msg)
        # self.publish_rc_channels()

        if self.boundary_test_control_active:
            if (
                self.current_control_mode != "NORMAL"
                or self.current_status not in ("ENABLE", "HOLD")
                or self.rc_control
                or self.is_in_bin_process
            ):
                self._stop_boundary_test_control("CONTROL_TAKEOVER")
                self.set_motors_speed(0.0, 0.0)
                state_msg = String()
                state_msg.data = str(self.current_status)
                self.state_pub.publish(state_msg)
                return

            if time.monotonic() - self.boundary_test_last_update > self.boundary_test_timeout:
                self._stop_boundary_test_control("COMMAND_TIMEOUT")
                self.set_motors_speed(0.0, 0.0)
                state_msg = String()
                state_msg.data = str(self.current_status)
                self.state_pub.publish(state_msg)
                return

            if (
                self.last_io_update_time <= 0.0
                or time.monotonic() - self.last_io_update_time > 0.5
            ):
                self._stop_boundary_test_control("IO_TIMEOUT")
                self.set_motors_speed(0.0, 0.0)
                state_msg = String()
                state_msg.data = str(self.current_status)
                self.state_pub.publish(state_msg)
                return

            direction = self.boundary_test_direction
            if direction is None or direction in self.blocked_directions:
                self.set_motors_speed(0.0, 0.0)
            else:
                self.set_motors_speed(
                    self.boundary_test_left_speed,
                    self.boundary_test_right_speed,
                )
            state_msg = String()
            state_msg.data = str(self.current_status)
            self.state_pub.publish(state_msg)
            return

        # 进出仓流程的暂停/恢复逻辑：
        # - 当正在进/出仓（is_in_bin_process=True）且当前控制模式不等于流程发起时，暂停流程；
        # - 当控制模式恢复到流程发起模式时，恢复流程；
        # 暂停时不取消定时器，仅停止电机并在 handler 中短路，从而可在回到原模式后继续。
        if self.is_in_bin_process:
            # 如果尚未记录来源模式，则以当前模式作为来源
            if self.bin_process_origin_mode is None:
                self.bin_process_origin_mode = self.current_control_mode

            if self.current_control_mode != self.bin_process_origin_mode:
                # 需要暂停进/出仓流程
                if not self.bin_process_paused:
                    self.get_logger().info(f"[ROSNode] 进/出仓流程暂停（从{self.bin_process_origin_mode}切换到{self.current_control_mode}）")
                    # 停止电机以便人工/其他模式接管
                    try:
                        self.set_motors_speed(0.0, 0.0)
                        self.set_brush_speed(0.0)
                    except Exception:
                        pass
                    self.bin_process_paused = True
                # 当暂停时，让其他模式的控制逻辑继续（例如 REMOTE、RTK_NAV），不返回
            else:
                # 回到来源模式 -> 恢复流程（如果之前暂停过）
                if self.bin_process_paused:
                    self.get_logger().info(f"[ROSNode] 进/出仓流程恢复（回到{self.bin_process_origin_mode}）")
                    self.bin_process_paused = False
                # 继续执行下面的控制分支

        # 2. 按控制模式执行不同逻辑（仅非进出仓状态生效）
        # if self.current_control_mode == "REMOTE":
        #     try:
        #         ch2_norm = self.sbus_remote.get_channel_normalized(ch_idx=2)  # 前进后退
        #         ch0_norm = self.sbus_remote.get_channel_normalized(ch_idx=0)  # 左右旋转

        #         ch2_norm = 0.0 if abs(ch2_norm) < DEAD_ZONE else ch2_norm
        #         ch0_norm = 0.0 if abs(ch0_norm) < DEAD_ZONE else ch0_norm

        #         forward_backward_right = ch2_norm * MAX_SPEED * CH2_SENSITIVITY
        #         forward_backward_left = -forward_backward_right

        #         rotate_left_right = -ch0_norm * MAX_SPEED * CH3_SENSITIVITY

        #         left_speed_target = forward_backward_left + rotate_left_right
        #         right_speed_target = forward_backward_right + rotate_left_right

        #         left_speed = max(MIN_SPEED, min(MAX_SPEED, left_speed_target))
        #         right_speed = max(MIN_SPEED, min(MAX_SPEED, right_speed_target))

        #         self.set_motors_speed(left_speed, right_speed)
        #         ch6_norm = self.sbus_remote.get_channel_normalized(ch_idx=6)
        #         ch6_norm =1.0 if ch6_norm > 0.5 else 0.0  # 阈值判断
        #         brush_speed = ch6_norm * BRUSH_SPEED
        #         # self.get_logger().info(f"[ROSNode] 刷: {brush_speed:.2f}")
        #         self.set_brush_speed(brush_speed)
        #     except Exception as e:
        #         self.get_logger().warn(f"[ROSNode] 获取遥控器速度失败：{e}")
        #         self.set_motors_speed(0.0, 0.0)
        #         self.set_brush_speed(0.0)

        if self.current_control_mode == "NORMAL":
            # Web 遥控器控制（rc_control=True 时优先使用串口解析的连续速度）
            if self.rc_control:
                if time.time() - self.web_rc_last_update < self.web_rc_timeout:
                    if self._wheel_command_blocked_by_sensors(
                        self.web_rc_left_speed, self.web_rc_right_speed
                    ):
                        self.set_motors_speed(0.0, 0.0)
                        self.set_brush_speed(0.0)
                    else:
                        self.set_motors_speed(self.web_rc_left_speed, self.web_rc_right_speed)
                        if not brush_test_running:
                            self.set_brush_speed(self.web_rc_brush_speed)
                else:
                    # 超时保护：超过阈值未收到遥控器数据则停车
                    self.set_motors_speed(0.0, 0.0)
                    if not brush_test_running:
                        self.set_brush_speed(
                            0.0 if self.brush_use_kinco else self.web_rc_brush_speed
                        )
            # 防跌落：传感器触发时仅禁止对应方向，其他方向正常可用
            elif self.current_status in self.blocked_directions:
                self.set_motors_speed(0.0, 0.0)
                self.set_brush_speed(0.0)
            elif self.current_status == "FORWARD":
                left_speed = -self.mqtt_control_speed * self.manual_drive_speed_scale
                right_speed = self.mqtt_control_speed * self.manual_drive_speed_scale
                self.set_motors_speed(left_speed, right_speed)
            elif self.current_status == "BACKWARD":
                left_speed = self.mqtt_control_speed * self.manual_drive_speed_scale
                right_speed = -self.mqtt_control_speed * self.manual_drive_speed_scale
                self.set_motors_speed(left_speed, right_speed)
            elif self.current_status == "LEFT":
                left_speed = self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
                right_speed = self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
                self.set_motors_speed(left_speed, right_speed)
            elif self.current_status == "RIGHT":
                left_speed = -self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
                right_speed = -self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
                self.set_motors_speed(left_speed, right_speed)
            elif self.current_status in ("OFFSET_LEFT", "OFFSET_RIGHT"):
                # OFFSET 由独立的50ms阶段定时器执行，避免主循环覆盖
                # SHIFT/RECENTER 两阶段的差速指令。
                pass
            elif self.current_status == "HOLD" or (
                self.current_status == "ENABLE" and brush_test_running
            ):
                left_speed = 0.0
                right_speed = 0.0
                self.set_motors_speed(left_speed, right_speed)
        elif self.current_control_mode == "AUTO_CLEANING":
            if self._rtk_auto_pause:
                left_speed = 0.0
                right_speed = 0.0
                if not getattr(self, "brush_use_kinco", False):
                    self.set_brush_speed(0.0)
            else:
                left_speed = self.rtk_left_speed
                right_speed = self.rtk_right_speed
            self.set_motors_speed(left_speed, right_speed)
            self.get_logger().debug(f"[RTKControl] 左轮：{left_speed:.2f}，右轮：{right_speed:.2f}")
        state_msg = String()
        state_msg.data = str(self.current_status)
        self.state_pub.publish(state_msg)

    def keyboard_callback(self, msg: String) -> None:
        """键盘控制回调（新增RTK模式切换）"""
        key = msg.data.strip().lower()

        # Web 遥控器 MANUAL 模式：独占控制，屏蔽所有键盘指令
        if self.web_control_active:
            self.get_logger().warn(
                f"[WebRC] MANUAL模式独占控制中，忽略键盘指令: {key} "
                f"(发送 [Web] AUTO 退出MANUAL模式)"
            )
            return

        if self.boundary_test_control_active and key in STATE_DICT:
            self._stop_boundary_test_control("KEYBOARD_TAKEOVER")
            self.set_motors_speed(0.0, 0.0)
            if key == "h":
                self.switch_state(key)
            else:
                self.get_logger().warn(
                    f"[BoundaryTest] 键盘指令 {key!r} 取消测试控制；"
                    "请确认机器人停稳后再操作"
                )
            return

        # 模式切换指令
        if key == 'r':
            # 切换到RTK导航模式（进出仓状态下禁止切换）
            if not self.is_in_bin_process:
                if not self._check_post_calib_recovery_auto_entry():
                    return
                fault_cleared = False
                if self.current_stall_fault:
                    self._clear_current_stall_fault()
                    fault_cleared = True
                    self.get_logger().info(
                        "[MotorProtection] 重新进入AUTO_CLEANING，清除电流保护锁存并恢复清扫"
                    )
                if self.current_control_mode != "AUTO_CLEANING":
                    if getattr(self, "brush_use_kinco", False):
                        self._cancel_kinco_motion()
                    else:
                        self._rtk_motion_deadline = None
                        self.rtk_left_speed = self.rtk_right_speed = 0.0
                self._brush_test_wheel_hold = False
                self.current_control_mode = "AUTO_CLEANING"
                self._rtk_motion_timeout_reported = False
                self.get_logger().info(f"[ROSNode] 控制模式切换：→ AUTO_CLEANING")
                if fault_cleared:
                    self.publish_state()
            else:
                self.get_logger().warn("[ROSNode] 正在进出仓，禁止切换到RTK模式")
        elif key == 'n':
            # 切回普通模式
            self.current_control_mode = "NORMAL"
            if getattr(self, "brush_use_kinco", False):
                self._cancel_kinco_motion()
            self.get_logger().info(f"[ROSNode] 控制模式切换：→ NORMAL")
        elif key == 'm':
            # 切换到遥控器模式（已废弃，切到NORMAL）
            self.current_control_mode = "NORMAL"
            if getattr(self, "brush_use_kinco", False):
                self._cancel_kinco_motion()
            self.get_logger().info(f"[ROSNode] 控制模式切换：→ NORMAL (原REMOTE已废弃)")
        # 原有状态切换逻辑（仅非RTK模式生效）
        elif key in STATE_DICT:
            if self.current_control_mode != "AUTO_CLEANING":
                self._release_rc_for_manual_command(
                    STATE_DICT[key], source="键盘指令")
                self.switch_state(key)
            else:
                self.get_logger().warn("[ROSNode] 当前为RTK导航模式，忽略键盘状态指令")
        else:
            self.get_logger().warn(f"[ROSNode] 无效键盘指令：{key}，支持指令：{list(STATE_DICT.keys()) + ['r(RTK)', 'n(普通)', 'm(遥控)']}")

    def rtk_speed_callback(self, msg: Vector3):
        """传统 RTK 指令从接收时刻起限时有效，零轮速立即下发。"""
        if (
            self.current_control_mode != "AUTO_CLEANING"
            or self.current_status in ("DISABLE", "START", "LOADING") or self.is_in_bin_process
            or self.web_control_active or self.rc_control
            or self.current_stall_fault or (self.geofence_fault_latched
                and (not getattr(self, "geofence_recovery_active", False)
                     or time.monotonic() - self.geofence_recovery_last_time
                     > self.geofence_recovery_heartbeat_timeout_sec))
        ):
            return
        left, right, brush = float(msg.x), float(msg.y), float(msg.z)
        if self.geofence_fault_latched:
            brush = 0.0
        if self._rtk_auto_pause or not all(math.isfinite(speed) for speed in (left, right, brush)):
            left = right = brush = 0.0
        self.rtk_left_speed, self.rtk_right_speed = left, right
        self._rtk_motion_deadline = time.monotonic() + RTK_MOTION_MAX_AGE
        if not (left or right):
            self.set_motors_speed(0.0, 0.0)
        self.set_brush_speed(brush)

    def _service_legacy_rtk_motion(self):
        """终止过期指令，或在清扫交出底盘控制权时清除旧指令。"""
        auto_active = (
            self.current_control_mode == "AUTO_CLEANING"
            and self.current_status not in ("DISABLE", "START", "LOADING") and not self.is_in_bin_process
            and not self.web_control_active and not self.rc_control
        )
        if auto_active and time.monotonic() < self._rtk_motion_deadline:
            return
        if auto_active and getattr(self, "_rtk_auto_pause", False):
            self._rtk_motion_deadline = None
            self.rtk_left_speed = self.rtk_right_speed = 0.0
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)
            self._rtk_motion_timeout_reported = False
            return
        last_command_zero = not (self.rtk_left_speed or self.rtk_right_speed)
        self._rtk_motion_deadline = None
        self.rtk_left_speed = self.rtk_right_speed = 0.0
        if auto_active:
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)
            if last_command_zero:
                # 轮速指令本来就是零，RTK短暂断流不应升级为HOLD；
                # 导航节点的rtk_timeout状态机负责暂停并在数据恢复后继续。
                self._rtk_motion_timeout_reported = False
                now = time.monotonic()
                if now - getattr(self, "_last_zero_stale_cmd_log", 0.0) >= 5.0:
                    self._last_zero_stale_cmd_log = now
                    self.get_logger().warn(
                        "[RTK] 运动指令超时但轮速已为零，保持AUTO停车等待数据恢复"
                    )
                return
            if not getattr(self, "_rtk_motion_timeout_reported", False):
                self._rtk_motion_timeout_reported = True
                self.rtk_error_code |= ERROR_RTK_TIMEOUT
                self.get_logger().error(
                    f"[RTK] 运动指令超时（超过{RTK_MOTION_MAX_AGE:.1f}s未更新），"
                    f"已停车并切换HOLD，上报故障码{ERROR_RTK_TIMEOUT}"
                )
                self.switch_state("h")
                self.publish_state()

    def _enable_brush_test_can_run(self):
        if (
            not self.enable_brush_test
            or not self._brush_test_armed
            or self.current_control_mode not in ("NORMAL", "WEB_REMOTE")
            or self.boundary_test_control_active
            or self.is_in_bin_process
            or self.current_stall_fault
            or self.geofence_fault_latched
            or self.current_status in self.blocked_directions
        ):
            return False
        if self.current_status == "RC_ENABLE" and (
            self.rc_previous_status == "DISABLE"
            or (self.rc_previous_status == "HOLD" and not self._brush_test_wheel_hold)
        ):
            return False
        if self.web_control_active or (
            self.rc_control and time.time() - self.web_rc_last_update < self.web_rc_timeout
        ):
            if self._wheel_command_blocked_by_sensors(
                self.web_rc_left_speed, self.web_rc_right_speed
            ):
                return False
        return self.current_status in (
            "ENABLE", "FORWARD", "BACKWARD", "LEFT", "RIGHT", "RC_ENABLE"
        ) or (
            self.current_status == "HOLD" and self._brush_test_wheel_hold
        )

    def _service_enable_brush_test(self):
        if self._enable_brush_test_can_run():
            self.set_brush_speed(
                KINCO_DEFAULT_BRUSH_SPEED_RPM if self.brush_use_kinco
                else AIMOTOR_DEFAULT_BRUSH_SPEED_RPM,
                enable_test=True,
            )
            self._enable_brush_test_active = True
            return True
        elif self._enable_brush_test_active:
            self._enable_brush_test_active = False
            if not self.brush_use_kinco:
                self.set_brush_speed(0.0)
        return False

    def _kinco_brush_can_run(self, source):
        if source == "enable_test":
            return self._enable_brush_test_can_run()
        if (
            self.current_status in ("DISABLE", "START", "LOADING")
            or self.is_in_bin_process or self.current_stall_fault
            or self.geofence_fault_latched
        ):
            return False
        if source == "rtk":
            return (
                self.current_control_mode == "AUTO_CLEANING"
                and not self.web_control_active and not self.rc_control
                and not self._rtk_auto_pause
            )
        return (
            self.current_control_mode != "AUTO_CLEANING"
            and (self.web_control_active or self.rc_control)
            and time.time() - self.web_rc_last_update < self.web_rc_timeout
        )

    def rtk_motion_callback(self, msg: RtkMotionCommand):
        if (
            self.current_control_mode != "AUTO_CLEANING" or self.web_control_active
            or self.rc_control or self.current_status in ("DISABLE", "START", "LOADING")
            or self.is_in_bin_process or self.current_stall_fault
            or (self.geofence_fault_latched
                and (not getattr(self, "geofence_recovery_active", False)
                     or time.monotonic() - self.geofence_recovery_last_time
                     > self.geofence_recovery_heartbeat_timeout_sec))
        ):
            return
        stamp = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1_000_000_000
        if stamp <= self._rtk_motion_stamp or not 0.0 <= age < RTK_MOTION_MAX_AGE:
            return
        speeds = (msg.left_rpm, msg.right_rpm, msg.brush_rpm)
        if not all(math.isfinite(speed) for speed in speeds):
            self._cancel_kinco_motion()
            return
        try:
            action = BrushAction(msg.brush_action)
        except ValueError:
            self._cancel_kinco_motion()
            return
        if self.geofence_fault_latched:
            action = BrushAction.DISABLE
        lifetime = RTK_MOTION_MAX_AGE - age
        self._rtk_motion_stamp = stamp
        self._rtk_motion_deadline = time.monotonic() + lifetime
        if self._rtk_auto_pause:
            self.rtk_left_speed = self.rtk_right_speed = 0.0
            if action == BrushAction.RUN:
                action = BrushAction.HOLD_ZERO
        else:
            self.rtk_left_speed = max(-WHEEL_HARD_LIMIT_RPM, min(WHEEL_HARD_LIMIT_RPM, msg.left_rpm))
            self.rtk_right_speed = max(-WHEEL_HARD_LIMIT_RPM, min(WHEEL_HARD_LIMIT_RPM, msg.right_rpm))
        if not (self.rtk_left_speed or self.rtk_right_speed):
            self.set_motors_speed(0.0, 0.0)
        if self._kinco_brush is not None:
            speed = limit_kinco_brush_speed(msg.brush_rpm, self.kinco_brush_speed_rpm)
            if action == BrushAction.RUN and speed == 0.0:
                action = BrushAction.HOLD_ZERO
            self._kinco_brush.request(
                action, speed if action == BrushAction.RUN else 0.0,
                source="rtk" if action == BrushAction.RUN else None,
                valid_for=lifetime if action != BrushAction.DISABLE else None,
            )

    def _cancel_kinco_motion(self, *, urgent=False):
        self._rtk_motion_stamp = self.get_clock().now().nanoseconds
        self._rtk_motion_deadline = None
        self.rtk_left_speed = self.rtk_right_speed = 0.0
        if self._kinco_brush is not None:
            self._kinco_brush.request(BrushAction.DISABLE, urgent=urgent)
        self.set_motors_speed(0.0, 0.0)

    def _service_kinco_motion(self):
        if self._kinco_brush is not None:
            self.brush_speed = self._kinco_brush.speed
            if self._kinco_brush.fault and self.current_status != "DISABLE":
                self.get_logger().error(f"[KincoBrush] {self._kinco_brush.fault}，转 DISABLE")
                self.switch_state("z", urgent=True)
                return
        deadline = self._rtk_motion_deadline
        if deadline is None:
            return
        if self.current_control_mode != "AUTO_CLEANING" or self.web_control_active or self.rc_control:
            self._cancel_kinco_motion()
        elif getattr(self, "_rtk_auto_pause", False):
            self._cancel_kinco_motion()
            self._rtk_motion_timeout_reported = False
        elif time.monotonic() >= deadline:
            if not (self.rtk_left_speed or self.rtk_right_speed):
                # 轮速指令已为零时仅停止滚刷，不升级为HOLD；
                # 导航的rtk_timeout状态机负责暂停并在数据恢复后继续。
                self._cancel_kinco_motion()
                self._rtk_motion_timeout_reported = False
                now = time.monotonic()
                if now - getattr(self, "_last_zero_stale_cmd_log", 0.0) >= 5.0:
                    self._last_zero_stale_cmd_log = now
                    self.get_logger().warn(
                        "[KincoBrush] RTK运动指令超时但轮速已为零，"
                        "保持AUTO并停止滚刷等待数据恢复"
                    )
                return
            self._cancel_kinco_motion()
            self.rtk_error_code |= ERROR_RTK_TIMEOUT
            self.get_logger().error(
                f"[KincoBrush] RTK运动指令超时（超过{RTK_MOTION_MAX_AGE:.1f}s未更新），"
                f"已停车并切换HOLD，上报故障码{ERROR_RTK_TIMEOUT}"
            )
            self.switch_state("h")
            self.publish_state()

    def web_rc_speed_callback(self, msg: Vector3):
        """订阅 Web 遥控器解析节点发布的速度指令。

        手动指令接管RC控制后，摇杆继续发送非零轮速即视为主动接管，
        自动恢复RC控制权；零速帧只更新缓存，不打断手动FORWARD等状态。
        """
        left_speed = float(msg.x)
        right_speed = float(msg.y)
        self.web_rc_left_speed = left_speed
        self.web_rc_right_speed = right_speed
        self.web_rc_brush_speed = float(msg.z)
        self.web_rc_last_update = time.time()
        if (not self.rc_control and not self.web_control_active
                and not self.is_in_bin_process
                and self.current_status != "DISABLE"
                and max(abs(left_speed), abs(right_speed)) >= RC_MANUAL_TAKEOVER_MIN_RPM):
            self._activate_rc_control(source="摇杆指令")

    def web_rc_control_callback(self, msg: Bool):
        """订阅 Web 遥控器控制权状态（MANUAL=独占 / AUTO=释放）"""
        was_active = self.web_control_active
        keep_brush = self._enable_brush_test_can_run()
        self.web_control_active = msg.data
        if was_active != self.web_control_active:
            if getattr(self, "brush_use_kinco", False) and not keep_brush:
                self._cancel_kinco_motion()
            if self.web_control_active:
                self.get_logger().info("[WebRC] 🟢 收到 MANUAL，Web 遥控器独占控制已激活")
            else:
                self.get_logger().info("[WebRC] 🔴 收到 AUTO，Web 遥控器控制权已释放")
                # 释放控制权后立即停车，等待后续指令
                self.set_motors_speed(0.0, 0.0)
                if not keep_brush:
                    self.set_brush_speed(0.0)

    def _publish_boundary_test_status(self, status: str):
        msg = String()
        msg.data = status
        self.boundary_test_status_pub.publish(msg)

    def _stop_boundary_test_control(self, reason: str):
        was_active = self.boundary_test_control_active
        self.boundary_test_control_active = False
        self.boundary_test_left_speed = 0.0
        self.boundary_test_right_speed = 0.0
        self.boundary_test_direction = None
        self.boundary_test_last_update = 0.0
        self._publish_boundary_test_status(reason)
        if was_active:
            self.get_logger().info(f"[BoundaryTest] 专用控制已停止：{reason}")

    def boundary_test_control_callback(self, msg: Bool):
        if not msg.data:
            self._stop_boundary_test_control("STOPPED")
            self.set_motors_speed(0.0, 0.0)
            return

        if (
            self.current_control_mode != "NORMAL"
            or self.current_status not in ("ENABLE", "HOLD")
            or self.web_control_active
            or self.rc_control
            or self.is_in_bin_process
            or self.last_io_update_time <= 0.0
            or time.monotonic() - self.last_io_update_time > 0.5
            or self.sensors_status != 0
        ):
            self._publish_boundary_test_status("REJECTED_NOT_READY")
            self.get_logger().warn(
                "[BoundaryTest] 拒绝专用速度控制：需 NORMAL 模式、ENABLE/HOLD 状态，"
                "且无遥控接管或进出仓流程"
            )
            return

        self.boundary_test_control_active = True
        self.boundary_test_left_speed = 0.0
        self.boundary_test_right_speed = 0.0
        self.boundary_test_direction = None
        self.boundary_test_last_update = time.monotonic()
        self._publish_boundary_test_status("ACTIVE")
        self.get_logger().warn(
            "[BoundaryTest] 专用差速测试控制已激活；命令超时或控制权变化将停车"
        )

    def boundary_test_speed_callback(self, msg: Vector3):
        if not self.boundary_test_control_active:
            return

        try:
            left_speed = float(msg.x)
            right_speed = float(msg.y)
            direction_code = int(round(float(msg.z)))
        except (TypeError, ValueError, OverflowError):
            self._stop_boundary_test_control("INVALID_COMMAND")
            self.set_motors_speed(0.0, 0.0)
            return

        if (
            not math.isfinite(left_speed)
            or not math.isfinite(right_speed)
            or direction_code not in (-1, 0, 1)
            or abs(float(msg.z) - direction_code) > 1e-6
            or max(abs(left_speed), abs(right_speed)) > MAX_SPEED
        ):
            self._stop_boundary_test_control("INVALID_COMMAND")
            self.set_motors_speed(0.0, 0.0)
            return

        if direction_code == 0 and (abs(left_speed) > 1e-6 or abs(right_speed) > 1e-6):
            self._stop_boundary_test_control("INVALID_STOP_COMMAND")
            self.set_motors_speed(0.0, 0.0)
            return

        self.boundary_test_left_speed = left_speed
        self.boundary_test_right_speed = right_speed
        self.boundary_test_direction = {
            1: "FORWARD",
            -1: "BACKWARD",
            0: None,
        }[direction_code]
        self.boundary_test_last_update = time.monotonic()

    def rtk_nav_status_callback(self, msg: String):
        """按结构化RTK状态区分可自动恢复和人工介入暂停。"""
        try:
            payload = json.loads(msg.data)
            nav_status = str(payload["nav_state"]).strip()
            seq = payload["seq"]
            if isinstance(seq, bool) or not isinstance(seq, int):
                raise ValueError("seq must be an integer")
            if seq <= self._last_rtk_nav_state_seq:
                self.get_logger().debug(
                    f"[RTKNavStatus] 忽略过期导航状态: seq={seq}, "
                    f"last_seq={self._last_rtk_nav_state_seq}")
                return
            self._last_rtk_nav_state_seq = seq
            pause_reason = payload.get("pause_reason")
            auto_resume = bool(payload.get("auto_resume", False))
            self._rtk_post_calib_recovery_terminal = bool(
                payload.get("post_calib_recovery_terminal", False))
            raw_retry = payload.get("post_calib_recovery_retry_count", 0)
            self._rtk_post_calib_recovery_retry_count = (
                int(raw_retry)
                if isinstance(raw_retry, (int, float))
                and not isinstance(raw_retry, bool)
                else 0
            )
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            # 与仍发布纯字符串的旧版 rtk_nav 共存时，PAUSE 保持人工介入的保守策略。
            if self._last_rtk_nav_state_seq >= 0:
                self.get_logger().warn("[RTKNavStatus] 忽略缺少序号的旧导航状态")
                return
            nav_status = msg.data.strip()
            pause_reason = "legacy_unstructured_pause" if nav_status == "PAUSE" else None
            auto_resume = False

        current_status = getattr(self, "current_status", "AUTO_CLEANING")
        if (
            nav_status not in ("IDLE", "COMPLETED", "PAUSE")
            and current_status != "AUTO_CLEANING"
        ):
            # 底盘处于HOLD/遥控/手动状态时，导航内部航段状态不代表当前执行状态。
            self.get_logger().debug(
                f"[RTKNavStatus] 底盘状态{current_status}，忽略导航航段状态{nav_status}")
            return

        if nav_status == "PAUSE":
            if (auto_resume and self.current_control_mode == "AUTO_CLEANING"
                    and not self.web_control_active and not self.rc_control):
                pause_reason = pause_reason or "unknown"
                log_pause = (
                    not self._rtk_auto_pause
                    or pause_reason != self._last_rtk_auto_pause_reason
                )
                self.nav_status = "PAUSE"
                self.rtk_pause_reason = pause_reason
                self._rtk_auto_pause = True
                self._last_rtk_auto_pause_reason = pause_reason
                self.rtk_left_speed = 0.0
                self.rtk_right_speed = 0.0
                self.set_motors_speed(0.0, 0.0)
                self.set_brush_speed(0.0)
                if log_pause:
                    self.get_logger().warn(
                        f"[RTKNavStatus] 自动恢复暂停: {pause_reason}，"
                        "保持AUTO_CLEANING并输出零速度")
                return

            self._rtk_auto_pause = False
            self._last_rtk_auto_pause_reason = None
            if (not auto_resume and self.current_control_mode == "AUTO_CLEANING"
                    and not self.web_control_active and not self.rc_control):
                self.nav_status = "PAUSE"
                self.rtk_pause_reason = pause_reason or "unknown"
                self.get_logger().warn(
                    f"[RTKNavStatus] 人工介入暂停: {pause_reason or 'unknown'}，"
                    "切换到底盘HOLD")
                self.switch_state('h')
                return
            if (not auto_resume
                    and getattr(self, "_rtk_post_calib_recovery_terminal", False)
                    and pause_reason == "post_calib_lateral_recovery_failed"):
                # 终态会在HOLD期间持续上报，保留原因供AUTO入口门控使用。
                self.nav_status = "PAUSE"
                self.rtk_pause_reason = pause_reason
                return

        self._rtk_auto_pause = False
        self.nav_status = nav_status
        self.rtk_pause_reason = None
        # self.get_logger().info(f"[RTKNavStatus] 当前导航状态：{self.nav_status}")
        if (
            self.nav_status == "COMPLETED"
            and self.current_control_mode == "AUTO_CLEANING"
            and not self.is_in_bin_process
        ):
            self.rtk_error_code = 0
            self.low_battery_warning = False
            self.auto_cleaning_low_battery_fault = False
            self._low_battery_manual_override = False
            self._manual_resume_pending = False
            self._manual_resume_override_armed = False
            self.loading_timeout_error = False
            self.geofence_fault_latched = False
            self.geofence_recovery_ready = False
            self.geofence_recovery_active = False
            if getattr(self, "brush_use_kinco", False):
                self._cancel_kinco_motion()
            if self.auto_cleaning_finish_to_loading:
                self.get_logger().info("[RTKNavStatus] RTK导航完成，切换到LOADING状态")
                self.current_control_mode = "NORMAL"  # 切换回普通模式
                self.switch_state('l')
            else:
                self.get_logger().info(
                    "[RTKNavStatus] RTK导航完成，测试开关关闭，跳过LOADING并保持HOLD"
                )
                self.current_control_mode = "NORMAL"
                self.switch_state('h')

    def rtk_error_callback(self, msg: Int16):
        self.rtk_error_code = msg.data & (
            ERROR_RTK_NOT_FIXED
            | ERROR_RTK_TIMEOUT
            | ERROR_HEADING_STABILITY_TIMEOUT
            | ERROR_CALIB_TIMEOUT
            | ERROR_CALIB_HEADING_NOT_REACHED
        )

    def geofence_fault_callback(self, msg: Int16):
        """Latch an RTK geofence fault and route the robot through HOLD."""
        if not self.enable_geofence:
            return
        if int(msg.data) & ERROR_GEOFENCE_OUTSIDE:
            was_latched = self.geofence_fault_latched
            self.geofence_fault_latched = True
            self.geofence_recovery_active = False
            self.nav_status = "PAUSE"
            self.geofence_recovery_ready = False
            self.rtk_left_speed = 0.0
            self.rtk_right_speed = 0.0
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)
            keep_auto_for_recovery = self.current_status == "AUTO_CLEANING"
            if not was_latched or self.current_status != "HOLD":
                self.get_logger().error(
                    f"[电子围栏] 收到越界故障码{ERROR_GEOFENCE_OUTSIDE}，"
                    f"{'保持AUTO并暂停导航' if keep_auto_for_recovery else '切换HOLD'}"
                )
                if not keep_auto_for_recovery:
                    self.switch_state("h")
                self.publish_state()

    def geofence_recovery_ready_callback(self, msg: Bool):
        """Track RTK confirmation that a latched fence stop is back inside."""
        self.geofence_recovery_ready = bool(msg.data)
        if self.geofence_recovery_ready:
            self.get_logger().info(
                "[电子围栏] RTK报告当前位置位于允许区域"
            )

    def geofence_recovery_complete_callback(self, msg: Bool):
        if (msg.data and self.geofence_fault_latched
                and self.current_control_mode == "AUTO_CLEANING"
                and (self.geofence_recovery_active
                     or self.geofence_recovery_ready)):
            self.geofence_fault_latched = False
            self.geofence_recovery_active = False
            self.geofence_recovery_ready = False
            self.publish_state()

    def geofence_auto_recovery_request_callback(self, msg: String) -> None:
        """Accept autonomous AUTO re-entry only from a stopped HOLD state."""
        if msg.data.strip() != "AUTO_CLEANING":
            return
        reasons = []
        if not self.enable_geofence:
            reasons.append("geofence_disabled")
        if not self.geofence_fault_latched:
            reasons.append("fault_not_latched")
        if self.current_status not in ("HOLD", "AUTO_CLEANING"):
            reasons.append(f"status={self.current_status}")
        if self.current_control_mode == "AUTO_CLEANING" and self.current_status != "AUTO_CLEANING":
            reasons.append("already_auto")
        if self.web_control_active:
            reasons.append("web_control_active")
        if self.rc_control:
            reasons.append("rc_control_active")
        if not reasons and not self._manual_takeover_chassis_stopped():
            reasons.append("chassis_not_stopped_or_feedback_stale")
        if reasons:
            now = time.monotonic()
            last = getattr(self, "_last_geofence_recovery_reject_log", 0.0)
            if now - last >= 2.0:
                self.get_logger().warn(
                    f"[电子围栏] 自动恢复请求暂缓：{','.join(reasons)}"
                )
                self._last_geofence_recovery_reject_log = now
            return
        self.get_logger().warn(
            "[电子围栏] 收到导航自动恢复请求，底盘已停稳，重新进入AUTO_CLEANING"
        )
        self.switch_state("r")

    def geofence_recovery_active_callback(self, msg: Bool):
        self.geofence_recovery_active = bool(
            msg.data and self.geofence_fault_latched
            and self.current_control_mode == "AUTO_CLEANING"
            and not self.web_control_active and not self.rc_control
        )
        if self.geofence_recovery_active:
            self.geofence_recovery_last_time = time.monotonic()
        else:
            self.rtk_left_speed = self.rtk_right_speed = 0.0
            self.set_motors_speed(0.0, 0.0)

    def cleaning_area_callback(self, msg: String):
        self.cleaning_area = msg.data.strip()

    def current_route_callback(self, msg: String):
        route_id = msg.data.strip()
        if not route_id:
            return
        if route_id == self.route_id:
            return
        self.route_id = route_id
        self.get_logger().info(f"[ROSNode] RTK当前路径已更新: {route_id}，同步发布MQTT状态")
        self.publish_state()

    def handle_route_change(self, route_id: str):
        """处理路径切换指令"""
        # 优先使用部署环境中的路径目录；兼容 route1 与 route_1 这类历史命名。
        route_id = str(route_id).strip()
        if route_id.lower().endswith(".txt"):
            route_id = route_id[:-4]
        # 启动时 rtk_path_file 由 run.launch.py 传入，路径切换必须沿用其目录。
        # 不能根据安装后的 motor_control/__file__ 推导源码目录。
        configured_path = str(getattr(self, "rtk_path_file", "") or "").strip()
        if configured_path:
            path_dir = os.path.dirname(os.path.abspath(configured_path))
        else:
            path_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "rtk_nav", "rtk_nav", "cleaning_path"))
        candidates = [os.path.join(path_dir, f"{route_id}.txt")]
        if not route_id.startswith("route_") and route_id.startswith("route"):
            candidates.append(os.path.join(path_dir, f"route_{route_id[5:]}.txt"))
        route_file = next((p for p in candidates if os.path.exists(p)), candidates[0])

        if not os.path.exists(route_file):
            self.get_logger().error(f"[ROSNode] 路径文件不存在: {route_id}，已检查: {candidates}")
            return
        if self.current_status != "DISABLE":
            self.get_logger().warn(
                f"[ROSNode] 当前状态不是DISABLE（当前状态：{self.current_status}），忽略路径切换指令"
            )
            return
        route_msg = String()
        route_msg.data = route_file
        self.rtk_path_file = route_file
        self.route_id = route_id
        self.geofence_fault_latched = False
        self.geofence_recovery_ready = False
        self.nav_status = "IDLE"
        self.route_change_pub.publish(route_msg)
        self.get_logger().info(f"[ROSNode] 已发布路径切换指令: {route_id} -> {route_file}")

    def handle_skip_to_area(self, area_name: str):
        """处理区域跳转指令：将区域名转发给 rtk_nav 执行航点跳转。

        仅允许在 HOLD 状态下下发跳转，等 AUTO_CLEANING 恢复后从目标区域开始导航。
        """
        if not area_name:
            self.get_logger().warn("[ROSNode] skip_to_area: 区域名为空")
            return
        if self.current_status != "HOLD":
            self.get_logger().warn(
                f"[ROSNode] skip_to_area: 当前状态={self.current_status}，"
                "仅允许在HOLD状态下跳转，已拒绝"
            )
            return

        area_msg = String()
        area_msg.data = area_name
        self.skip_area_pub.publish(area_msg)
        self.get_logger().info(f"[ROSNode] 已发布区域跳转指令: skip_to_area -> {area_name}")

    def io_data_callback(self, msg: UInt8):
        """实时更新传感器状态，并为手动控制和进出仓执行边界保护。"""
        self.last_io_update_time = time.monotonic()
        # 传感器位解析必须在所有控制模式下执行，sensors_status不能沿用旧值。
        # 低电平有效，bit=0表示触发，与rtk_nav保持一致。
        self.mid_left = (msg.data & 0x01) == 0x00
        self.mid_right = (msg.data & 0x02) == 0x00
        self.back_left = (msg.data & 0x04) == 0x00
        self.back_right = (msg.data & 0x08) == 0x00
        # sensors_status: bit=1 表示触发（供MQTT上报）
        self.sensors_status = (
            int(self.mid_left)
            | (int(self.mid_right) << 1)
            | (int(self.back_left) << 2)
            | (int(self.back_right) << 3)
        )

        if self.current_status == "DISABLE":
            self.confirmed_sensors.clear()
            self.blocked_directions.clear()
            self.boundary_active_count = 0
            self.boundary_clear_count = 0
            self.boundary_clear_since = None
            return

        # 仅自动清扫交由rtk_nav处理；进出仓即使从自动模式发起也必须
        # 执行本节点的方向保护，不能因流程标记而跳过防跌落。
        if self.current_control_mode == "AUTO_CLEANING" and not self.is_in_bin_process:
            self.confirmed_sensors.clear()
            self.blocked_directions.clear()
            self.boundary_clear_since = None
            return

        # ---- 4传感器快速停车保护（mid/back × 左右）----
        # 本帧触发的传感器列表
        active_set = set()
        if self.mid_left: active_set.add('mid_left')
        if self.mid_right: active_set.add('mid_right')
        if self.back_left: active_set.add('back_left')
        if self.back_right: active_set.add('back_right')
        num_active = len(active_set)
        # 防跌落是安全输入：任一传感器有效时，不再等待空间组合或多帧去抖。
        boundary_triggered = num_active > 0

        changed = False
        if boundary_triggered:
            # 首帧确认触发，立即更新方向限制并停车。
            self.boundary_active_count += 1
            self.boundary_clear_count = 0
            self.boundary_clear_since = None
            if self.boundary_active_count >= BOUNDARY_TRIGGER_CONFIRM_FRAMES:
                if active_set != self.confirmed_sensors:
                    self.confirmed_sensors = active_set
                    changed = True
                    self.get_logger().warn(
                        f"[Motor] 防跌落快触发：{sorted(active_set)}，"
                        f"mid=({self.mid_left},{self.mid_right}), back=({self.back_left},{self.back_right})")
        else:
            # 触边后需连续无触发达到时间阈值才清除，过滤短暂断续信号。
            self.boundary_active_count = 0
            self.boundary_clear_count += 1
            if self.boundary_clear_since is None:
                self.boundary_clear_since = time.monotonic()
            if (self.boundary_clear_count >= BOUNDARY_CLEAR_CONFIRM_FRAMES
                    and time.monotonic() - self.boundary_clear_since
                    >= BOUNDARY_CLEAR_STABLE_SEC):
                if self.confirmed_sensors:
                    released = self.confirmed_sensors.copy()
                    self.confirmed_sensors.clear()
                    changed = True
                    self.get_logger().info(
                        f"[Motor] 防跌落传感器稳定释放：{sorted(released)}，恢复所有方向"
                    )
                self.boundary_clear_since = None
                self.boundary_clear_count = 0

        if changed:
            self._update_blocked_directions()

    def _update_blocked_directions(self):
        """
        根据 confirmed_sensors 计算禁止的行驶方向。
        - 前部传感器(mid)触发 → 禁止 FORWARD
        - 后部传感器(back)触发 → 禁止 BACKWARD
        - 左侧传感器触发 → 禁止 LEFT
        - 右侧传感器触发 → 禁止 RIGHT
        被禁止的方向在 timer_callback 中会被忽略（等同HOLD）。
        """
        old = self.blocked_directions
        new = set()
        if 'mid_left' in self.confirmed_sensors or 'mid_right' in self.confirmed_sensors:
            new.add('FORWARD')
        if 'back_left' in self.confirmed_sensors or 'back_right' in self.confirmed_sensors:
            new.add('BACKWARD')
        if 'mid_left' in self.confirmed_sensors or 'back_left' in self.confirmed_sensors:
            new.add('LEFT')
        if 'mid_right' in self.confirmed_sensors or 'back_right' in self.confirmed_sensors:
            new.add('RIGHT')
        self.blocked_directions = new
        if (
            self.boundary_test_control_active
            and self.boundary_test_direction in self.blocked_directions
        ):
            self.set_motors_speed(0.0, 0.0)
        if old != new:
            self.get_logger().info(
                f"[Motor] 禁止方向更新：{sorted(old) if old else '无'} → {sorted(new) if new else '无'}，"
                f"confirmed_sensors={sorted(self.confirmed_sensors)}")
        if (
            self.current_status in self.blocked_directions
            or self._wheel_command_blocked_by_sensors(
                self.current_left_speed, self.current_right_speed
            )
        ):
            self.get_logger().warn(
                f"[Motor] 当前状态/轮速({self.current_status}, "
                f"{self.current_left_speed:.2f}/{self.current_right_speed:.2f})"
                "已被传感器禁止，立即停车")
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)

    def _wheel_command_blocked_by_sensors(self, left_speed: float, right_speed: float) -> bool:
        """按左右轮命令的平移/转向分量检查实时传感器禁止方向。

        轮速符号约定：前进为左负右正，后退为左正右负；原地左转为双正，
        原地右转为双负。弧线动作同时受平移方向和转向方向保护。
        """
        forward_component = (right_speed - left_speed) * 0.5
        turn_component = (left_speed + right_speed) * 0.5
        epsilon = 1e-6
        if forward_component > epsilon and "FORWARD" in self.blocked_directions:
            return True
        if forward_component < -epsilon and "BACKWARD" in self.blocked_directions:
            return True
        if turn_component > epsilon and "LEFT" in self.blocked_directions:
            return True
        if turn_component < -epsilon and "RIGHT" in self.blocked_directions:
            return True
        return False

    def voltage_to_soc(self, voltage):
        """
        13串三元锂电池 电压 → 电量百分比（非线性插值）
        :param voltage: 电池总电压 V
        :return: soc 电量百分比 0~100
        """
        # 电压-SOC 对应表（升序排列）
        volt_table = [37.7, 41.6, 43.5, 45.3, 47.1, 48.3, 49.2, 50.1, 50.9, 51.7, 52.5, 53.5, 54.6]
        soc_table =  [  0,    0,    5,   10,   20,   30,   40,   50,   60,   70,   80,   90,  100]

        # 越界处理
        if voltage >= 54.6:
            return 100
        if voltage <= 37.7:
            return 0

        # 非线性插值（找到区间，线性估算）
        for i in range(len(volt_table)-1):
            v_low = volt_table[i]
            v_high = volt_table[i+1]
            s_low = soc_table[i]
            s_high = soc_table[i+1]

            if v_low <= voltage <= v_high:
                # 区间内插值计算
                soc = s_low + (voltage - v_low) * (s_high - s_low) / (v_high - v_low)
                return round(soc, 1)

        return 0
    def battery_callback(self, msg):
        """订阅电池数据的回调函数（修正版）"""
        if len(msg.data) < 3:
            self.get_logger().warn("警告：订阅到的电池数据不完整，跳过解析")
            return

        self.battery_remaining = msg.data[0]  # 电池百分比
        self.battery_current = round(msg.data[1], 2)  # 总电流（索引1）
        self.battery_total_voltage = round(msg.data[2], 2)  # 总电压（索引2）
        self.battery_temperatures = round(msg.data[3], 1) # 温度（索引3）
        if self.battery_remaining >= self.cleaning_low_battery_threshold:
            self.low_battery_warning = False
        if self.battery_remaining >= self.auto_cleaning_low_battery_threshold:
            self.auto_cleaning_low_battery_fault = False
        elif should_pause_auto_cleaning_for_low_battery(
            self.current_control_mode,
            self.battery_remaining,
            self.auto_cleaning_low_battery_threshold,
            self.auto_cleaning_low_battery_fault,
            self._low_battery_manual_override,
        ):
            self.auto_cleaning_low_battery_fault = True
            self.rtk_left_speed = 0.0
            self.rtk_right_speed = 0.0
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)
            self.get_logger().error(
                f"[AUTO_CLEANING] 电量{self.battery_remaining:.1f}%低于清扫阈值"
                f"{self.auto_cleaning_low_battery_threshold:.1f}%，切换HOLD，"
                f"故障码=0x{ERROR_AUTO_CLEANING_LOW_BATTERY:02X}"
            )
            self.switch_state("h")
            self.publish_state()
    def charging_volt_curr_cb(self, msg: Float32MultiArray):
        """订阅充电电压电流数据的回调函数"""
        if len(msg.data) < 2:
            self.get_logger().warn("警告：订阅到的充电数据不完整，跳过解析")
            return

        self.charging_v = round(msg.data[0], 2) if msg.data[0] else 0.0  # 充电电压（索引0）
        self.charging_i = round(msg.data[1], 2) if msg.data[1] else 0.0  # 充电电流（索引1）
        if self.current_status == "DISABLE" and self.charging_i <= 1.0:
            self.is_charging = False
            self.is_charge_paused = True
        # self.battery_remaining = self.voltage_to_soc(self.charging_v) if self.charging_v > 0 else 0.0  # 电池百分比估计

    def charging_fault_code_cb(self, msg: Int16):
        """订阅充电故障代码的回调函数"""
        self.charging_fault = msg.data  # 故障代码（整数）
        # 补充中途故障后切换状态：
        if self.charging_fault != 0x00 and self.charging_fault != self.last_charging_fault:
            self.get_logger().info(f"故障码更新为{self.charging_fault}，设置充电暂停")
            self.is_charging = False
            self.is_charge_paused = True
        self.last_charging_fault = self.charging_fault  # 保存上一次的故障码

    def motor_fault_callback(self, msg: Float32MultiArray):
        """Confirm live faults before stopping; stale messages must not reset healthy drives."""
        motor_count = len(self.motor_ctrl.motors)
        if len(msg.data) < motor_count:
            self.get_logger().warn(
                f"电机故障码数据不完整：收到{len(msg.data)}路，期望{motor_count}路"
            )
            return

        previous_fault_codes = self.motor_fault_codes
        self.motor_fault_codes = [int(msg.data[i]) for i in range(motor_count)]
        fault_codes = self.motor_fault_codes
        active_fault_ids = []
        status_unconfirmed = False
        fault_str = ""
        motor_names = {1: "左轮", 2: "右轮", 3: "滚刷1", 4: "滚刷2"}
        for i, code in enumerate(fault_codes):
            if code != 0:
                motor_id = self.motor_ctrl.motors[i]["id"]
                status_word = self.motor_ctrl.read_motor_status_word(motor_id)
                if status_word is not None and not status_word & 0x0008:
                    self.motor_fault_codes[i] = 0
                    self.get_logger().info(
                        f"[MotorControl] 忽略已恢复的电机{motor_id}旧故障0x{code:04X}，"
                        f"当前6041=0x{status_word:04X}"
                    )
                    continue
                if status_word is None:
                    status_unconfirmed = True
                else:
                    active_fault_ids.append(motor_id)
                motor_name = motor_names.get(motor_id, f"电机{motor_id}")
                fault_str += f"{motor_name}:0x{code:04X}; "

        if active_fault_ids or status_unconfirmed:
            self.get_logger().warn(
                f"[MotorControl] 电机故障或状态无法确认: {fault_str}，转 DISABLE"
            )
            if self.current_status != "DISABLE":
                self.switch_state('z', urgent=True)
            elif (getattr(self, "_kinco_brush", None) is not None
                    and self._kinco_brush.wheel_motion_blocked
                    and self._kinco_brush.fault is None):
                self._cancel_kinco_motion(urgent=True)
            if getattr(self, "_kinco_brush", None) is not None:
                self._kinco_brush.wait_idle()
            for motor_id in active_fault_ids:
                if not self.motor_ctrl.motor_clear_fault(motor_id):
                    self.get_logger().error(f"电机{motor_id}清除故障指令发送失败")

        if self.motor_fault_codes != previous_fault_codes:
            self.publish_state()

    def motor_feedback_callback(self, msg: Float32MultiArray):
        """缓存 AIMotor 发布的最新反馈话题数据。"""
        values = list(msg.data)
        motor_count = len(self.motor_ctrl.motors)
        feedback = parse_motor_feedback_values(values, motor_count)
        if feedback is None:
            self.get_logger().warn(
                f"[Motor] 忽略格式错误的反馈话题：收到{len(values)}个值，"
                f"期望每台电机5或8个值，共{motor_count}台"
            )
            return

        received_monotonic = time.monotonic()
        with self._motor_feedback_topic_lock:
            previous_fault_details = [
                (
                    motor.get("id"),
                    motor.get("manufacturer_fault_code", 0),
                )
                for motor in self._motor_feedback_topic
            ]
            self._motor_feedback_topic = feedback
            self._motor_feedback_topic_received_monotonic = received_monotonic
        current_fault_details = [
            (motor.get("id"), motor.get("manufacturer_fault_code", 0))
            for motor in feedback
        ]
        if current_fault_details != previous_fault_details:
            self.publish_state()

    def get_motor_feedback_snapshot(self):
        """返回最新话题反馈；话题尚未到达时回退到驱动快照。"""
        with self._motor_feedback_topic_lock:
            if self._motor_feedback_topic:
                feedback = [dict(motor) for motor in self._motor_feedback_topic]
                age_since_receive = max(
                    0.0,
                    time.monotonic()
                    - self._motor_feedback_topic_received_monotonic,
                )
                for motor in feedback:
                    sample_age = float(
                        motor.get("current_sample_age_sec", -1.0)
                    )
                    if sample_age >= 0.0:
                        motor["current_sample_age_sec"] = (
                            sample_age + age_since_receive
                        )
                return feedback
        return self.motor_ctrl.get_feedback_snapshot()

    def laser_callback(self, msg: UInt16MultiArray):
        """订阅激光距离数据的回调函数，添加滑动平均滤波避免数据突变"""
        # 1. 基础数据校验
        if len(msg.data) < 2:
            self.get_logger().warn("激光距离数据不完整!")
            return
        self.last_laser_update_time = time.time()
        laser_status = int(msg.data[2]) if len(msg.data) >= 3 else 0
        self.laser_no_response = laser_status != 0
        if self.laser_no_response:
            now = time.time()
            if now - self.last_laser_timeout_log_time >= 10.0:
                # self.get_logger().warn(f"[Laser] 激光传感器读数超时/无回应，status=0x{laser_status:02X}")
                self.last_laser_timeout_log_time = now

        # 2. 原始数据提取与异常值过滤
        raw_left = msg.data[0]
        raw_right = msg.data[1]

        # 过滤明显异常的突变值（超出合理范围则丢弃）
        if not (self.laser_valid_min <= raw_left <= self.laser_valid_max):
            # self.get_logger().warn(f"左激光数据异常：{raw_left}mm，丢弃该值")
            raw_left = self.laser_distance[0]  # 用上次滤波后的值替代
        if not (self.laser_valid_min <= raw_right <= self.laser_valid_max):
            # self.get_logger().warn(f"右激光数据异常：{raw_right}mm，丢弃该值")
            raw_right = self.laser_distance[1]  # 用上次滤波后的值替代

        # 3. 将有效数据加入滤波缓存
        self.laser_left_buffer.append(raw_left)
        self.laser_right_buffer.append(raw_right)

        # 4. 计算滑动平均值（缓存未满时取现有数据的平均）
        filtered_left = sum(self.laser_left_buffer) / len(self.laser_left_buffer)
        filtered_right = sum(self.laser_right_buffer) / len(self.laser_right_buffer)

        # 5. 保留整数（激光数据为整数，可选）
        # self.laser_distance = [int(filtered_left), int(filtered_right)]
        self.laser_distance = [int(raw_left), int(raw_right)]

    def get_heading_error(self, target_heading: float) -> float:
        """修正：计算当前航向与目标航向的误差（严格归一化到[-180, 180]，单位：deg）"""
        if self.imu_yaw_deg is None:
            return 0.0

        # 确保目标角度也归一化
        target_heading = (target_heading + 180) % 360 - 180
        current_heading = self.imu_yaw_deg

        # 计算最短角度差
        error = target_heading - current_heading
        error = (error + 180) % 360 - 180

        return error

    def get_speed_correction(self, target_heading: float) -> float:
        """根据航向误差计算左右轮对称纠偏量，返回值单位为 r/min。"""
        # 前置校验：IMU数据是否有效且最新
        # if self.imu_yaw_deg is None or (time.time() - self.last_imu_update_time) > self.imu_update_interval:
        #     self.get_logger().warn("[Correction] IMU数据过期/无效，跳过修正")
        #     return 0.0

        yaw_error = self.get_heading_error(target_heading)
        yaw_error_abs = abs(yaw_error)

        # 误差死区：小于0.3度不修正
        if yaw_error_abs < 0.3:
            self.last_yaw_error = 0.0
            self.get_logger().debug(
                f"[Correction] target={target_heading:.2f}°，"
                f"yaw_error={yaw_error:+.2f}°，输出=0.000 r/min（死区）"
            )
            return 0.0

        # 分段KP参数（优化小误差修正，避免累积）
        if yaw_error_abs > 30:
            kp = 0.334225  # 大误差：快速转向，输出 r/min/度。
        elif yaw_error_abs > 10: #20:
            kp = 0.133690  # 中误差：稳定修正，输出 r/min/度。
        else:
            kp = 0.033423  # 小误差：精准修正，输出 r/min/度。

        # KD参数（阻尼，抑制波动）
        kd = 0.334225  # 微分增益：输出 r/min/度差分。
        yaw_error_diff = yaw_error - self.last_yaw_error
        d_term = kd * yaw_error_diff

        # 计算修正量（方向正确，无负号反转）
        correction = (kp * yaw_error) + d_term
        # 限制最大修正量
        correction_clamped = -max(min(correction, MAX_CORRECTION), -MAX_CORRECTION)

        # 日志输出（便于调试）
        self.get_logger().debug(
            f"[Correction] target={target_heading:.2f}°，"
            f"yaw_error={yaw_error:+.2f}°，"
            f"kp={kp:.6f} r/min/deg，kd={kd:.6f} r/min/deg，"
            f"输出={correction_clamped:+.3f} r/min"
        )

        self.last_yaw_error = yaw_error
        return correction_clamped

    def _cancel_bin_process_timers(self) -> None:
        """停止进出仓 timer，防止旧回调在终止后继续下发速度。"""
        for timer_name in ("loading_timer", "unloading_timer"):
            timer = getattr(self, timer_name, None)
            if timer is not None:
                timer.cancel()
                setattr(self, timer_name, None)

    def _abort_bin_process(self, reason: str) -> None:
        """终止当前进出仓流程并清除其运行状态。"""
        self._cancel_bin_process_timers()
        self.is_in_bin_process = False
        self.bin_process_origin_mode = None
        self.bin_process_paused = False
        self.unloading_phase = None
        self.unloading_settle_start_time = None
        self.unloading_command_hold = False
        self.loading_phase = None
        self.get_logger().info(f"[ROSNode] 进/出仓流程被{reason}指令终止，定时器已关闭")

    def _note_manual_takeover(self, source: str) -> None:
        """记录人工操作，等待停车后向导航节点发送确认。"""
        if self.nav_status != "PAUSE" or self.current_control_mode == "AUTO_CLEANING":
            return
        self._manual_takeover_pending = True
        self._manual_takeover_source = source
        # 新的手动操作重新开始一轮确认，允许之前耗尽的次数重新计数。
        self._manual_takeover_attempts = 0
        self._manual_takeover_last_ack_time = 0.0

    def _service_manual_takeover(self) -> None:
        if not getattr(self, "_manual_takeover_pending", False):
            return
        if self.nav_status != "PAUSE" or self.current_control_mode == "AUTO_CLEANING":
            self._manual_takeover_pending = False
            return
        if self.current_status != "HOLD" or self.rc_control or self.web_control_active:
            return
        # 导航侧已在 HOLD 且人工接管请求本身就是停车确认。不要再要求
        # /motor/drive_twist 的新鲜零速反馈，静止时该话题可能停发，低速
        # 残留也可能长期存在，否则人工确认会被永久卡住。
        attempts = int(getattr(self, "_manual_takeover_attempts", 0))
        if attempts >= MANUAL_TAKEOVER_MAX_ATTEMPTS:
            # 次数耗尽后保持 pending 但不重发，等操作者再次手动操作重新开始。
            return
        now = time.monotonic()
        last = float(getattr(self, "_manual_takeover_last_ack_time", 0.0) or 0.0)
        if last > 0.0 and now - last < MANUAL_TAKEOVER_RETRY_INTERVAL_SEC:
            return
        self._publish_manual_intervention_ack(self._manual_takeover_source)
        self._manual_takeover_attempts = attempts + 1
        self._manual_takeover_last_ack_time = now
        if self._manual_takeover_attempts >= MANUAL_TAKEOVER_MAX_ATTEMPTS:
            self.get_logger().warn(
                f"[ROSNode] 人工接管确认已重发{self._manual_takeover_attempts}次，"
                f"导航侧仍未解除暂停；保持HOLD，等待新的手动操作或人工处理"
            )

    def _manual_takeover_chassis_stopped(self) -> bool:
        """Require fresh measured wheel speeds to remain near zero before acknowledgement."""
        feedback = self.motor_ctrl.get_feedback_snapshot()
        if len(feedback) < 2:
            return False
        try:
            now_ns = self.get_clock().now().nanoseconds
            max_age_ns = int(MANUAL_TAKEOVER_MAX_FEEDBACK_AGE_SEC * 1e9)
            for motor in feedback[:2]:
                sample_stamp_ns = int(motor["actual_velocity_stamp_ns"])
                sample_age_ns = now_ns - sample_stamp_ns
                if not 0 <= sample_age_ns <= max_age_ns:
                    return False
            return all(
                math.isfinite(float(feedback[index]["actual_velocity"]))
                and abs(float(feedback[index]["actual_velocity"]))
                <= MANUAL_TAKEOVER_MAX_WHEEL_RPM
                for index in (0, 1)
            )
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
            return False

    def _publish_manual_intervention_ack(self, source: str) -> None:
        msg = String()
        msg.data = "CONFIRM"
        self.manual_intervention_ack_pub.publish(msg)
        self.get_logger().info(
            f"[ROSNode] {source} 手动接管，已向导航发送人工处理确认"
        )

    def _release_rc_for_manual_command(
            self, new_state: str, source: str = "MQTT运动命令") -> None:
        """非RC来源的运动指令接管底盘时释放遥控控制权。

        定时器在 rc_control 为 True 时只使用遥控通道速度，不释放会出现
        状态已切换到运动状态但速度始终为0。
        """
        if new_state in ("FORWARD", "BACKWARD", "LEFT", "RIGHT", "HOLD"):
            self._note_manual_takeover(source)
        if self.rc_control and new_state in (
                "FORWARD", "BACKWARD", "LEFT", "RIGHT", "HOLD"):
            self.get_logger().info(
                f"[ROSNode] 收到{source} {new_state}，暂时禁用RC控制")
            self.rc_control = False
            self.current_control_mode = "NORMAL"

    def _activate_rc_control(self, source: str = "RC_ENABLE") -> bool:
        """启用RC控制并保存当前模式/状态；已处于RC控制时返回False。"""
        if self.rc_control:
            return False
        keep_brush = self._enable_brush_test_can_run()
        self.previous_control_mode = self.current_control_mode
        self.rc_previous_status = self.current_status
        self.rc_control = True
        if getattr(self, "brush_use_kinco", False) and not keep_brush:
            self._cancel_kinco_motion()
        self.current_status = "RC_ENABLE"
        # 立即停车，防止手动或导航残留速度继续驱动电机；下一周期按遥控速度执行。
        self.set_motors_speed(0.0, 0.0)
        if not keep_brush:
            self.set_brush_speed(0.0)
        self.get_logger().info(
            f"[ROSNode] {source} 已启用遥控器控制，保存之前模式: {self.rc_previous_status}")
        self._note_manual_takeover(source)
        return True

    def switch_state(self, key: str, *, wheel_only=False, urgent=False) -> None:
        """切换底盘状态，普通失能等待步科减速，故障可请求紧急失能。"""
        if key not in STATE_DICT:
            self.get_logger().warn(f"[ROSNode] 无效状态切换key：{key} (仅支持: {list(STATE_DICT.keys())})")
            return
        new_state = STATE_DICT[key]
        if new_state not in self.status_list:
            self.get_logger().warn(f"[ROSNode] 无效状态切换请求：{new_state}")
            return
        # START和独立UNLOADING都包含电机初始化流程，允许从DISABLE直接发起；
        # 其它运动状态仍须先显式ENABLE。
        # 允许重复 DISABLE 作为幂等安全操作，避免关机/异常清理路径报错。
        if (self.current_status == "DISABLE"
                and new_state not in ("DISABLE", "ENABLE", "START")):
            self.get_logger().warn(
                f"[ROSNode] 当前为DISABLE，仅允许切换到ENABLE、START或独立UNLOADING，"
                f"忽略状态切换请求：DISABLE→{new_state}"
            )
            self.publish_state()
            return
        if self.current_stall_fault and new_state not in (
            "HOLD", "ENABLE", "DISABLE", "AUTO_CLEANING"
        ):
            self.get_logger().warn(
                f"[MotorProtection] 电流保护故障已锁存，忽略状态切换请求：{new_state}"
            )
            return
        if new_state == "AUTO_CLEANING" and not self._check_auto_cleaning_entry():
            return
        if (new_state == "AUTO_CLEANING"
                and not self._check_post_calib_recovery_auto_entry()):
            return
        # if self.current_control_mode == "REMOTE":
        #     self.get_logger().warn("[ROSNode] 当前为遥控器模式，禁止设置状态")
        #     return
        if new_state in self.blocked_directions:
            self.get_logger().warn(
                f"[Motor] 传感器已禁用{new_state}方向，拒绝状态切换并保持停车")
            self.set_motors_speed(0.0, 0.0)
            self.set_brush_speed(0.0)
            self.publish_state()
            return
        # AUTO_CLEANING模式下允许重复设置HOLD状态，确保能正确切换控制模式。
        # 出仓结算阶段的HOLD也必须继续处理，才能让人工HOLD真正终止流程。
        stopping_brush_test = (
            new_state == "HOLD" and not wheel_only
            and getattr(self, "_brush_test_wheel_hold", False)
        )
        if new_state == self.current_status and new_state != "ENABLE" and not stopping_brush_test:
            if self.current_stall_fault and new_state in (
                "ENABLE", "DISABLE", "AUTO_CLEANING"
            ):
                self._clear_current_stall_fault()
            if new_state in ["HOLD", "DISABLE"] and (
                    self.current_control_mode == "AUTO_CLEANING" or self.is_in_bin_process):
                self.get_logger().info(f"[ROSNode] 重复设置{new_state}，继续执行安全停止")
            else:
                self.get_logger().info(f"[ROSNode] 已处于{new_state}状态，无需切换")
                return

        # 核心修改：正在进出仓时，仅响应HOLD指令，其余指令直接忽略并打印日志
        if self.is_in_bin_process:
            if new_state not in ["HOLD", "DISABLE", "OFFSET_LEFT", "OFFSET_RIGHT"]:
                self.get_logger().warn(f"[ROSNode] 正在执行进\出仓流程，仅支持HOLD或DISABLE指令，忽略状态切换（{self.current_status}→{new_state}）")
                return
            # 若是HOLD指令，正常执行，后续会重置进出仓标记

        # START 只能从静止准备态发起，不能把运行、暂停或流程完成后的状态
        # 重新解释为一次新的出仓任务。
        if new_state == "START" and self.current_status not in ["DISABLE", "ENABLE"]:
            self.get_logger().warn(
                f"[START] 当前状态={self.current_status}，仅允许从DISABLE或ENABLE发起出仓，忽略重复START")
            self.publish_state()
            return

        if (
            new_state == "START"
            and not self._magnetic_unloading_request_pending
            and not (
                self.wtrtk_position_status == 4
                and self.rtk_orientation_status == 4
                and self.rtk_position_data_valid
            )
        ):
            self.rtk_error_code |= ERROR_RTK_NOT_FIXED
            self.get_logger().warn(
                f"[START] RTK未满足双Fixed条件（定位={self.rtk_position_status}，"
                f"定向={self.rtk_orientation_status}，"
                f"GGA有效={self.rtk_position_data_valid}），"
                "拒绝执行出仓任务，保持当前状态并上报故障码4"
            )
            self.publish_state()
            return

        if (new_state == "START"
                and not self.magnetic_test_unloading_active
                and not self._magnetic_unloading_request_pending
                and self.battery_remaining is not None
                and self.battery_remaining < self.cleaning_low_battery_threshold):
            self.low_battery_warning = True
            self.get_logger().warn(
                f"[START] 电量{self.battery_remaining}%低于{UNLOADING_MIN_BATTERY}%，"
                f"拒绝执行出仓任务，保持状态={self.current_status}，上报故障码"
            )
            self.publish_state()  # 发布原状态 + ERROR_LOW_BATTERY，不更新 current_status
            return  # 不执行后续状态切换，START 流程不会被触发

        keep_brush_test = (
            (new_state in ("FORWARD", "BACKWARD", "LEFT", "RIGHT")
             or (new_state == "HOLD" and wheel_only))
            and getattr(self, "enable_brush_test", False)
            and self._enable_brush_test_can_run()
        )
        if (getattr(self, "brush_use_kinco", False)
                and new_state != "AUTO_CLEANING" and not keep_brush_test):
            self._cancel_kinco_motion(urgent=urgent)
        elif (not getattr(self, "brush_use_kinco", False)
              and (new_state != "AUTO_CLEANING" or self.current_control_mode != "AUTO_CLEANING")):
            self._rtk_motion_deadline = None
            self.rtk_left_speed = self.rtk_right_speed = 0.0
        self.get_logger().info(f"[ROSNode] 状态切换：{self.current_status} → {new_state}")
        self.current_status = new_state
        self._brush_test_wheel_hold = new_state == "HOLD" and keep_brush_test
        if new_state == "DISABLE":
            self._brush_test_armed = False
        self._magnetic_enabled_dock_count = 0
        if new_state in ("ENABLE", "DISABLE", "AUTO_CLEANING"):
            # 恢复命令已在门控处确认并清除锁存。
            self._clear_current_stall_fault()

        # 核心修复2：设置进出仓状态标记
        if new_state in ["START", "LOADING"]:
            # 记录流程开始时的控制模式，作为暂停/恢复判断的来源模式
            self.bin_process_origin_mode = self.current_control_mode
            self.bin_process_paused = False
            self.is_in_bin_process = True
        elif new_state in ["HOLD", "DISABLE"] and self.is_in_bin_process:
            self._abort_bin_process(new_state)
            if self.direction_timer is not None:
                self.direction_timer.cancel()
                self.direction_timer = None

        # 状态执行逻辑
        if new_state == "DISABLE":
            self._low_battery_manual_override = False
            self._manual_resume_pending = False
            self._manual_resume_override_armed = False
            if getattr(self, "brush_use_kinco", False):
                self.current_control_mode = "NORMAL"
            # 停止：失能所有电机
            for motor in self.motor_ctrl.motors:
                if (
                    getattr(self, "_kinco_brush", None) is not None
                    and motor["id"] in self.brush_motor_ids
                ):
                    continue
                self.motor_ctrl.motor_set_speed(motor["id"], 0.0)
                self.motor_ctrl.motor_disable(motor["id"])
                time.sleep(0.01)
            # 降低状态发布频率；进仓完成后先补发3条（5s间隔）保底再切3000s
            if self.state_publish_timer is not None:
                self.state_publish_timer.cancel()
            if self.complete_state:
                self._disable_publish_countdown = 3
                self.state_publish_timer = self.create_timer(5.0, self._publish_and_countdown)
                self.get_logger().info("[ROSNode] 进仓完成，补发3条完成消息（5s间隔）后降频至3000s")
            else:
                self._disable_publish_countdown = 0
                self.state_publish_timer = self.create_timer(3000.0, self.publish_state)
                self.get_logger().info("[ROSNode] 进入DISABLE状态，状态发布频率改为3000秒")
            self.publish_state()
            # 取消 MQTT 方向指令的自动停止定时器
            if self.direction_timer is not None:
                self.direction_timer.cancel()
                self.direction_timer = None
        elif new_state == "HOLD":
            # HOLD状态时切换到NORMAL模式，以便RTK节点能正确响应暂停
            self._low_battery_manual_override = False
            self._manual_resume_pending = False
            self._manual_resume_override_armed = False
            if self.current_control_mode == "AUTO_CLEANING":
                self.current_control_mode = "NORMAL"
                self.get_logger().info("[ROSNode] HOLD状态：切换控制模式 AUTO_CLEANING -> NORMAL")

            for motor in self.motor_ctrl.motors:
                if keep_brush_test and motor["id"] in self.brush_motor_ids:
                    continue
                self.motor_ctrl.motor_set_speed(motor["id"], 0.0)
                time.sleep(0.01)
            if not keep_brush_test:
                self.set_brush_speed(0.0)
            # 取消 MQTT 方向指令的自动停止定时器，防止残留定时器干扰后续任务
            if self.direction_timer is not None:
                self.direction_timer.cancel()
                self.direction_timer = None
            # # 降低状态发布频率至600秒
            # if self.state_publish_timer is not None:
            #     self.state_publish_timer.cancel()
            #     self.state_publish_timer = self.create_timer(5.0, self.publish_state)
            #     self.get_logger().info("[ROSNode] 进入HOLD状态，状态发布频率改为60秒")

        elif new_state == "ENABLE":

            if not self._initialize_control_motors():
                self.switch_state('z', urgent=True)
                return
            time.sleep(0.001)
            self._configure_enabled_state()

        elif new_state == "FORWARD":
            # 与 timer_callback 保持相同速度比例，避免状态切换瞬间先冲到全速。
            left_speed = -self.mqtt_control_speed * self.manual_drive_speed_scale
            right_speed = self.mqtt_control_speed * self.manual_drive_speed_scale
            self.set_motors_speed(left_speed, right_speed)
            # 点按前进：1秒后自动停止
            if self.direction_timer:
                self.direction_timer.cancel()
            self.direction_timer = self.create_timer(300.0, lambda: self.auto_stop("w"))

        elif new_state == "BACKWARD":
            left_speed = self.mqtt_control_speed * self.manual_drive_speed_scale
            right_speed = -self.mqtt_control_speed * self.manual_drive_speed_scale
            self.set_motors_speed(left_speed, right_speed)
            # 点按前进：1秒后自动停止
            if self.direction_timer:
                self.direction_timer.cancel()
            self.direction_timer = self.create_timer(300.0, lambda: self.auto_stop("s"))
        elif new_state == "LEFT":
            left_speed = self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
            right_speed = self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
            self.set_motors_speed(left_speed, right_speed)
            # 点按前进：1秒后自动停止
            if self.direction_timer:
                self.direction_timer.cancel()
            self.direction_timer = self.create_timer(300.0, lambda: self.auto_stop("a"))
        elif new_state == "RIGHT":
            left_speed = -self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
            right_speed = -self.mqtt_control_speed * MANUAL_TURN_SPEED_SCALE
            self.set_motors_speed(left_speed, right_speed)
            # 点按前进：1秒后自动停止
            if self.direction_timer:
                self.direction_timer.cancel()
            self.direction_timer = self.create_timer(300.0, lambda: self.auto_stop("d"))
        elif new_state in ("OFFSET_LEFT", "OFFSET_RIGHT"):
            # 先以差速后退形成身位偏移，再用反向差速回正车头。
            # 进入测试偏移前清理可能残留的进出仓定时器，避免旧出仓
            # 结算回调把OFFSET提前切回HOLD。
            self._cancel_bin_process_timers()
            self.is_in_bin_process = False
            self.unloading_phase = None
            self.loading_phase = None
            # 两个阶段各5秒，避免一直沿弧线斜行而没有有效横向位移。
            self.offset_phase = "SHIFT"
            self.offset_phase_start_time = time.time()
            if self.direction_timer:
                self.direction_timer.cancel()
            self.direction_timer = self.create_timer(0.05, self.handle_offset_step)
        elif new_state == "START":
            # 使能电机
            self._low_battery_manual_override = False
            self._manual_resume_pending = False
            self._manual_resume_override_armed = False
            initialized = self._initialize_control_motors()
            if not initialized and self.brush_use_kinco:
                self.switch_state("z", urgent=True)
                return
            time.sleep(0.001)
            self.complete_state = False
            # 恢复状态发布频率至5秒
            if self.state_publish_timer is not None:
                self.state_publish_timer.cancel()
                self.state_publish_timer = self.create_timer(0.5, self.publish_state)
                self.get_logger().info("[ROSNode] 进入START状态，状态发布频率恢复为2秒")

            self.complete_state = False
            self.current_status = new_state
            # 初始化出仓阶段（仅初始化，不启动定时器）
            self._cancel_bin_process_timers()
            self.unloading_phase = None
            self.magnetic_test_unloading_active = False
            self.unloading_command_hold = False
            self.unloading_start_time = None  # 暂不记录启动时间
            self.unloading_settle_start_time = None
            self.is_in_bin_process = True  # 标记进入进出仓流程（防止其他操作）
            self.unloading_timer = self.create_timer(0.05, self.handle_unloading_step)
        elif new_state == "LOADING":
            self.current_status = new_state
            self._low_battery_manual_override = False
            self._manual_resume_pending = False
            self._manual_resume_override_armed = False
            self.magnetic_search_phase = self._magnetic_search_phase_from_mask(self.magnetic_mask)
            self.magnetic_search_active_duration = (
                self._magnetic_search_duration_from_mask(self.magnetic_mask)
            )
            self.magnetic_search_phase_start = time.time()
            self.magnetic_search_reference_yaw = self.imu_yaw_deg
            self.magnetic_search_recover_target_yaw = None
            self.magnetic_search_failure_logged = False
            self.magnetic_search_retry_count = 0
            self.magnetic_gps_exit_count = 0
            self.magnetic_last_nonzero_mask = self.magnetic_mask
            self.magnetic_last_nonzero_time = (
                time.time() if self.magnetic_mask else 0.0
            )
            self.magnetic_center_count = 0
            self.magnetic_tracking_ready = False
            self.magnetic_loading_zero_count = 0
            self.magnetic_loading_end_count = 0
            self.magnetic_loading_complete_pending = False
            self.magnetic_center_lost_count = 0
            self.magnetic_precise_count = 0
            self.magnetic_precise_ready = False
            self.magnetic_precise_ready_time = None
            self.magnetic_precise_lost_count = 0
            self.magnetic_heading_target_yaw = self.loading_turn_target_deg
            self.magnetic_center_ready_time = None
            self.magnetic_centering_start_time = None
            self.loading_direct_start_time = None
            self.loading_countdown_started = False
            self.loading_direct_elapsed = 0.0
            self.loading_direct_last_update_time = None
            self.loading_direct_motion_active = False
            self._loading_gps_rejected_logged = False  # 重置GPS拒绝去重标志
            self._nav_sub_phase = "ALIGN"  # 重置导航子阶段
            self._pos_recover_retry_count = 0  # 重置位置恢复重试计数
            self._pos_recover_drift_count = 0
            self._pos_recover_locked_heading = None
            self._nav_realign_done = False  # 重置近距离重对准标志
            self._nav_drive_heading = None
            self.loading_approach_point = None
            self._loading_approach_pending = False
            # 初始化进仓阶段（仅初始化，不启动定时器）
            self.loading_phase = "LOADING_DIRECT_BACKWARD" if self.magnetic_test_loading_direct else None
            if self.magnetic_test_loading_direct:
                self.loading_direct_start_time = time.time()
                self.get_logger().warn("[LOADING] 测试开关：直接进入LOADING_DIRECT_BACKWARD")
            self.loading_turn_slow_started_at = None
            self.loading_turn_slow_reference_yaw = None
            self.loading_turn_speed_boosted = False
            self.loading_start_time = None  # 暂不记录启动时间
            self.loading_timer = None  # 定时器先置空
            self.is_in_bin_process = True  # 标记进入进出仓流程（防止其他操作）
            # self.set_brush_speed(18.0)  # 测试部分，进仓开启滚刷

            # self.get_logger().info("[ROSNode] 进入进仓状态，启动进仓定时器")
            # self.current_status = new_state
            # self.loading_phase = "LOADING_TURN"  # 第一阶段：调整角度
            # self.loading_start_time = time.time()

            # 修正：降低定时器频率到100ms，匹配IMU更新频率
            self.loading_timer = self.create_timer(0.05, self.handle_loading_step)
        elif new_state == "AUTO_CLEANING":
            if getattr(self, "brush_use_kinco", False):
                self._cancel_kinco_motion()
            self.current_control_mode = "AUTO_CLEANING"
            self.get_logger().info(f"{self.current_control_mode}")
            self.get_logger().info(f"[ROSNode] 切换到RTK导航模式，等待RTK速度指令")
            # 速度由RTK回调处理

        # 发布当前状态
        state_msg = String()
        state_msg.data = self.current_status
        self.state_pub.publish(state_msg)

    def _check_auto_cleaning_entry(self) -> bool:
        """Gate AUTO_CLEANING on the route fence and manual fence recovery."""
        if not self.enable_geofence:
            return True
        configured_path = str(getattr(self, "rtk_path_file", "") or "").strip()
        fence_path = (
            os.path.splitext(configured_path)[0] + ".fence.json"
            if configured_path
            else ""
        )
        if not fence_path or not os.path.isfile(fence_path):
            self._reject_auto_cleaning_entry(
                f"缺少当前路线围栏文件: {fence_path or '<empty path>'}"
            )
            return False
        if self.geofence_fault_latched:
            self.geofence_recovery_active = False
            self.geofence_recovery_ready = False
            self.get_logger().info(
                "[电子围栏] 保持1024锁存，等待导航节点检查并执行回边"
            )
        return True

    def _check_post_calib_recovery_auto_entry(self) -> bool:
        """回线内部重试耗尽后拒绝AUTO，保持HOLD等待人工确认。"""
        if self.rtk_pause_reason != "post_calib_lateral_recovery_failed":
            return True
        if not (
            getattr(self, "_rtk_post_calib_recovery_terminal", False)
            or int(getattr(
                self, "_rtk_post_calib_recovery_retry_count", 0
            ) or 0) >= 1
        ):
            return True
        now = time.monotonic()
        if now - getattr(self, "_last_post_calib_auto_reject_log", 0.0) >= 2.0:
            self._last_post_calib_auto_reject_log = now
            self.get_logger().warn(
                "[校准后回线] 回线内部重试已耗尽，拒绝AUTO，"
                "保持HOLD等待人工确认"
            )
        self.publish_state()
        return False

    def _reject_auto_cleaning_entry(self, reason: str) -> None:
        """Keep the state machine at HOLD/PAUSE when AUTO entry is unsafe."""
        self.nav_status = "PAUSE"
        self.geofence_fault_latched = True
        self.geofence_recovery_ready = False
        self.rtk_left_speed = 0.0
        self.rtk_right_speed = 0.0
        self.set_motors_speed(0.0, 0.0)
        self.set_brush_speed(0.0)
        self.get_logger().error(f"[电子围栏] 拒绝进入AUTO_CLEANING: {reason}")
        if self.current_status != "HOLD":
            self.switch_state("h")
        self.publish_state()

    def auto_stop(self, key):
        """方向键点按后自动停止，并重置对应标记"""
        self.switch_state("h", wheel_only=True)
        # self.mqtt_click_trigger[key] = False
        self.get_logger().info(f"[MQTT_CLICK] {key}动作执行完成，自动停止并重置标记")
        if self.direction_timer:
            self.direction_timer.cancel()
            self.direction_timer = None

    def handle_offset_step(self):
        """执行测试用横向身位偏移，并在第二阶段反向差速回正。"""
        if self.current_status not in ("OFFSET_LEFT", "OFFSET_RIGHT"):
            if self.direction_timer is not None:
                self.direction_timer.cancel()
                self.direction_timer = None
            return

        elapsed = time.time() - self.offset_phase_start_time
        if elapsed >= self.offset_phase_duration:
            if self.offset_phase == "SHIFT":
                self.offset_phase = "RECENTER"
                self.offset_phase_start_time = time.time()
                self.get_logger().info(
                    f"[OFFSET] {self.current_status} 身位偏移完成，开始反向差速回正"
                )
                elapsed = 0.0
            else:
                self.set_motors_speed(0.0, 0.0)
                self.switch_state("h")
                return

        # 提高测试偏移的有效轮速和差速幅度，确保产生可观的横向位移。
        base = self.motor_ctrl.BASE_SPEED
        # 回正阶段使用更小曲率，避免完全沿SHIFT轨迹倒放而回到原位。
        inner = base * (0.70 if self.offset_phase == "SHIFT" else 0.90)
        left_speed, right_speed = (
            ((-inner, base) if self.offset_phase == "SHIFT"
             else (inner, -base))
            if self.current_status == "OFFSET_LEFT"
            else
            ((-base, inner) if self.offset_phase == "SHIFT"
             else (base, -inner))
        )
        self.set_motors_speed(left_speed, right_speed)

    def _publish_and_countdown(self):
        """进仓完成后的补发回调：发够3条后切回3000s低频定时器"""
        self.publish_state()
        self._disable_publish_countdown -= 1
        if self._disable_publish_countdown <= 0:
            if self.state_publish_timer is not None:
                self.state_publish_timer.cancel()
            self.state_publish_timer = self.create_timer(3000.0, self.publish_state)
            self.get_logger().info("[ROSNode] 补发完成，状态发布频率改为3000秒")

    def publish_state(self):
        """发布机器人状态消息（MQTT）"""
        try:
            nav_status = self.nav_status
            nav_pause_reason = (
                self.rtk_pause_reason if nav_status == "PAUSE" else None
            )
            if (self.current_status != "AUTO_CLEANING"
                    and nav_status not in (None, "IDLE", "COMPLETED", "PAUSE")):
                # 底盘已离开自动模式时不再上报活动航段状态，避免HOLD/WAYPOINT_MOVE误导。
                nav_status = "PAUSE"
                nav_pause_reason = (
                    nav_pause_reason
                    or f"chassis_{str(self.current_status).lower()}"
                )
            motor_feedback = self.get_motor_feedback_snapshot()
            left_feedback = motor_feedback[0]
            right_feedback = motor_feedback[1]
            brush_feedback = (
                motor_feedback[2] if len(motor_feedback) > 2 else None
            )
            state_msg = {
                "status": self.current_status,
                "nav_status": nav_status,# rtk导航状态
                "rtk_pause_reason": nav_pause_reason,
                "battery": self.battery_remaining,
                "battery_total_voltage": self.battery_total_voltage,
                "battery_current": self.battery_current,
                "battery_temperatures": self.battery_temperatures,
                "imu_yaw": self.imu_yaw_deg if self.imu_yaw_deg is not None else 0.00,
                "rtk_status": (
                    f"{self.rtk_position_status} / "
                    f"Ori {self.rtk_orientation_status}"
                ),
                "current_lon": self.current_lon if self.current_lon > 0.1 else None,
                "current_lat": self.current_lat if self.current_lat > 0.1 else None,
                "rtk_point_seq": self.rtk_point_seq,
                "route_id": self.route_id if self.route_id is not None else "default",
                "areas": self.cleaning_area,
                "error": self.build_error_code(),
                # "uuid": "163e4ac9-18a9-4e08-9301-36ca08e07581",
                "angular_velocity": {
                    "x": self.angle_x,
                    "y": self.angle_y,
                    "z": self.imu_yaw_deg if self.imu_yaw_deg is not None else 0.00,
                },
                "acceleration": {
                    "x": left_feedback["actual_velocity"],
                    "y": right_feedback["actual_velocity"],
                    "z": float(
                        brush_feedback["actual_velocity"]
                        if brush_feedback is not None else 0.0
                    )
                },
                "sensors_status":self.sensors_status,
                "dock_sensors": self.magnetic_error_data(),
                # AIMotor actual_velocity 为轮子输出轴 r/min，此处换算为平均线速度 m/s。
                "velocity": (
                    abs(left_feedback["actual_velocity"])
                    + abs(right_feedback["actual_velocity"])
                ) / 2.0 * WHEEL_RPM_TO_MPS,
                "laser_left": self.laser_distance[0],
                "laser_right": self.laser_distance[1],
                "complete_state": self.complete_state,
                "charging_v": self.charging_v,
                "charging_i": self.charging_i,
                "charging_fault": self.charging_fault,
                **build_motor_fault_payload(
                    motor_feedback,
                    self.motor_fault_codes,
                    self.brush_current_sample_max_age_sec,
                ),
                "motor_current": build_motor_current_payload(
                    motor_feedback,
                    self.brush_current_sample_max_age_sec,
                ),
                "resume_charge": self.charge_resume_count,
                # "angle_x": self.angle_x,
                # "angle_y": self.angle_y,
                "timestamp": time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(time.time()))
            }
            state_msg = round_state_payload(state_msg)
            dock_state_msg = {
                "status": self.current_status,
                "complete_state": self.complete_state,
                # "full_charge": self.battery_full_charge ,
                "t": time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(time.time()))
            }
            ros_string_msg = String()
            ros_string_msg.data = json.dumps(state_msg, ensure_ascii=False)
            self.robot_state_pub.publish(ros_string_msg)
            dock_ros_msg = String()
            dock_ros_msg.data = json.dumps(dock_state_msg, ensure_ascii=False)
            self.dock_state_pub.publish(dock_ros_msg)
            # 状态变化打一条快照，其余按30秒心跳；完整JSON仅DEBUG输出。
            signature = (
                state_msg.get("status"),
                state_msg.get("nav_status"),
                state_msg.get("error"),
                bool(state_msg.get("complete_state")),
                state_msg.get("charging_fault"),
                tuple(state_msg.get("motor_fault") or []),
            )
            now = time.monotonic()
            if signature != getattr(self, "_last_published_state_signature", None):
                self._last_published_state_signature = signature
                self._last_state_heartbeat_time = now
                self.get_logger().info(
                    f"[状态快照] {format_state_summary(state_msg)}"
                )
            elif now - getattr(self, "_last_state_heartbeat_time", 0.0) >= 30.0:
                self._last_state_heartbeat_time = now
                self.get_logger().info(
                    f"[底盘心跳] {format_state_summary(state_msg)}"
                )
            self.get_logger().debug(f"[ROSNode] 成功发布状态: {ros_string_msg.data}")
        except Exception as e:
            error_msg = {
                "status": "ERROR",
                "error_detail": str(e),
                "traceback": traceback.format_exc(),
                "timestamp": time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(time.time()))
            }
            error_ros_msg = String()
            error_ros_msg.data = json.dumps(error_msg, ensure_ascii=False)
            self.robot_state_pub.publish(error_ros_msg)
            # self.dock_state_pub.publish(error_ros_msg)
            self.get_logger().error(f"[ROSNode] 发布状态失败: {str(e)}\n{traceback.format_exc()}")

    def _request_rtk_points_push(self) -> None:
        """后台提交并推送当前 rtk_points.md，避免阻塞 MQTT 回调。"""
        if self._rtk_points_push_running:
            self.get_logger().warn("[RTK点推送] 已有任务在执行，忽略重复请求")
            return

        repo_root = "/home/forlinx/robot_cleaning"
        if not os.path.isfile(
                os.path.join(repo_root, "tools", "commit_rtk_points.sh")):
            repo_root = os.path.abspath(
                os.path.join(
                    os.path.dirname(os.path.realpath(__file__)),
                    "..", "..", "..",
                )
            )
        script = os.path.join(repo_root, "tools", "commit_rtk_points.sh")
        self._rtk_points_push_running = True
        self.get_logger().info(f"[RTK点推送] 收到 push 命令，执行 {script}")
        threading.Thread(
            target=self._run_rtk_points_push,
            args=(script, repo_root),
            daemon=True,
        ).start()

    def _run_rtk_points_push(self, script: str, repo_root: str) -> None:
        try:
            result = subprocess.run(
                ["bash", script],
                cwd=repo_root,
                capture_output=True,
                text=True,
                timeout=120,
                env={**os.environ, "GIT_TERMINAL_PROMPT": "0"},
            )
            output = (result.stdout + result.stderr).strip()
            if result.returncode == 0:
                self.get_logger().info(
                    f"[RTK点推送] 完成: {output or '无输出'}"
                )
            else:
                self.get_logger().error(
                    f"[RTK点推送] 失败(exit={result.returncode}): "
                    f"{output or '无输出'}"
                )
        except Exception as exc:
            self.get_logger().error(f"[RTK点推送] 执行异常: {exc}")
        finally:
            self._rtk_points_push_running = False

    def _prepare_manual_resume_auto_entry(self) -> bool:
        """Allow a manual RESUME + AUTO to resume after a low-battery HOLD.

        The emergency path is strictly manual: RESUME, then ENABLE, then AUTO.
        Never enable the chassis from this handler; AUTO is accepted only when
        the operator has already put the chassis in ENABLE.
        """
        if not self._manual_resume_pending:
            return True
        if self.current_status != "ENABLE":
            self.get_logger().warn(
                "[低电量应急] RESUME 后必须先手动 ENABLE，再发 AUTO_CLEANING；"
                f"当前状态={self.current_status}，拒绝 AUTO"
            )
            return False
        if self._low_battery_still_active():
            self._manual_resume_override_armed = True
        self._manual_resume_pending = False
        return True

    def _low_battery_still_active(self) -> bool:
        """低电量报警仍有效：故障锁存，或当前电量仍在阈值及以下。"""
        if self.auto_cleaning_low_battery_fault:
            return True
        try:
            return (self.battery_remaining is not None
                    and float(self.battery_remaining)
                    <= float(self.auto_cleaning_low_battery_threshold))
        except (TypeError, ValueError, OverflowError):
            return False

    def _commit_manual_resume_auto_entry(self) -> None:
        """Arm the low-battery override only after AUTO_CLEANING was accepted."""
        if not self._manual_resume_override_armed:
            return
        self._manual_resume_override_armed = False
        if self.current_status != "AUTO_CLEANING" or not self._low_battery_still_active():
            return
        self._low_battery_manual_override = True
        self.get_logger().warn(
            "[低电量应急] 已手动 RESUME，允许在低电量报警下继续当前任务；"
            "COMPLETED 或手动 HOLD/DISABLE 后恢复 20% 保护"
        )

    def status_callback(self, msg):
        """处理状态消息（完整修复：逻辑纠正+异常防护+类型校验）"""
        # 修复问题3：正确的ROS2消息类型校验
        if not isinstance(msg, String):
            self.get_logger().error(f"[ROSNode] 无效消息类型：{type(msg)}，仅支持std_msgs/String")
            return

        # 确保msg.data是字符串类型，避免后续处理异常
        msg_data = msg.data.strip() if isinstance(msg.data, str) else ""
        if not msg_data:
            self.get_logger().warn("[ROSNode] 空消息，跳过处理")
            return

        # AUTO_CLEANING模式下只能接收RC_ENABLE和HOLD指令
        is_rtk_nav_mode = self.current_control_mode == "AUTO_CLEANING"

        try:
            cmd_obj = json.loads(msg_data)

            # 修复问题1：先校验cmd_obj是否是字典类型，再查找command字段
            if not isinstance(cmd_obj, dict):
                self.get_logger().warn(f"[ROSNode] 消息不是JSON字典格式：{msg_data}，跳过字典解析")
                raise json.JSONDecodeError("Not a JSON dict", msg_data, 0)  # 主动抛错，进入下方字符串处理逻辑

            if "command" not in cmd_obj:
                # 检查是否是路径切换消息 {"route_id": "xxx"}
                if "route_id" in cmd_obj:
                    route_id = cmd_obj.get("route_id", "")
                    if route_id:
                        self.handle_route_change(route_id)
                    else:
                        self.get_logger().warn("[ROSNode] route_id字段为空")
                # 检查是否是区域跳转消息 {"skip_to_area": "back_9A-8B"}
                elif "skip_to_area" in cmd_obj:
                    area_name = cmd_obj.get("skip_to_area", "")
                    if area_name:
                        self.handle_skip_to_area(area_name)
                    else:
                        self.get_logger().warn("[ROSNode] skip_to_area字段为空")
                else:
                    self.get_logger().warn(f"[ROSNode] 未找到command字段: {msg_data}")
                return

            command = cmd_obj.get("command", "").strip()
            self.get_logger().info(f"[ROSNode] 解析到command：{command}")

            if command == "RESUME":
                resume_msg = String()
                resume_msg.data = "RESUME"
                self.resume_progress_pub.publish(resume_msg)
                if self.current_status in ("DISABLE", "ENABLE"):
                    if self._low_battery_still_active():
                        self._manual_resume_pending = True
                        self.get_logger().info(
                            "[ROSNode] 已请求恢复RTK清扫进度；低电量应急请按"
                            "RESUME → 手动 ENABLE → AUTO_CLEANING 依次执行"
                        )
                    else:
                        self.get_logger().info(
                            "[ROSNode] 已请求恢复RTK清扫进度"
                        )
                    return
                self.get_logger().warn(
                    f"[RTK进度] RESUME 需要底盘 DISABLE/ENABLE，当前"
                    f"{self.current_status}；普通恢复可直接发 AUTO_CLEANING，"
                    "低电量应急请先切 DISABLE 再发 RESUME"
                )
                return

            if command == "WAIT_RTK":
                if self._record_wait_rtk_point():
                    self.publish_state()
                return

            # Web 遥控器 MANUAL 模式：仅允许 GET_STATUS 和 DISABLE_CAMERA_REMOTE
            if self.web_control_active and command not in ("GET_STATUS", "DISABLE_CAMERA_REMOTE"):
                self.get_logger().warn(
                    f"[WebRC] MANUAL模式独占控制中，忽略MQTT指令: {command} "
                    f"(发送 [Web] AUTO 或云端 DISABLE_CAMERA_REMOTE 退出MANUAL模式)"
                )
                return

            if command == "GET_STATUS":
                self.publish_state()
            elif command.lower() == "push":
                self._request_rtk_points_push()
            elif command == "RC_ENABLE":
                # AUTO_CLEANING模式下允许RC_ENABLE
                if is_rtk_nav_mode:
                    self.get_logger().info("[ROSNode] AUTO_CLEANING模式下允许RC_ENABLE")
                if not self._activate_rc_control():
                    self.get_logger().info(f"[ROSNode] RC_ENABLE 已启用遥控器控制，保存之前模式: {self.rc_previous_status}")
                self.publish_state()
            elif command == "RC_DISABLE":
                # 取消手动控制计时器
                if self.direction_timer:
                    self.direction_timer.cancel()
                    self.direction_timer = None
                # AUTO_CLEANING模式下允许RC_DISABLE
                if is_rtk_nav_mode:
                    self.get_logger().info("[ROSNode] AUTO_CLEANING模式下允许RC_DISABLE")
                keep_brush = (
                    self.rc_control
                    and self.previous_control_mode == "NORMAL"
                    and self._enable_brush_test_can_run()
                )
                self.rc_control = False
                # 恢复之前的控制模式
                if hasattr(self, 'previous_control_mode') and self.previous_control_mode:
                    restore_mode = self.previous_control_mode
                    if getattr(self, "brush_use_kinco", False) and not keep_brush:
                        self._cancel_kinco_motion()
                    self.current_control_mode = restore_mode
                    restore_status = self.rc_previous_status
                    if restore_status not in RC_DISABLE_RESTORE_STATES:
                        self.get_logger().warn(
                            f"[ROSNode] RC_DISABLE 不恢复运动状态 {restore_status}，改为HOLD停车")
                        restore_status = "HOLD"
                    if keep_brush and restore_status == "ENABLE":
                        self.current_status = restore_status
                        self.set_motors_speed(0.0, 0.0)
                    else:
                        # 通用恢复路径：通过 switch_state 正确初始化定时器/标记
                        rev_dict = {v: k for k, v in STATE_DICT.items()}
                        raw_key = rev_dict.get(restore_status)
                        if raw_key is not None:
                            self.switch_state(
                                raw_key, wheel_only=keep_brush and restore_status == "HOLD"
                            )
                        else:
                            self.current_status = restore_status
                    self.get_logger().info(f"[ROSNode] RC_DISABLE 已禁用遥控器控制，恢复之前模式: {restore_status}")
                else:
                    self.get_logger().info(f"[ROSNode] RC_DISABLE 已禁用遥控器控制")
                self.publish_state()
            elif command == "DISABLE_CAMERA_REMOTE":
                # 云端强制释放摄像头遥控器独占控制权
                # 无论当前处于什么模式，一律释放并切到安全状态
                was_web_active = self.web_control_active
                was_rc = self.rc_control
                was_auto = (self.current_control_mode == "AUTO_CLEANING")

                # 1. 释放摄像头遥控器独占控制
                self.web_control_active = False
                # 2. 释放 RC 遥控器控制
                if self.rc_control:
                    self.rc_control = False
                # 3. 退出 AUTO_CLEANING
                if self.current_control_mode == "AUTO_CLEANING":
                    self.current_control_mode = "NORMAL"
                # 4. 如果正在进出仓，终止流程
                if self.is_in_bin_process:
                    self.is_in_bin_process = False
                    self.bin_process_origin_mode = None
                    self.bin_process_paused = False
                    if self.loading_timer is not None:
                        self.loading_timer.cancel()
                        self.loading_timer = None
                    if self.unloading_timer is not None:
                        self.unloading_timer.cancel()
                        self.unloading_timer = None
                    if self.direction_timer is not None:
                        self.direction_timer.cancel()
                        self.direction_timer = None
                # 5. 停车
                self.set_motors_speed(0.0, 0.0)
                self.set_brush_speed(0.0)
                # 6. 切到 HOLD + NORMAL
                self.current_control_mode = "NORMAL"
                self.switch_state('h')

                parts = []
                if was_web_active:
                    parts.append("Web遥控器")
                if was_rc:
                    parts.append("RC遥控器")
                if was_auto:
                    parts.append("AUTO_CLEANING")
                self.get_logger().info(
                    f"[ROSNode] DISABLE_CAMERA_REMOTE 云端强制释放控制权完成，"
                    f"已释放: {', '.join(parts) if parts else '无活跃控制源'}，"
                    f"当前状态: HOLD + NORMAL")
                self.publish_state()
            elif command in STATE_DICT:
                # AUTO_CLEANING模式下只允许HOLD指令
                if is_rtk_nav_mode and command != "HOLD":
                    self.get_logger().warn(f"[ROSNode] AUTO_CLEANING模式下拒绝指令: {command}，仅允许HOLD")
                    return
                if STATE_DICT[command] == "AUTO_CLEANING":
                    if not self._prepare_manual_resume_auto_entry():
                        return
                self._release_rc_for_manual_command(STATE_DICT[command])
                self.switch_state(command, wheel_only=STATE_DICT[command] == "HOLD")
                self._commit_manual_resume_auto_entry()
            elif command in STATE_DICT.values():
                # AUTO_CLEANING模式下只允许HOLD指令
                if is_rtk_nav_mode and command != "HOLD":
                    self.get_logger().warn(f"[ROSNode] AUTO_CLEANING模式下拒绝指令: {command}，仅允许HOLD")
                    return
                if command == "AUTO_CLEANING":
                    if not self._prepare_manual_resume_auto_entry():
                        return
                self._release_rc_for_manual_command(command)
                key = [k for k, v in STATE_DICT.items() if v == command][0]
                self.switch_state(key, wheel_only=command == "HOLD")
                self._commit_manual_resume_auto_entry()
            elif command in ("CHANGE_ROUTE", "CUSTOM"):
                route_id = cmd_obj.get("route_id", "")
                if route_id:
                    self.handle_route_change(route_id)
                else:
                    self.get_logger().warn("[ROSNode] CHANGE_ROUTE指令缺少route_id字段")
            elif command in ("UNLOADING", "MAGNETIC_UNLOADING_TEST"):
                # MQTT 的 UNLOADING 始终只执行出仓流程，结束后保持 HOLD。
                # 不能在 switch_state("u") 之前设置 hold 标志，因为 START
                # 初始化会清空该标志，导致结算阶段误切 AUTO_CLEANING。
                if self.is_in_bin_process and self.current_status in ("START", "UNLOADING"):
                    # 重复的 UNLOADING 不能清除已有的独立出仓标志。
                    # 之前第二次命令会被 switch_state 忽略，随后却走到
                    # 清理分支把 unloading_command_hold 置回 False。
                    self.magnetic_test_unloading_active = True
                    self.unloading_command_hold = True
                    self.get_logger().warn(
                        f"[MQTT] {command}：出仓流程已在执行，保持独立UNLOADING，"
                        "完成后停在HOLD"
                    )
                    return
                self._magnetic_unloading_request_pending = True
                try:
                    self.switch_state("u")
                finally:
                    # 即使初始化异常也不能留下放行标志，防止后续START绕过门控。
                    self._magnetic_unloading_request_pending = False
                if self.current_status == "START":
                    self.magnetic_test_unloading_active = True
                    self.unloading_command_hold = True
                    self.get_logger().warn(
                        f"[MQTT] {command}：直接执行UNLOADING_FORWARD"
                    )
                    self.current_status = "UNLOADING"
                else:
                    self.magnetic_test_unloading_active = False
                    self.unloading_command_hold = False
            elif command == "LOADING_SKIP_DOCK":
                # 进仓跳过 dock 传感器门控检测，GPS 导航照常执行
                self.loading_skip_dock_check = True
                self.get_logger().info("[ROSNode] LOADING_SKIP_DOCK：已启用跳过dock检测（GPS导航照常执行）")
                self.publish_state()
            elif command == "LOADING_NORMAL_DOCK":
                # 恢复正常的进仓流程（需要 dock 传感器归位检测）
                self.loading_skip_dock_check = False
                self.get_logger().info("[ROSNode] LOADING_NORMAL_DOCK：已恢复正常进仓流程（需dock归位检测）")
                self.publish_state()
            else:
                self.get_logger().warn(f"[ROSNode] 不支持的command：{command} (支持: GET_STATUS/键{list(STATE_DICT.keys())}或状态名{list(STATE_DICT.values())})")
                return
        except json.JSONDecodeError as e:
            self.get_logger().warn(f"[ROSNode] 消息不是有效JSON字典，尝试按字符串处理: {msg_data}, 错误: {e}")
            raw_command = msg_data.strip()

            if raw_command == "WAIT_RTK":
                if self._record_wait_rtk_point():
                    self.publish_state()
                return

            # Web 遥控器 MANUAL 模式：仅允许 GET_STATUS 和 DISABLE_CAMERA_REMOTE
            if self.web_control_active and raw_command not in ("GET_STATUS", "DISABLE_CAMERA_REMOTE"):
                self.get_logger().warn(
                    f"[WebRC] MANUAL模式独占控制中，忽略MQTT指令: {raw_command} "
                    f"(发送 [Web] AUTO 或云端 DISABLE_CAMERA_REMOTE 退出MANUAL模式)"
                )
                return

            # AUTO_CLEANING模式下只允许HOLD和RC_ENABLE/RC_DISABLE/DISABLE_CAMERA_REMOTE指令
            if is_rtk_nav_mode and raw_command not in ["HOLD", "RC_ENABLE", "RC_DISABLE", "DISABLE_CAMERA_REMOTE"]:
                self.get_logger().warn(f"[ROSNode] AUTO_CLEANING模式下拒绝指令: {raw_command}，仅允许HOLD/RC_ENABLE/RC_DISABLE/DISABLE_CAMERA_REMOTE")
                return
            if raw_command == "DISABLE_CAMERA_REMOTE":
                # 字符串格式的 DISABLE_CAMERA_REMOTE：复用 JSON 路径的同一逻辑
                # 构造临时 dict 传入已有处理分支会更好，但这里直接执行释放
                was_web_active = self.web_control_active
                was_rc = self.rc_control
                was_auto = (self.current_control_mode == "AUTO_CLEANING")

                self.web_control_active = False
                if self.rc_control:
                    self.rc_control = False
                if self.current_control_mode == "AUTO_CLEANING":
                    self.current_control_mode = "NORMAL"
                if self.is_in_bin_process:
                    self.is_in_bin_process = False
                    self.bin_process_origin_mode = None
                    self.bin_process_paused = False
                    if self.loading_timer is not None:
                        self.loading_timer.cancel()
                        self.loading_timer = None
                    if self.unloading_timer is not None:
                        self.unloading_timer.cancel()
                        self.unloading_timer = None
                    if self.direction_timer is not None:
                        self.direction_timer.cancel()
                        self.direction_timer = None
                self.set_motors_speed(0.0, 0.0)
                self.set_brush_speed(0.0)
                self.current_control_mode = "NORMAL"
                self.switch_state('h')

                parts = []
                if was_web_active:
                    parts.append("Web遥控器")
                if was_rc:
                    parts.append("RC遥控器")
                if was_auto:
                    parts.append("AUTO_CLEANING")
                self.get_logger().info(
                    f"[ROSNode] DISABLE_CAMERA_REMOTE(string) 云端强制释放控制权完成，"
                    f"已释放: {', '.join(parts) if parts else '无活跃控制源'}，"
                    f"当前状态: HOLD + NORMAL")
            elif raw_command in STATE_DICT:
                self._release_rc_for_manual_command(STATE_DICT[raw_command])
                self.switch_state(raw_command, wheel_only=STATE_DICT[raw_command] == "HOLD")
            elif raw_command in STATE_DICT.values():
                self._release_rc_for_manual_command(raw_command)
                key = [k for k, v in STATE_DICT.items() if v == raw_command][0]
                self.switch_state(key, wheel_only=raw_command == "HOLD")
            else:
                self.get_logger().error(f"[ROSNode] 无效的字符串指令：{raw_command} (仅支持: {list(STATE_DICT.keys())})")
            self.publish_state()
        except Exception as e:
            # 修复问题2：移除ROS2不支持的exc_info参数，直接拼接异常信息和堆栈（可选：手动打印堆栈）
            self.get_logger().error(f"[ROSNode] 处理消息时发生未知错误: {msg_data}, 错误: {str(e)}, 堆栈信息: {traceback.format_exc()}")
            # 可选：如果需要打印完整堆栈，需先导入traceback模块（import traceback）
            self.publish_state()

    def _record_wait_rtk_point(self):
        """Record one current RTK point without changing motion state."""
        seq = record_rtk_point(
            self.rtk_points_file,
            self.current_lon,
            self.current_lat,
            self.rtk_position_status,
            self.rtk_orientation_status,
        )
        if seq is not None:
            self.rtk_point_seq = seq
            self.get_logger().info(f"[RTK采点] 已记录序号 {seq} 到 {self.rtk_points_file}")
            return True
        else:
            self.get_logger().warn("[RTK采点] 当前经纬度无效，未记录")
            return False

    def _request_charge_if_docked(self, source: str) -> bool:
        """仅在DISABLE且0.5秒内原始磁导航至少6位触发时请求充电。"""
        if self.current_status != "DISABLE":
            return False
        # 所有启动路径都在此检查，低电量恢复不能绕过磁导航到位条件。
        # 不使用magnetic_last_time：它是error话题时间，并非mask的采样时间。
        if (
            self.magnetic_mask_update_time is None
            or not 0.0 <= time.monotonic() - self.magnetic_mask_update_time <= 0.5
            or self.magnetic_raw_mask.bit_count() < self.magnetic_loading_end_active_bits
        ):
            return False
        if self.is_charging is True:
            return False
        if self.charging_i > 1.0:
            self.is_charging = True
            self.is_charge_paused = False
            self.get_logger().info(
                f"[充电] {source}检测到充电电流{self.charging_i:.2f}A，"
                "视为已在充电，跳过重复启动"
            )
            return False

        now = time.monotonic()
        if self._charge_start_pending:
            return False
        if now - self._charge_start_last_attempt < self._charge_start_retry_interval:
            return False
        self._charge_start_last_attempt = now

        if not self.cli_start_charge.service_is_ready():
            self.get_logger().warn(
                f"[充电] {source}确认到位，但start_charging服务尚未就绪，"
                f"{self._charge_start_retry_interval:.0f}s后重试"
            )
            return False

        self._charge_start_pending = True
        self.get_logger().info(
            f"[充电] {source}确认到位，当前状态=DISABLE，发起启动充电请求"
        )
        try:
            self.start_charge_async()
        except Exception as exc:
            self._charge_start_pending = False
            self.get_logger().error(f"[充电] 启动充电请求发送失败：{exc}")
            return False
        return True

    def get_adaptive_turn_speed(self, yaw_error_abs: float) -> float:
        """
        分级自适应转向基准速度（核心：大误差快，小误差慢）
        无需减小PID参数，通过基准速度分级实现快慢切换
        """
        if yaw_error_abs > 30:
            return 1.0 * self.motor_ctrl.BASE_SPEED # type: ignore # 大误差（>30°）：快速转向
        elif yaw_error_abs > 10:
            return 0.8 * self.motor_ctrl.BASE_SPEED   # 中误差（10°~30°）：中等速度
        else:
            return 0.3 * self.motor_ctrl.BASE_SPEED  # 小误差（<10°）：慢速转向，防止超调

    def handle_unloading_step(self):
        """前进出仓，停车结算后按命令进入 AUTO 或保持 HOLD。"""
        # timer 取消后可能仍有已排队回调；它不能在其他状态继续写速度。
        settling = self.unloading_phase == "UNLOADING_SETTLING"
        if not self.is_in_bin_process or (
                self.current_status not in ("START", "UNLOADING") and not settling):
            return

        # 如果流程被暂停，短路返回，等待恢复
        if self.bin_process_paused:
            return

        current_time = time.monotonic()
        if self.unloading_phase is None:
            self.unloading_phase = "UNLOADING_FORWARD"
            self.unloading_start_time = current_time
            self.get_logger().info(f"[START] 初始化完成，当前阶段：{self.unloading_phase}")

        if self.unloading_phase == "UNLOADING_FORWARD":
            if current_time - self.unloading_start_time < self.unloading_forward_duration_sec:
                base_speed = self.motor_ctrl.BASE_SPEED
                correction = self._unloading_magnetic_correction()
                self.set_motors_speed(
                    -base_speed - correction,
                    base_speed - correction,
                )
            else:
                self.set_motors_speed(0.0, 0.0)
                self.get_logger().info("[START] 出仓运动完成")
                # 先向RTK发布HOLD，再以非阻塞的结算阶段等待其停止处理。
                # 此时仍保持is_in_bin_process=True，拒绝新的START或控制权切换。
                self.unloading_phase = "UNLOADING_SETTLING"
                self.unloading_settle_start_time = current_time
                self.current_status = "HOLD"
                self.current_control_mode = "NORMAL"
                self.set_brush_speed(0.0)
                state_msg = String()
                state_msg.data = self.current_status
                self.state_pub.publish(state_msg)
                self.get_logger().info(
                    f"[START] 进入出仓结算阶段，保持HOLD {UNLOADING_SETTLE_DURATION:.1f}s")

        # ========== 阶段2：非阻塞结算并切入自动导航 ==========
        elif self.unloading_phase == "UNLOADING_SETTLING":
            self.set_motors_speed(0.0, 0.0)
            settle_start = self.unloading_settle_start_time or current_time
            if current_time - settle_start < UNLOADING_SETTLE_DURATION:
                return

            if self.unloading_command_hold:
                self.get_logger().info(
                    "[UNLOADING] MQTT直接出仓测试完成，保持HOLD，不进入AUTO_CLEANING"
                )
                self._cancel_bin_process_timers()
                self.is_in_bin_process = False
                self.bin_process_origin_mode = None
                self.bin_process_paused = False
                self.unloading_phase = None
                self.unloading_settle_start_time = None
                self.magnetic_test_unloading_active = False
                self.unloading_command_hold = False
                self.current_control_mode = "NORMAL"
                self.current_status = "HOLD"
                state_msg = String()
                state_msg.data = self.current_status
                self.state_pub.publish(state_msg)
                return

            self.get_logger().info("[START] 出仓结算完成，切换到AUTO_CLEANING")
            self._cancel_bin_process_timers()
            self.is_in_bin_process = False
            self.bin_process_origin_mode = None
            self.bin_process_paused = False
            self.unloading_phase = None
            self.unloading_settle_start_time = None
            self.switch_state("r")

    def _unloading_magnetic_correction(self) -> float:
        """Use a fresh sensor mask for forward steering and return zero off the line."""
        if not (self.enable_magnetic_navigation and self.unloading_use_magnetic_navigation):
            return 0.0
        if (self.magnetic_mask_update_time is None
                or not 0.0 <= time.monotonic() - self.magnetic_mask_update_time <= 0.25):
            return 0.0
        mask = self.magnetic_raw_mask & 0xFF
        if mask in (0, 0xFF):
            return 0.0
        correction = self.magnetic_kp * calculate_magnetic_error(mask)
        return max(-self.magnetic_max_correction, min(self.magnetic_max_correction, correction))


    # def handle_loading_step(self):
    #     """进仓分步处理（核心修复：角度计算、IMU校验、频率适配）"""
    #     # 如果流程被暂停，短路返回，等待恢复
    #     if self.bin_process_paused:
    #         return

    #     if self.loading_phase is None:
    #         self.get_logger().warn("[ROSNode] 进仓阶段未初始化，停止定时器")
    #         if self.loading_timer is not None:
    #             self.loading_timer.cancel()
    #             self.loading_timer = None
    #         self.is_in_bin_process = False  # 重置进出仓标记
    #         self.bin_process_origin_mode = None
    #         self.bin_process_paused = False
    #         return

    #     # 前置校验：IMU数据是否有效且最新
    #     # if self.imu_yaw_deg is None or (time.time() - self.last_imu_update_time) > self.imu_update_interval:
    #     #     self.get_logger().warn("[LOADING] IMU数据过期/无效，跳过本次处理")
    #     #     return

    #     try:
    #         current_time = time.time()

    #         # ========== 阶段1：调整进仓角度 ==========
    #         if self.loading_phase == "LOADING_TURN":

    #             # 修正：使用归一化的角度差计算
    #             correction = self.get_speed_correction(self.loading_turn_target_deg)  # 目标航向为180度（假设进仓方向为正后方）
    #             yaw_diff = self.get_heading_error(self.loading_turn_target_deg)
    #             turn_speed = self.get_adaptive_turn_speed(yaw_diff)
    #             left_speed = turn_speed + correction
    #             right_speed = turn_speed + correction
    #             self.set_motors_speed(left_speed, right_speed)
    #             # self.get_logger().info(
    #             #     f"[LOADING] 角度调整阶段 - 当前航向{self.imu_yaw_deg:.2f}deg，"
    #             #     f"目标{self.loading_turn_target_deg:.2f}deg，差值{yaw_diff:.2f}deg"
    #             # )

    #             if abs(yaw_diff) < self.yaw_diff_min:
    #                 self.get_logger().info("[LOADING] 角度调整完成，进入后退进仓阶段")
    #                 self.loading_phase = "LOADING_FOWARD"
    #                 self.loading_backward_start_time = current_time
    #             elif current_time - self.loading_start_time > self.loading_turn_time:
    #                 self.get_logger().warn("[LOADING] 角度调整超时，强制进入后退阶段")
    #                 self.loading_phase = "LOADING_FOWARD"
    #                 self.loading_backward_start_time = current_time

    #         # ========== 阶段2：后退进仓 ==========
    #         elif self.loading_phase == "LOADING_FOWARD":
    #             if current_time - self.loading_backward_start_time < self.loading_backward_threshold:
    #                 correction = 0
    #                 left_speed = self.motor_ctrl.BASE_SPEED + correction
    #                 right_speed = -(self.motor_ctrl.BASE_SPEED + correction)
    #                 self.set_motors_speed(left_speed, right_speed)
    #                 self.get_logger().info(f"[LOADING] 后退进仓阶段 - 已持续{current_time - self.loading_backward_start_time:.1f}秒")
    #             else:
    #                 self.get_logger().info("[LOADING] 后退进仓完成，进入完成阶段")
    #                 self.loading_phase = "COMPLETE"

    #         # ========== 阶段3：进仓完成 ==========
    #         elif self.loading_phase == "COMPLETE":
    #             self.get_logger().info("[LOADING] 进仓流程完成")
    #             self.set_motors_speed(0, 0)
    #             self.loading_timer.cancel()
    #             self.loading_timer = None
    #             self.nav_status = "IDLE"
    #             self.is_in_bin_process = False  # 重置进出仓标记
    #     except Exception as e:
    #         self.get_logger().error(f"[LOADING] 执行异常：{str(e)}")
    #         self.is_in_bin_process = False  # 异常时也重置标记
    def fail_loading_process(self, reason: str) -> None:
        """进仓前置/对准失败：停车、上报超时故障并退出进仓流程。"""
        self.loading_timeout_error = True
        self.complete_state = False
        self.get_logger().error(reason)
        self.set_motors_speed(0.0, 0.0)
        if self.loading_timer is not None:
            self.loading_timer.cancel()
            self.loading_timer = None
        self.is_in_bin_process = False
        self.loading_phase = None
        self.loading_countdown_started = False
        self.loading_direct_elapsed = 0.0
        self.loading_direct_last_update_time = None
        self.loading_direct_motion_active = False
        self._nav_sub_phase = None
        self._loading_approach_pending = False
        self.nav_status = "IDLE"
        # 不能直接设置完成状态DISABLE，设置为HOLD
        self.switch_state('h')
        self.publish_state()

    def handle_loading_step(self):
        # timer 取消后可能仍有已排队回调；它不能在其他状态继续写速度。
        if not self.is_in_bin_process or self.current_status != "LOADING":
            return
        brush = getattr(self, "_kinco_brush", None)
        if brush is not None and brush.wheel_motion_blocked:
            self.set_motors_speed(0.0, 0.0)
            return

        current_time = time.time()
        if self._handoff_to_magnetic_loading_if_ready(current_time):
            return

        # ========== 阶段0：导航到进仓目标GPS点（不依赖dock传感器） ==========
        # 参考 rtk_nav move_to_first_waypoint: 先航向对准，再 Stanley 直线行驶
        if self.loading_phase == "LOADING_NAV_TO_GPS":
            target_lon, target_lat = self._loading_nav_target()
            approach_leg = self._loading_approach_pending
            gps_dist = self.haversine_distance(
                self.current_lon, self.current_lat, target_lon, target_lat)
            target_label = "进仓前置点" if approach_leg else "进仓点"

            if self.current_lon == 0.0 and self.current_lat == 0.0:
                self.fail_loading_process("[LOADING] GPS坐标无效，停车并上报进仓故障")
                return

            # 整体超时检查（前置点与真实进仓点共用同一超时）
            if current_time - self.loading_nav_start_time > self.loading_nav_timeout:
                self.fail_loading_process(
                    f"[LOADING] 导航到{target_label}超时({self.loading_nav_timeout:.0f}s)，"
                    f"当前距离{gps_dist:.1f}m，停车并上报进仓故障")
                return

            # 到达前置点：停车，改为接近真实进仓点并重新对准
            if approach_leg and gps_dist <= self._loading_nav_arrive_threshold():
                self._loading_approach_pending = False
                real_dist = self.haversine_distance(
                    self.current_lon, self.current_lat,
                    self.loading_gps[0], self.loading_gps[1])
                self.get_logger().info(
                    f"[LOADING] 已到达进仓前置点({gps_dist:.2f}m <= "
                    f"{LOADING_APPROACH_ARRIVE_THRESHOLD}m)，"
                    f"开始接近真实进仓点，距离{real_dist:.2f}m")
                self._reset_loading_nav_align(current_time, real_dist)
                self.set_motors_speed(0.0, 0.0)
                return

            # 到达目标点，转入角度调整阶段
            if not approach_leg and gps_dist <= NAV_ARRIVE_THRESHOLD:
                self.get_logger().info(
                    f"[LOADING] 已到达进仓点附近({gps_dist:.1f}m <= {NAV_ARRIVE_THRESHOLD}m)，"
                    f"开始进仓角度调整")
                self.magnetic_heading_target_yaw = self.loading_turn_target_deg
                self.loading_phase = "LOADING_TURN"
                self.loading_start_time = current_time
                self.loading_turn_slow_started_at = None
                self.loading_turn_slow_reference_yaw = None
                self.loading_turn_speed_boosted = False
                self.yaw_stable_count = 0
                self.set_motors_speed(0.0, 0.0)
                return

            # 计算目标方位角（前置点阶段指向前置点）
            target_bearing = self.bearing_to_target(
                self.current_lon, self.current_lat, target_lon, target_lat)

            # --- 子阶段1：航向对准（始终对准进仓目标航向，按目标前后选择行驶方向） ---
            if self._nav_sub_phase == "ALIGN":
                self._nav_use_backward, align_error = self._loading_nav_direction(
                    target_bearing
                )

                # 航向对准超时
                if current_time - self._nav_align_start_time > self._nav_align_timeout:
                    if (approach_leg
                            and abs(align_error) <= LOADING_APPROACH_ALIGN_ACCEPT_DEG):
                        self.get_logger().warn(
                            f"[LOADING] 前置点航向对准超时"
                            f"({self._nav_align_timeout:.0f}s)，"
                            f"残余误差{abs(align_error):.1f}°≤"
                            f"{LOADING_APPROACH_ALIGN_ACCEPT_DEG:.1f}°，"
                            "放行进入直线行驶"
                        )
                        self._nav_drive_heading = (
                            self._loading_nav_drive_heading(target_bearing)
                        )
                        self._nav_sub_phase = "DRIVE"
                        self._nav_align_stable_count = 0
                        self.set_motors_speed(0.0, 0.0)
                        return
                    self.fail_loading_process(
                        f"[LOADING] 航向对准超时({self._nav_align_timeout:.0f}s)，"
                        f"当前误差{abs(align_error):.1f}°，停车并上报进仓故障")
                    return

                yaw_diff = abs(align_error)

                # 稳定判定（参照 LOADING_TURN: 连续3次误差<0.3°）
                if yaw_diff < self.yaw_diff_min:
                    self._nav_align_stable_count += 1
                    if self._nav_align_stable_count >= 3:
                        self._nav_drive_heading = self._loading_nav_drive_heading(
                            target_bearing
                        )
                        self.get_logger().info(
                            f"[LOADING] 航向对准完成（误差{yaw_diff:.1f}°），"
                            f"进入{'后退' if self._nav_use_backward else '前进'}直线行驶阶段，"
                            f"距目标{gps_dist:.1f}m")
                        self._nav_sub_phase = "DRIVE"
                        self._nav_align_stable_count = 0
                        self.set_motors_speed(0.0, 0.0)
                        return
                else:
                    self._nav_align_stable_count = 0

                # 原地旋转：使用与 LOADING_TURN 相同的转向逻辑
                align_target = self._loading_nav_drive_heading(target_bearing)
                correction = self.get_speed_correction(align_target)
                turn_speed = 0.5 * self.get_adaptive_turn_speed(abs(align_error))
                turn_speed = turn_speed if align_error <= 0 else -turn_speed
                self.set_motors_speed(turn_speed + correction, turn_speed + correction)
                if (current_time - getattr(self, "_last_nav_align_log_time", 0.0)
                        >= 2.0):
                    self.get_logger().info(
                        f"[LOADING] 前置点对准中：目标方位{target_bearing:.1f}°，"
                        f"航向{self.imu_yaw_deg:.1f}°，误差{align_error:.1f}°，"
                        f"{'后退' if self._nav_use_backward else '前进'}，"
                        f"距离{gps_dist:.2f}m，轮速指令={turn_speed + correction:.2f}"
                    )
                    self._last_nav_align_log_time = current_time
                return

            # --- 子阶段2：直线行驶（航向差速纠偏，避免偏移目标） ---
            # 距离<1m时停下重算方位再对准一次，避免GPS漂移导致直线冲过头
            if self._nav_sub_phase == "DRIVE" and not self._nav_realign_done and gps_dist < NAV_REALIGN_DIST:
                self.get_logger().info(
                    f"[LOADING] 距离{gps_dist:.1f}m < {NAV_REALIGN_DIST}m，"
                    f"暂停直线行驶，重新对准目标方位")
                self._nav_sub_phase = "ALIGN"
                self._nav_align_stable_count = 0
                self._nav_align_start_time = current_time
                self._nav_drive_heading = None
                self._nav_realign_done = True
                self.set_motors_speed(0.0, 0.0)
                return

            if self._nav_sub_phase == "DRIVE":
                # 速度缩放（参照 rtk_nav: speed_scale = max(0.2, dist/LOW_DISTANCE*0.7)）
                if gps_dist < NAV_LOW_DISTANCE:
                    speed_scale = max(0.2, gps_dist / NAV_LOW_DISTANCE * 0.7)
                    move_speed = NAV_SPEED_BASE * speed_scale
                else:
                    move_speed = NAV_SPEED_BASE

                # ── 航向差速纠偏：根据航向误差进行差速调节 ──
                drive_target_heading = self._nav_drive_heading
                if approach_leg and gps_dist < NAV_REALIGN_DIST:
                    # 近点按当前方位持续追踪，避免锁定旧方位后绕目标打转。
                    drive_target_heading = self._loading_nav_drive_heading(
                        target_bearing
                    )
                if drive_target_heading is None:
                    drive_target_heading = self._loading_nav_drive_heading(
                        target_bearing
                    )
                heading_err = self.get_heading_error(drive_target_heading)

                if abs(heading_err) < NAV_DRIVE_DEADZONE:
                    correction = 0.0
                else:
                    # 近距离缩放 KP，避免 GPS 噪声导致纠偏过大而振荡
                    if gps_dist < NAV_LOW_DISTANCE:
                        kp_scale = max(0.25, gps_dist / NAV_LOW_DISTANCE)
                    else:
                        kp_scale = 1.0
                    correction = heading_err * NAV_DRIVE_KP * kp_scale
                    correction_limit = NAV_DRIVE_MAX_CORR
                    if approach_leg and gps_dist < NAV_LOW_DISTANCE:
                        # 低前进速度下限制纠偏差速，避免形成小半径绕圈。
                        correction_limit = min(
                            correction_limit, 0.5 * move_speed
                        )
                    correction = max(
                        -correction_limit, min(correction_limit, correction)
                    )

                if self._nav_use_backward:
                    # 后退：左正右负（left=+v=后退, right=-v=后退）
                    # heading_err>0(目标在右)→correction>0→左慢右快→右转(CW) ✓
                    left_speed = move_speed - correction
                    right_speed = -move_speed - correction
                else:
                    # 前进：左负右正（left=-v=前进, right=+v=前进）
                    # heading_err<0(目标在左)→correction<0→左慢右快→左转(CCW) ✓
                    left_speed = -move_speed - correction
                    right_speed = move_speed - correction
                self.set_motors_speed(left_speed, right_speed)

                if not hasattr(self, '_last_nav_log_time'):
                    self._last_nav_log_time = 0.0
                if current_time - self._last_nav_log_time > 2.0:
                    self._last_nav_log_time = current_time
                    self.get_logger().info(
                        f"[LOADING] 导航中→{target_label}({'后退' if self._nav_use_backward else '前进'}): "
                        f"距离{gps_dist:.1f}m, 速度{move_speed:.1f}, "
                        f"方位{target_bearing:.1f}°, 航向{self.imu_yaw_deg:.1f}°, "
                        f"航向差{heading_err:.1f}°, 纠偏{correction:+.2f}")
                return

        if self.loading_phase == "LOADING_DIRECT_BACKWARD":
            current_time = time.time()
            if self.magnetic_loading_complete_pending:
                self.get_logger().info(
                    f"[LOADING] 检测到末端横向磁条，"
                    f"连续{self.magnetic_loading_end_count_required}次至少"
                    f"{self.magnetic_loading_end_active_bits}个传感器触发，进入进仓完成"
                )
                self.loading_phase = "COMPLETE"
                self.magnetic_loading_complete_pending = False
                self.finish_loading_process()
                return
            if self.loading_countdown_started:
                # 倒计时按中心稳定时刻开始的实际墙钟时间累计。
                # 纠偏、短暂停车和搜索期间不再扣除进仓时间，避免车辆
                # 已经走完磁条距离却因有效运动时间不足而进入搜索失败。
                if self.loading_direct_start_time is not None:
                    self.loading_direct_elapsed = max(
                        0.0, current_time - self.loading_direct_start_time
                    )
                self.loading_direct_last_update_time = current_time
            self.loading_direct_motion_active = False
            # 磁导航模式下，直线进仓倒计时必须从首次稳定检测到中心点后开始。
            # 只累计实际下发直线后退指令的时间；停车、搜索和中心微调均暂停。
            if self.enable_magnetic_navigation and not self.magnetic_precise_ready:
                elapsed_time = self.loading_direct_elapsed
            else:
                if not self.loading_countdown_started:
                    # 磁条中心稳定后立即开始倒计时；航向角只用于倒计时期间的
                    # 小幅辅助纠偏，不能因为配置航向与当前车头差异过大而永远阻塞。
                    self.loading_countdown_started = True
                    self.loading_direct_start_time = current_time
                    self.loading_direct_elapsed = 0.0
                    self.loading_direct_last_update_time = current_time
                    heading_error = None
                    if (self.magnetic_heading_target_yaw is not None
                            and self.imu_yaw_deg is not None):
                        heading_error = self.get_heading_error(
                            self.magnetic_heading_target_yaw)
                    self.get_logger().info(
                        f"[LOADING] 中心稳定，开始一次性后退倒计时，"
                        f"航向差={heading_error if heading_error is not None else 'None'}°"
                    )
                    elapsed_time = 0.0
                else:
                    elapsed_time = self.loading_direct_elapsed
            if elapsed_time < self.loading_direct_timeout:
                # 磁导航直线进仓使用与出仓一致的基础轮速；搜索和中心微调
                # 仍在各自分支单独限速，避免降低稳定跟线阶段的速度。
                # 进仓后退速度降为原来的50%，给末端横向磁条留出更充分的
                # 采样和制动距离，完成判定只依赖末端磁条而不依赖计时。
                base_speed = self.motor_ctrl.BASE_SPEED * 0.5

                # 仅在该直线阶段使用磁导航；开关关闭时保留原航向角控制。
                if self.enable_magnetic_navigation and self.magnetic_tracking_ready:
                    heading_error = None
                    if (self.imu_yaw_deg is not None
                            and self.magnetic_heading_target_yaw is not None):
                        heading_error = self.get_heading_error(self.magnetic_heading_target_yaw)

                    if not self.magnetic_precise_ready:
                        # 已进入直线后退后不再运行中心微调超时计时器；
                        # 持续沿磁条后退并按当前误差纠偏，不停车、不重新搜索。
                        magnetic_correction = self.get_magnetic_correction(reverse=True) or 0.0
                        micro_speed = max(1.8, base_speed * 0.5)
                        # 内侧单点信号需要更强横向位移，避免长期停留在0x04/0x06，
                        # 持续向中间传感器区域收敛。
                        # 窄磁条下单点/双点信号的误差会在相邻采样位之间跳变，
                        # 过大的差速会把车体从磁条一侧直接甩到另一侧。
                        correction = max(-2.2, min(2.2, magnetic_correction))
                        if (self.imu_yaw_deg is not None
                                and self.magnetic_heading_target_yaw is not None):
                            heading_error = self.get_heading_error(
                                self.magnetic_heading_target_yaw
                            )
                            heading_correction = max(
                                -0.8, min(0.8, heading_error * 0.08)
                            )
                        else:
                            heading_correction = 0.0
                        left_speed = micro_speed - correction - heading_correction
                        right_speed = -micro_speed - correction - heading_correction
                        self.set_motors_speed(left_speed, right_speed)
                        self.loading_direct_motion_active = True
                        return

                    # 后退倒计时期间不再因精准中心确认而停车等待。
                    # 窄磁条会反复跨过相邻采样位，固定停车保护会造成数秒
                    # 停顿；保持后退并继续使用磁误差和航向角做小幅纠偏。
                if self.enable_magnetic_navigation and not self.magnetic_tracking_ready:
                    # 后退过程中只要仍有磁条信号，就保持后退计时并直接按误差纠偏。
                    # 不再切入独立 SEARCH/RECOVER 流程，避免把磁条末端前的正常
                    # 后退时间消耗在原地摆动/恢复上。
                    degraded_correction = self.get_magnetic_correction(reverse=True)
                    if self.magnetic_mask and degraded_correction is not None:
                        correction = max(-2.2, min(2.2, degraded_correction))
                        left_speed = base_speed - correction
                        right_speed = -base_speed - correction
                        if (self.imu_yaw_deg is not None
                                and self.magnetic_heading_target_yaw is not None):
                            heading_error = self.get_heading_error(
                                self.magnetic_heading_target_yaw
                            )
                            heading_correction = max(
                                -2.0, min(2.0, heading_error * 0.15)
                            )
                            left_speed -= heading_correction
                            right_speed -= heading_correction
                        self.set_motors_speed(left_speed, right_speed)
                        self.loading_direct_motion_active = True
                        if (current_time - getattr(
                                self, "last_degraded_loading_log_time", 0.0) >= 2.0):
                            self.get_logger().info(
                                f"[LOADING] 后退中磁条偏离，保持计时并纠偏 "
                                f"mask=0x{self.magnetic_mask:02X} "
                                f"correction={correction:+.2f}"
                            )
                            self.last_degraded_loading_log_time = current_time
                        return
                    now = time.time()
                    if self.magnetic_search_phase_start <= 0.0:
                        self.magnetic_search_phase_start = now
                    if self.magnetic_search_reference_yaw is None:
                        self.magnetic_search_reference_yaw = self.imu_yaw_deg
                    elapsed = now - self.magnetic_search_phase_start
                    phase = self.magnetic_search_phase
                    yaw_error = None
                    if self.imu_yaw_deg is not None and self.magnetic_search_recover_target_yaw is not None:
                        yaw_error = self.get_heading_error(self.magnetic_search_recover_target_yaw)
                    if (phase == "BACKWARD_RETRY"
                            and elapsed >= self.magnetic_search_retry_backward_duration):
                        phase = self._magnetic_search_phase_from_mask(self.magnetic_mask)
                        self.magnetic_search_active_duration = (
                            self._magnetic_search_duration_from_mask(self.magnetic_mask)
                        )
                        self.magnetic_search_reference_yaw = self.imu_yaw_deg
                        self.magnetic_search_recover_target_yaw = None
                    elif (phase in ("RIGHT_SEARCH", "LEFT_SEARCH")
                            and elapsed >= self.magnetic_search_active_duration):
                        phase = "RIGHT_RECOVER" if phase == "RIGHT_SEARCH" else "LEFT_RECOVER"
                        self.magnetic_search_recover_target_yaw = self.magnetic_search_reference_yaw
                    elif phase in ("RIGHT_RECOVER", "LEFT_RECOVER"):
                        recovered = yaw_error is not None and abs(yaw_error) <= 2.0
                        if recovered or elapsed >= self.magnetic_search_recover_timeout:
                            recent_signal = (
                                bool(self.magnetic_mask)
                                or now - self.magnetic_last_nonzero_time <= 0.8
                            )
                            # 恢复阶段结束时若仍有磁条信号，继续后退搜索。
                            # 不能因阶段切换瞬间的一个mask=0采样直接进入STOP。
                            phase = (
                                "LEFT_SEARCH"
                                if phase == "RIGHT_RECOVER" or recent_signal
                                else "STOP"
                            )
                            self.magnetic_search_reference_yaw = self.imu_yaw_deg
                            self.magnetic_search_recover_target_yaw = None
                            self.magnetic_search_failure_logged = False
                    if phase != self.magnetic_search_phase:
                        self.magnetic_search_phase = phase
                        self.magnetic_search_phase_start = now
                        self.get_logger().info(
                            f"[LOADING][MagneticSearch] 阶段切换={phase} "
                            f"yaw={self.imu_yaw_deg} target={self.magnetic_search_recover_target_yaw} "
                            f"error={yaw_error} duration={elapsed:.2f}s"
                        )
                    if phase == "STOP":
                        self.set_motors_speed(0.0, 0.0)
                        stop_center_candidate, stop_center_error = (
                            self._magnetic_center_candidate(self.magnetic_mask)
                        )
                        stop_precise_candidate = self._magnetic_precise_candidate(
                            self.magnetic_mask, stop_center_error
                        )
                        if stop_center_candidate or stop_precise_candidate:
                            # STOP阶段重新收到中心附近信号时，给稳定计数留出时间，
                            # 不能因为tracking_ready尚未累计3次就直接报搜索失败。
                            self.magnetic_tracking_ready = True
                            self.magnetic_center_count = 3
                            self.magnetic_center_lost_count = 0
                            self.magnetic_search_failure_logged = False
                            self.magnetic_search_phase = (
                                self._magnetic_search_phase_from_mask(self.magnetic_mask)
                            )
                            self.magnetic_search_active_duration = (
                                self._magnetic_search_duration_from_mask(self.magnetic_mask)
                            )
                            self.magnetic_search_phase_start = current_time
                            self.magnetic_search_reference_yaw = self.imu_yaw_deg
                            self.magnetic_search_recover_target_yaw = None
                            if stop_precise_candidate:
                                self.magnetic_precise_count = self.magnetic_precise_required
                                self.magnetic_precise_ready = True
                                self.magnetic_precise_lost_count = 0
                                self.magnetic_precise_ready_time = current_time
                                if self.magnetic_heading_target_yaw is None:
                                    self.magnetic_heading_target_yaw = self.loading_turn_target_deg
                            else:
                                self.magnetic_precise_count = 0
                                self.magnetic_precise_ready = False
                                self.magnetic_precise_ready_time = None
                            self.get_logger().info(
                                f"[LOADING][MagneticSearch] STOP阶段重新检测到中心附近信号，"
                                f"mask=0x{self.magnetic_mask:02X} error={stop_center_error}，"
                                "继续进仓纠偏"
                            )
                            return
                        if self.magnetic_mask:
                            # STOP阶段收到边缘信号时继续搜索，只有完全无信号才判定失败。
                            self.magnetic_search_phase = self._magnetic_search_phase_from_mask(
                                self.magnetic_mask
                            )
                            self.magnetic_search_active_duration = (
                                self._magnetic_search_duration_from_mask(self.magnetic_mask)
                            )
                            self.magnetic_search_phase_start = current_time
                            self.magnetic_search_reference_yaw = self.imu_yaw_deg
                            self.magnetic_search_recover_target_yaw = None
                            self.magnetic_search_failure_logged = False
                            self.get_logger().info(
                                f"[LOADING][MagneticSearch] STOP阶段收到边缘信号"
                                f"mask=0x{self.magnetic_mask:02X}，继续搜索"
                            )
                            return
                        if not self.magnetic_search_failure_logged:
                            if self.magnetic_search_retry_count < self.magnetic_search_retry_max:
                                self.magnetic_search_retry_count += 1
                                self.magnetic_search_phase = "BACKWARD_RETRY"
                                self.magnetic_search_phase_start = current_time
                                self.magnetic_search_reference_yaw = self.imu_yaw_deg
                                self.magnetic_search_recover_target_yaw = None
                                self.get_logger().warn(
                                    "[LOADING][MagneticSearch] 左右搜索均未找到目标，"
                                    f"已回正，直线后退"
                                    f"{self.magnetic_search_retry_backward_duration:.1f}秒后重新尝试搜索"
                                )
                                return
                            self.magnetic_search_failure_logged = True
                            self.fail_loading_process(
                                f"[LOADING][MagneticSearch] 搜索失败：每次搜索均已差速前进恢复原位，"
                                f"但仍无有效磁导航信号，mask=0x{self.magnetic_mask:02X}，"
                                "主动进入HOLD并上报进仓故障"
                            )
                            return
                    else:
                        # 搜索阶段增加后退分量，单次约产生6~8cm有效后退位移；
                        # 恢复阶段仍使用较低速度，避免归位过冲。
                        if phase == "BACKWARD_RETRY":
                            retry_speed = 13.0
                            self.set_motors_speed(retry_speed, -retry_speed)
                            self.loading_direct_motion_active = True
                            return
                        if phase in ("RIGHT_SEARCH", "LEFT_SEARCH"):
                            scan_speed = max(4.5, base_speed * 0.45)
                        else:
                            scan_speed = max(3.342254, base_speed * 0.3)
                        turn = (
                            self.magnetic_search_turn_speed
                            if phase in ("RIGHT_SEARCH", "LEFT_SEARCH")
                            else self.magnetic_search_recover_turn_speed
                        )
                        sign = {
                            "RIGHT_SEARCH": 1.0,
                            "RIGHT_RECOVER": -1.0,
                            "LEFT_SEARCH": -1.0,
                            "LEFT_RECOVER": 1.0,
                        }[phase]
                        if phase in ("RIGHT_RECOVER", "LEFT_RECOVER"):
                            # 恢复原位时必须差速前进，抵消搜索造成的航向偏移，避免后退纠偏形成 S 线。
                            left_speed = -scan_speed + sign * turn
                            right_speed = scan_speed + sign * turn
                        else:
                            # 搜索阶段保持低速后退并叠加小幅转向。
                            left_speed = scan_speed + sign * turn
                            right_speed = -scan_speed + sign * turn
                        self.set_motors_speed(left_speed, right_speed)
                        self.loading_direct_motion_active = False
                    return
                magnetic_correction = self.get_magnetic_correction(reverse=True)
                if self.enable_magnetic_navigation:
                    if magnetic_correction is None:
                        mask_age = (
                            time.monotonic() - self.magnetic_mask_update_time
                            if self.magnetic_mask_update_time is not None
                            else None
                        )
                        fallback_error = None
                        if (
                            self.magnetic_raw_mask
                            and mask_age is not None
                            and 0.0 <= mask_age <= 0.5
                        ):
                            fallback_error = calculate_magnetic_error(
                                self.magnetic_raw_mask
                            )
                        if fallback_error is not None:
                            magnetic_correction = max(
                                -self.magnetic_max_correction,
                                min(
                                    self.magnetic_max_correction,
                                    -self.magnetic_kp * fallback_error,
                                ),
                            )
                            if (
                                current_time - self.magnetic_fallback_last_log_time
                                >= 2.0
                            ):
                                self.get_logger().warn(
                                    "[LOADING] 磁导航纠偏数据失效，使用新鲜原始磁条信号回退"
                                )
                                self.magnetic_fallback_last_log_time = current_time
                        else:
                            self.magnetic_tracking_ready = False
                            self.magnetic_precise_ready = False
                            self.magnetic_precise_count = 0
                            self.magnetic_precise_ready_time = None
                            if self.magnetic_search_phase not in (
                                "RIGHT_SEARCH", "LEFT_SEARCH",
                                "RIGHT_RECOVER", "LEFT_RECOVER",
                                "BACKWARD_RETRY",
                            ):
                                search_mask = (
                                    self.magnetic_raw_mask or self.magnetic_mask
                                )
                                self.magnetic_search_phase = (
                                    self._magnetic_search_phase_from_mask(search_mask)
                                )
                                self.magnetic_search_active_duration = (
                                    self._magnetic_search_duration_from_mask(search_mask)
                                )
                                self.magnetic_search_phase_start = current_time
                                self.magnetic_search_reference_yaw = self.imu_yaw_deg
                                self.magnetic_search_recover_target_yaw = None
                            if (
                                current_time - self.magnetic_fallback_last_log_time
                                >= 2.0
                            ):
                                self.get_logger().warn(
                                    "[LOADING] 磁导航纠偏数据失效，停车等待磁条搜索恢复"
                                )
                                self.magnetic_fallback_last_log_time = current_time
                            self.set_motors_speed(0.0, 0.0)
                            self.loading_direct_motion_active = False
                            return
                    left_speed = base_speed - magnetic_correction
                    right_speed = -base_speed - magnetic_correction
                    if (self.imu_yaw_deg is not None
                            and self.magnetic_heading_target_yaw is not None):
                        heading_error = self.get_heading_error(self.magnetic_heading_target_yaw)
                        heading_correction = max(
                            -2.5, min(2.5, heading_error * 0.20)
                        )
                        left_speed -= heading_correction
                        right_speed -= heading_correction
                    self.set_motors_speed(left_speed, right_speed)
                    self.loading_direct_motion_active = True
                    return

                # ── 航向差速纠偏：后退时根据偏角修正左右轮差速 ──
                if self.imu_yaw_deg is not None:
                    heading_err = self.get_heading_error(self.loading_turn_target_deg)
                    if abs(heading_err) < NAV_DRIVE_DEADZONE:
                        correction = 0.0
                    else:
                        correction = heading_err * NAV_DRIVE_KP
                        correction = max(-NAV_DRIVE_MAX_CORR, min(NAV_DRIVE_MAX_CORR, correction))
                    # 后退：左正右负（left=+v=后退, right=-v=后退）
                    # heading_err>0(目标在右)→correction>0→左慢右快→右转(CW) ✓
                    left_speed = base_speed - correction
                    right_speed = -base_speed - correction
                else:
                    heading_err = 0.0
                    correction = 0.0
                    left_speed = base_speed
                    right_speed = -base_speed

                self.set_motors_speed(left_speed, right_speed)
                self.loading_direct_motion_active = True

                if not hasattr(self, 'last_direct_loading_log_time'):
                    self.last_direct_loading_log_time = 0.0
                if current_time - self.last_direct_loading_log_time >= 5.0:
                    self.get_logger().warn(
                        f"[LOADING] 激光错误进仓兜底中，已后退{elapsed_time:.1f}s/"
                        f"{self.loading_direct_timeout:.0f}s, "
                        f"航向{self.imu_yaw_deg:.1f}°, "
                        f"目标{self.loading_turn_target_deg:.1f}°, "
                        f"偏角{heading_err:+.1f}°, 纠偏{correction:+.2f}"
                    )
                    self.last_direct_loading_log_time = current_time
                return

            self.get_logger().error(
                f"[LOADING] 后退达到{self.loading_direct_timeout:.0f}s仍未检测到"
                f"末端横向磁条（至少{self.magnetic_loading_end_active_bits}点触发），"
                "停止并上报进仓失败"
            )
            self.set_motors_speed(0.0, 0.0)
            self.fail_loading_process(
                f"[LOADING] 超时未检测到末端横向磁条，mask=0x{self.magnetic_mask:02X}"
            )
            self.loading_direct_start_time = None
            self.loading_direct_elapsed = 0.0
            self.loading_direct_last_update_time = None
            self.loading_direct_motion_active = False
            self.last_direct_loading_log_time = 0.0
            # fail_loading_process 已锁存故障并保持 HOLD，不能清除故障再切 DISABLE。
            return

        self._handle_loading_step_inner()

    def _handle_loading_step_inner(self):
        """进仓分步处理（核心修复：目标一致+稳定判定+后退停修正+频率正常）"""
        if self.bin_process_paused:
            return
        # 进仓流程不再依赖 dock_sensors，直接进入 GPS/直线阶段。
        self._dock_sensor_blocked_logged_loading = False
        if self.loading_phase is None:
            # 归位后首次初始化进仓流程
            # GPS距离检查：距进仓目标点过远则拒绝
            gps_dist = self.haversine_distance(
                self.current_lon, self.current_lat,
                self.loading_gps[0], self.loading_gps[1])
            if self.current_lon == 0.0 and self.current_lat == 0.0:
                if not self._loading_gps_rejected_logged:
                    self._loading_gps_rejected_logged = True
                    self.get_logger().warn("[LOADING] GPS坐标无效(lon=0,lat=0)，拒绝进仓")
                return
            if gps_dist > LOADING_GPS_MAX_DIST:
                if not self._loading_gps_rejected_logged:
                    self._loading_gps_rejected_logged = True
                    self.get_logger().warn(
                        f"[LOADING] 当前位置({self.current_lon:.6f},{self.current_lat:.6f})"
                        f"距进仓点{gps_dist:.1f}m > {LOADING_GPS_MAX_DIST:.0f}m，拒绝进仓")
                return
            self._loading_gps_rejected_logged = False
            # 距离≤10m但>阈值，先导航到进仓点
            self.loading_timeout_error = False  # 清除上一次进仓超时故障
            dock_label = "跳过dock检测" if self.loading_skip_dock_check else "检测到dock归位"
            if gps_dist > NAV_ARRIVE_THRESHOLD:
                now = time.time()
                self.loading_phase = "LOADING_NAV_TO_GPS"
                self.loading_nav_start_time = now
                # 与RTK清扫结束一致：先到沿进仓航向的前置点，再从前置点倒车接近真实进仓点。
                # RTK返仓已停在前置点附近时直接跳过该段。
                self.loading_approach_point = self._build_loading_approach_point()
                approach_dist = None
                if self.loading_approach_point is not None:
                    approach_dist = self.haversine_distance(
                        self.current_lon, self.current_lat,
                        self.loading_approach_point[0], self.loading_approach_point[1])
                self._loading_approach_pending = (
                    approach_dist is not None
                    and approach_dist > LOADING_APPROACH_ARRIVE_THRESHOLD
                )
                target_lon, target_lat = self._loading_nav_target()
                target_dist = approach_dist if self._loading_approach_pending else gps_dist
                self._reset_loading_nav_align(now, target_dist)
                if self._loading_approach_pending:
                    self.get_logger().info(
                        f"[LOADING] {dock_label}，距进仓点{gps_dist:.2f}m，"
                        f"先导航到进仓前置点[{target_lon:.6f},{target_lat:.6f}]"
                        f"（前置{self.loading_approach_distance_m:.2f}m，距前置点{approach_dist:.2f}m）")
                else:
                    self.get_logger().info(
                        f"[LOADING] {dock_label}，距进仓点{gps_dist:.2f}m，"
                        f"先导航到目标点[{target_lon:.6f},{target_lat:.6f}]")
                self.get_logger().info(f"[LOADING] 当前阶段：{self.loading_phase}")
            else:
                self.get_logger().info(f"[LOADING] {dock_label}，初始化进仓流程")
                self.loading_phase = "LOADING_TURN"  # 第一阶段：调整角度
                self.loading_start_time = time.time()
                self.loading_turn_slow_started_at = None
                self.loading_turn_slow_reference_yaw = None
                self.loading_turn_speed_boosted = False
                self.get_logger().info(f"[LOADING] 初始化完成，当前阶段：{self.loading_phase}")

        # if self.loading_phase is None:
        #     self.get_logger().warn("[ROSNode] 进仓阶段未初始化，停止定时器")
        #     if self.loading_timer is not None:
        #         self.loading_timer.cancel()
        #         self.loading_timer = None
        #     self.is_in_bin_process = False
        #     self.bin_process_origin_mode = None
        #     self.bin_process_paused = False
        #     return
        # IMU数据校验
        # if self.imu_yaw_deg is None or (time.time() - self.last_imu_update_time) > self.imu_update_interval:
        #     self.get_logger().warn("[LOADING] IMU数据过期/无效，跳过本次处理")
        #     return

        try:
            current_time = time.time()
            # 新增：稳定达标计数器（类内变量，初始化在__init__里，下面会说）
            if not hasattr(self, 'yaw_stable_count'):
                self.yaw_stable_count = 0
            # 新增：后退阶段日志频率控制（1秒1次）
            if not hasattr(self, 'last_backward_log_time'):
                self.last_backward_log_time = 0.0
            # 前向对位阶段日志频率控制（3秒1次，减少刷屏）
            if not hasattr(self, '_last_loading_fwd_log_time'):
                self._last_loading_fwd_log_time = 0.0

            # ========== 阶段1：调整进仓角度（原地旋转，目标航向一致+稳定判定）==========
            if self.loading_phase == "LOADING_TURN":
                correction = self.get_speed_correction(self.loading_turn_target_deg)
                yaw_diff = self.get_heading_error(self.loading_turn_target_deg)
                yaw_diff_abs = abs(yaw_diff)
                slow_turn = yaw_diff_abs <= 10.0
                if slow_turn and self.imu_yaw_deg is not None:
                    if self.loading_turn_slow_started_at is None:
                        self.loading_turn_slow_started_at = current_time
                        self.loading_turn_slow_reference_yaw = self.imu_yaw_deg
                        self.loading_turn_speed_boosted = False
                    elif not self.loading_turn_speed_boosted:
                        yaw_change = abs(
                            self.get_heading_error(
                                self.loading_turn_slow_reference_yaw
                            )
                        )
                        if yaw_change >= self.loading_turn_min_yaw_change:
                            self.loading_turn_slow_started_at = current_time
                            self.loading_turn_slow_reference_yaw = self.imu_yaw_deg
                        elif (
                            current_time - self.loading_turn_slow_started_at
                            >= self.loading_turn_slow_timeout
                        ):
                            self.loading_turn_speed_boosted = True
                            self.get_logger().warn(
                                "[LOADING] 角度校准慢速原地转向超过5秒且航向变化不足，提升转速"
                            )
                else:
                    self.loading_turn_slow_started_at = None
                    self.loading_turn_slow_reference_yaw = None
                    self.loading_turn_speed_boosted = False
                adaptive_turn_speed = self.get_adaptive_turn_speed(yaw_diff_abs)
                turn_speed_scale = 1.0 if self.loading_turn_speed_boosted else 0.5
                turn_direction = 1.0 if yaw_diff <= 0 else -1.0
                turn_speed = turn_speed_scale * turn_direction * adaptive_turn_speed
                left_speed = turn_speed + correction
                right_speed = turn_speed + correction
                self.set_motors_speed(left_speed, right_speed)
                # 诊断日志：每1s打印一次IMU更新时间差，用于排查角度更新频率问题
                if not hasattr(self, '_last_turn_diag_time'):
                    self._last_turn_diag_time = 0.0
                if current_time - self._last_turn_diag_time >= 1.0:
                    imu_age = current_time - self.last_imu_update_time if self.last_imu_update_time > 0 else -1
                    motor_feedback = self.get_motor_feedback_snapshot()
                    actual_left = motor_feedback[0]["actual_velocity"]
                    actual_right = motor_feedback[1]["actual_velocity"]
                    self.get_logger().info(
                        f"[LOADING] yaw_diff={yaw_diff:.1f}°, imu={self.imu_yaw_deg:.1f}°, "
                        f"target={self.loading_turn_target_deg:.1f}°, "
                        f"turn={turn_speed:.2f}, corr={correction:.2f}, "
                        f"L={left_speed:.2f}, R={right_speed:.2f}, "
                        f"motor_L={actual_left:.1f}, motor_R={actual_right:.1f}, "
                        f"imu_age={imu_age:.2f}s")
                    self._last_turn_diag_time = current_time

                # 稳定判定：连续3次误差<阈值，才判定完成（避免IMU抖动）
                if abs(yaw_diff) < self.yaw_diff_min:
                    self.yaw_stable_count += 1
                    if self.yaw_stable_count >= 3:
                        self.get_logger().info("[LOADING] 角度调整稳定完成（连续3次达标）")
                        # 二次判距：检查GPS是否因原地旋转打滑漂移（天线已换算到车体中心）。
                        # 磁条接管在 handle_loading_step 开头已优先判定；走到这里说明
                        # 磁条还不可跟踪，才允许动用 GPS 再对准，且必须超过噪声量级。
                        gps_valid = not (self.current_lon == 0.0 and self.current_lat == 0.0)
                        if gps_valid:
                            gps_dist = self.haversine_distance(
                                self.current_lon, self.current_lat,
                                self.loading_gps[0], self.loading_gps[1])
                            if gps_dist > self._pos_recover_gps_drift_limit + 1e-6:
                                self._pos_recover_drift_count += 1
                                if (self._pos_recover_drift_count
                                        < self._pos_recover_drift_confirm):
                                    # 单帧超阈值不足以推翻磁导航，等下一个RTK样本确认；
                                    # 这一帧既不动车轮也不切阶段。
                                    self.set_motors_speed(0.0, 0.0)
                                    return
                                if self._pos_recover_retry_count >= self._pos_recover_max_retries:
                                    if gps_dist > self._pos_recover_abort_dist:
                                        # 严重偏移：放弃进仓，停车并上报进仓超时故障
                                        self.fail_loading_process(
                                            f"[LOADING] 位置恢复已重试{self._pos_recover_retry_count}次，"
                                            f"GPS偏移{gps_dist:.2f}m > {self._pos_recover_abort_dist}m，"
                                            f"放弃进仓，上报进仓超时故障")
                                        return
                                    self.get_logger().warn(
                                        f"[LOADING] 位置恢复已重试{self._pos_recover_retry_count}次，"
                                        f"放弃恢复(gps={gps_dist:.2f}m <= "
                                        f"{self._pos_recover_abort_dist}m)，直接后退进仓")
                                    self._pos_recover_retry_count = 0
                                    self._pos_recover_drift_count = 0
                                else:
                                    self._pos_recover_retry_count += 1
                                    self.get_logger().warn(
                                        f"[LOADING] 转向完成但GPS偏移{gps_dist:.2f}m > "
                                        f"{self._pos_recover_gps_drift_limit}m，"
                                        f"且磁条接管未就绪(mask=0x{self.magnetic_raw_mask:02X}, "
                                        f"count={self.magnetic_gps_exit_count}/"
                                        f"{self.magnetic_gps_exit_required})，"
                                        f"进入位置恢复(第{self._pos_recover_retry_count}次)")
                                    self.loading_phase = "LOADING_POS_RECOVER"
                                    self._pos_recover_sub_phase = "ALIGN_BEARING"
                                    self._pos_recover_start = current_time
                                    self._pos_recover_align_count = 0
                                    self._pos_recover_min_distance = None
                                    self._pos_recover_locked_heading = None
                                    self._pos_recover_drift_count = 0
                                    self.yaw_stable_count = 0
                                    self.set_motors_speed(0.0, 0.0)
                                    return
                            else:
                                self._pos_recover_drift_count = 0
                        self.magnetic_heading_target_yaw = self.loading_turn_target_deg
                        self.loading_phase = "LOADING_DIRECT_BACKWARD"
                        self.loading_direct_start_time = current_time
                        self._pos_recover_drift_count = 0
                        self.magnetic_search_phase = self._magnetic_search_phase_from_mask(
                            self.magnetic_raw_mask
                        )
                        self.magnetic_search_phase_start = current_time
                        self.magnetic_search_reference_yaw = self.imu_yaw_deg
                        self.magnetic_search_recover_target_yaw = None
                        self.get_logger().info("[LOADING] 角度调整完成，进入后退进仓阶段")
                        self.yaw_stable_count = 0
                        self.set_motors_speed(0.0, 0.0)
                        return
                else:
                    self.yaw_stable_count = 0

                # 超时处理
                if current_time - self.loading_start_time > self.loading_turn_time:
                    self.fail_loading_process(
                        f"[LOADING] 角度调整超时({self.loading_turn_time:.0f}s)，"
                        f"当前误差{abs(yaw_diff):.1f}°，停车并上报进仓故障")
                    return

            # ========== 阶段1.5：位置恢复（转向后GPS漂移修正，分离旋转/平移）==========
            elif self.loading_phase == "LOADING_POS_RECOVER":
                # 超时保护
                if current_time - self._pos_recover_start > self._pos_recover_timeout:
                    self.fail_loading_process(
                        f"[LOADING] 位置恢复超时({self._pos_recover_timeout:.0f}s)，"
                        f"停车并上报进仓故障")
                    return

                # GPS无效 → 暂停等待
                gps_valid = not (self.current_lon == 0.0 and self.current_lat == 0.0)
                if not gps_valid:
                    if current_time - self._last_turn_log_time >= 3.0:
                        self.get_logger().warn("[LOADING] 位置恢复：GPS无效，等待恢复")
                        self._last_turn_log_time = current_time
                    self.set_motors_speed(0.0, 0.0)
                    return

                # 计算当前位置到目标GPS的方位和距离
                gps_dist = self.haversine_distance(
                    self.current_lon, self.current_lat,
                    self.loading_gps[0], self.loading_gps[1])
                base_speed = self.motor_ctrl.BASE_SPEED

                # 到达目标点 → 回到角度调整阶段
                if gps_dist <= self._pos_recover_gps_drift_done:
                    self.get_logger().info(
                        f"[LOADING] 位置恢复完成(gps={gps_dist:.2f}m <= "
                        f"{self._pos_recover_gps_drift_done}m)，重新进入角度调整")
                    self.loading_phase = "LOADING_TURN"
                    self.loading_start_time = current_time
                    self.loading_turn_slow_started_at = None
                    self.loading_turn_slow_reference_yaw = None
                    self.loading_turn_speed_boosted = False
                    self._pos_recover_locked_heading = None
                    self._pos_recover_drift_count = 0
                    self.yaw_stable_count = 0
                    self.set_motors_speed(0.0, 0.0)
                    return

                # 目标航向一次锁定：3~5cm 基线上的方位完全由 RTK 噪声决定，
                # 每个周期重算会让车头去追一个乱跳的目标，越转越偏。
                if self._pos_recover_locked_heading is None:
                    self._lock_pos_recover_heading(gps_dist)

                # ── 子阶段：ALIGN_BEARING（原地旋转对齐锁定航向）──
                if self._pos_recover_sub_phase == "ALIGN_BEARING":
                    align_error = self.get_heading_error(
                        self._pos_recover_locked_heading)

                    abs_align = abs(align_error)
                    if abs_align < self.yaw_diff_min:
                        self._pos_recover_align_count += 1
                        if self._pos_recover_align_count >= 3:
                            self.get_logger().info(
                                f"[LOADING] 位置恢复：方位对齐完成(差{abs_align:.1f}°)，"
                                f"开始{'后退' if self._pos_recover_use_backward else '前进'}直线移动")
                            self._pos_recover_sub_phase = "MOVE_TO_TARGET"
                            self._pos_recover_align_count = 0
                            self._pos_recover_min_distance = gps_dist
                            self.set_motors_speed(0.0, 0.0)
                            return
                    else:
                        self._pos_recover_align_count = 0
                        # 原地旋转（纯旋转，不走）：差速双轮同向
                        turn_speed = 0.5 * self.get_adaptive_turn_speed(abs_align)
                        if align_error <= 0:
                            left_speed = turn_speed
                            right_speed = turn_speed
                        else:
                            left_speed = -turn_speed
                            right_speed = -turn_speed
                        self.set_motors_speed(left_speed, right_speed)

                        if current_time - self._last_turn_log_time >= 2.0:
                            self.get_logger().info(
                                f"[LOADING] 位置恢复：对齐锁定航向中 - "
                                f"目标{self._pos_recover_locked_heading:.1f}°，"
                                f"航向差{align_error:.1f}°，"
                                f"准备{'后退' if self._pos_recover_use_backward else '前进'}")
                            self._last_turn_log_time = current_time

                # ── 子阶段：MOVE_TO_TARGET（直线移动到目标点，不转向）──
                elif self._pos_recover_sub_phase == "MOVE_TO_TARGET":
                    minimum = self._pos_recover_min_distance
                    if minimum is None or gps_dist < minimum:
                        self._pos_recover_min_distance = gps_dist
                    elif gps_dist > minimum + 0.10:
                        self.fail_loading_process(
                            f"[LOADING] 位置恢复持续背离目标："
                            f"最近{minimum:.2f}m，当前{gps_dist:.2f}m，停车并上报进仓故障"
                        )
                        return
                    move_speed = base_speed / 2.0
                    if self._pos_recover_use_backward:
                        # 后退：左正右负
                        left_speed = move_speed
                        right_speed = -move_speed
                    else:
                        # 前进：左负右正
                        left_speed = -move_speed
                        right_speed = move_speed
                    self.set_motors_speed(left_speed, right_speed)

                    if current_time - self._last_turn_log_time >= 2.0:
                        self.get_logger().info(
                            f"[LOADING] 位置恢复：直线移动中 - "
                            f"距目标{gps_dist:.2f}m，"
                            f"{'后退' if self._pos_recover_use_backward else '前进'}中")
                        self._last_turn_log_time = current_time

            # ========== 阶段3：进仓完成 ==========
            elif self.loading_phase == "COMPLETE":
                self.finish_loading_process()
                return
        except Exception as e:
            self.get_logger().error(f"[LOADING] 执行异常：{str(e)}")
            self.is_in_bin_process = False
            self.yaw_stable_count = 0

    def finish_loading_process(self):
        self.get_logger().info("[LOADING] 进仓流程完成，电机停止")
        self.set_motors_speed(0.0, 0.0)
        if self.loading_timer is not None:
            self.loading_timer.cancel()
            self.loading_timer = None
        self.nav_status = "IDLE"
        self.is_in_bin_process = False
        self.yaw_stable_count = 0
        self.last_backward_log_time = 0.0
        self.last_direct_loading_log_time = 0.0
        self._last_loading_fwd_log_time = 0.0
        self.loading_direct_start_time = None
        self.loading_countdown_started = False
        self.magnetic_loading_zero_count = 0
        self.magnetic_loading_end_count = 0
        self.magnetic_loading_complete_pending = False
        self.complete_state = True
        self.switch_state('z')  # DISABLE状态，确保电机停止
        self._request_charge_if_docked("LOADING完成")

    def set_motors_speed(self, left_speed: float, right_speed: float) -> None:
        """设置左右轮速度；输入和发布的轮速单位均为输出轴 r/min。"""
        # 上层所有轮速都以输出轴 r/min 表示，最终下发前统一限制在
        # 0.40 m/s 对应的物理轮速范围内，避免任一控制路径绕过限幅。
        left_speed = max(-WHEEL_HARD_LIMIT_RPM, min(WHEEL_HARD_LIMIT_RPM, float(left_speed)))
        right_speed = max(-WHEEL_HARD_LIMIT_RPM, min(WHEEL_HARD_LIMIT_RPM, float(right_speed)))
        brush = getattr(self, "_kinco_brush", None)
        if brush is not None and brush.wheel_motion_blocked:
            left_speed = right_speed = 0.0

        # 进出仓定时器会持续写轮速，必须在最终下发处拦截被禁止的方向，
        # 防止IO回调停车后又被下一帧恢复。安全退出方向仍可通行。
        # 自动清扫继续由rtk_nav独占保护，避免叠加两套边界策略。
        if ((self.is_in_bin_process or self.current_control_mode != "AUTO_CLEANING")
                and self._wheel_command_blocked_by_sensors(left_speed, right_speed)):
            left_speed = 0.0
            right_speed = 0.0

        # 保存当前速度值
        self.current_left_speed = left_speed
        self.current_right_speed = right_speed

        # 左电机（ID=1）
        self.motor_ctrl.motor_set_speed(self.motor_ctrl.motors[0]["id"], left_speed)
        # 右电机（ID=2）
        self.motor_ctrl.motor_set_speed(self.motor_ctrl.motors[1]["id"], right_speed)

        # 构造并发布速度消息
        wheel_speed_msg = Vector3()
        wheel_speed_msg.x = float(left_speed)    # 左轮输出轴速度（r/min）。
        wheel_speed_msg.y = float(right_speed)   # 右轮输出轴速度（r/min）。
        wheel_speed_msg.z = float(self.brush_speed)  # 滚刷输出轴速度（r/min）。
        self.speed_pub.publish(wheel_speed_msg)

    def publish_rc_channels(self) -> None:
        remote_state = self.sbus_remote.get_remote_state()
        raw_channels = remote_state.get("channel_raw", [])
        norm_channels = remote_state.get("channel_normalized", [])
        msg = Float32MultiArray()
        msg.data = [1.0 if remote_state.get("is_connected", False) else 0.0]
        msg.data.extend([float(v) for v in raw_channels[:16]])
        msg.data.extend([float(v) for v in norm_channels[:16]])
        self.rc_channels_pub.publish(msg)

    def set_brush_speed(self, brush_speed: float, *, enable_test=False) -> None:
        """按配置向一个或两个滚刷下发同一输入速度。

        ``same``模式下3、4号使用相同速度；``opposite``模式下4号速度取反。
        单滚刷模式只发送3号，保留原有单值调用接口。
        """
        try:
            brush_speed = float(brush_speed)
        except (TypeError, ValueError):
            self.get_logger().warn(f"[ROSNode] 滚刷速度无效：{brush_speed!r}")
            return

        if not self.brush_motor_ids:
            self.brush_speed = 0.0
            return

        if enable_test and not self._enable_brush_test_can_run():
            return

        if self.brush_use_kinco:
            brush_speed = limit_kinco_brush_speed(
                brush_speed, self.kinco_brush_speed_rpm
            )
            if self._kinco_brush is not None:
                if enable_test and brush_speed:
                    self._kinco_brush.request(
                        BrushAction.RUN, brush_speed, source="enable_test",
                        valid_for=ENABLE_BRUSH_TEST_MAX_AGE,
                    )
                    return
                auto_mode = self.current_control_mode == "AUTO_CLEANING"
                manual_lifetime = self.web_rc_timeout - (
                    time.time() - self.web_rc_last_update
                )
                if brush_speed and not auto_mode and manual_lifetime > 0:
                    self._kinco_brush.request(
                        BrushAction.RUN, brush_speed, source="manual",
                        valid_for=manual_lifetime,
                    )
                elif auto_mode and self._rtk_auto_pause:
                    remaining = (self._rtk_motion_deadline or 0.0) - time.monotonic()
                    if remaining > 0:
                        self._kinco_brush.request(BrushAction.HOLD_ZERO, valid_for=remaining)
                    else:
                        self._kinco_brush.request(BrushAction.DISABLE)
                else:
                    self._kinco_brush.request(BrushAction.DISABLE)
            return

        brush_results = []
        for motor_id in self.brush_motor_ids:
            motor_speed = brush_speed
            if motor_id == 4 and self.aimotor_brush_direction_mode == "opposite":
                motor_speed = -brush_speed
            brush_results.append(
                self.motor_ctrl.motor_set_speed(motor_id, motor_speed)
            )

        if all(brush_results):
            self.brush_speed = brush_speed
        else:
            self.get_logger().warn(
                f"[ROSNode] 滚刷速度下发失败：{brush_speed}，"
                f"模式={self.aimotor_brush_direction_mode}，电机={self.brush_motor_ids}"
            )

    # -------------------------- 异步调用方式（推荐，非阻塞） --------------------------
    def start_charge_async(self):
        """异步调用开始充电服务"""
        req = ChargeControl.Request()

        # 发送异步请求并设置回调
        future = self.cli_start_charge.call_async(req)
        future.add_done_callback(self._start_charge_callback)
        return future

    def _start_charge_callback(self, future):
        """异步启动充电的回调函数"""
        self._charge_start_pending = False
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f"异步启动充电成功: {resp.message}")
                self.charge_resume_count += 1
                self.is_charging = True  # 更新充电状态
                self.is_charge_paused = False  # 充电成功启动，清除暂停标志
                self.last_charging_fault = 0  # 重置故障码状态，避免假充判断错误
            else:
                self.get_logger().error(f"异步启动充电失败: {resp.message}")
                self.is_charging = False  # 确保状态一致
        except Exception as e:
            self.get_logger().error(f"异步启动充电异常: {str(e)}")
            self.is_charging = False

    def stop_charge_async(self):
        """异步调用停止充电服务"""
        req = ChargeControl.Request()
        future = self.cli_stop_charge.call_async(req)
        future.add_done_callback(self._stop_charge_callback)
        return future

    def _stop_charge_callback(self, future):
        """异步停止充电的回调函数"""
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f"异步停止充电成功: {resp.message}")
                self.is_charging = False  # 更新充电状态
            else:
                self.get_logger().error(f"异步停止充电失败: {resp.message}")
                self.is_charging = True  # 更新充电状态

        except Exception as e:
            self.get_logger().error(f"异步停止充电异常: {str(e)}")
            self.is_charging = True  # 更新充电状态

# -------------------------- 主函数入口 --------------------------
def main(args=None):
    rclpy.init(args=args)

    # 创建电机控制节点
    motor_node = MotorControlNode()
    fatal = False
    try:
        rclpy.spin(motor_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        motor_node.get_logger().info("[ROSNode] 收到中断信号，即将退出")
    except Exception as e:
        if isinstance(e, (_rclpy.RCLError, _rclpy.InvalidHandle)) and not rclpy.ok():
            motor_node.get_logger().info(
                "[ROSNode] ROS上下文已关闭，按正常退出执行零速保持使能"
            )
        else:
            motor_node.get_logger().fatal(
                f"[ROSNode] 节点运行致命错误：{str(e)}\n{traceback.format_exc()}"
            )
            fatal = True
    finally:
        if motor_node:
            motor_node.get_logger().info(
                "[ROSNode] 清理电机连接，按退出原因执行停车策略"
            )
            if getattr(motor_node, "_kinco_brush", None) is not None:
                motor_node.current_status = "DISABLE"
                for motor_id in motor_node.motor_ctrl.drive_motor_ids:
                    motor_node.motor_ctrl.motor_set_speed(motor_id, 0.0)
                motor_node._kinco_brush.close(urgent=fatal)
            if fatal:
                motor_node.motor_ctrl.stop_all_motors()
            motor_node.motor_ctrl.destroy_node()
            if rclpy.ok():
                motor_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[ROSNode] 电机控制节点退出完成")

if __name__ == "__main__":
    main()














