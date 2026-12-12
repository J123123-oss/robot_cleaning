#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import math
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
from typing import Optional, List, Dict, Tuple, Generator
from bisect import bisect_right
from collections import deque
import json
import time
from std_srvs.srv import Trigger
import rclpy
import re
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from geometry_msgs.msg import TwistStamped, Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import (
    String,
    UInt8,
    Float32,
    Float32MultiArray,
    Float64MultiArray,
    Int16,
    Bool,
)  # 用于发布控制模式和导航状态
from custom_msgs.msg import RtkMotionCommand, WTRTK
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult, ParameterType
from rtk_nav.imu_odom_fallback import (
    calculate_heading_hold_wheel_speeds,
    fallback_budget_exhausted,
    integrate_local_enu_delta,
    normalize_heading_error,
    position_residual_m,
)
from rtk_nav.geofence_geometry import (
    build_polyline_corridor,
    load_geofence_payload,
    nearest_recovery_target,
    point_allowed_by_payload,
    point_allowed_with_clearance,
    point_to_polyline_distance,
    segment_allowed_by_payload,
    segment_allowed_with_clearance,
    segment_coverage_entry,
    segment_recovery_candidates,
    utm_to_latlon,
    validate_convex_polygon,
)
from rtk_nav.geofence_planner_worker import evaluate_post_calib_recovery
from rtk_nav.generate_common_entry_area import ensure_generated
from rtk_nav.progress_store import load_progress, save_progress
from rtk_nav.navigation_position_safety import ArrivalConfirmation, PositionJumpGuard

ERROR_GEOFENCE_OUTSIDE = 1024

# -------------------------- 全局配置与枚举 --------------------------
# 新增：信号漂移过滤配置
GPS_SMOOTH_WINDOW = 5  # GPS经纬度滑动平均窗口大小（帧）

# 速度单位约定：所有下发给 motor_control 的轮/滚刷速度均为减速器输出轴
# r/min；Stanley 的几何计算在内部将轮速转换为 m/s。
WHEEL_RADIUS = 0.05  # 驱动轮有效半径（m）。
CRUISE_LINEAR_SPEED_MPS = 0.35  # 自动导航巡航线速度（m/s）。
# 单轮硬上限高于巡航速度，给差速纠偏中需要加速的一侧留出余量。
MAX_LINEAR_SPEED_MPS = 0.40  # 单轮允许的最大线速度（m/s）。
WHEEL_RPM_TO_MPS = 2.0 * math.pi * WHEEL_RADIUS / 60.0  # 轮子输出轴 r/min -> m/s。
CRUISE_WHEEL_SPEED_RPM = CRUISE_LINEAR_SPEED_MPS / WHEEL_RPM_TO_MPS  # 巡航轮速（r/min）。
MAX_WHEEL_SPEED_RPM = MAX_LINEAR_SPEED_MPS / WHEEL_RPM_TO_MPS  # 最大轮子输出轴转速（r/min）。

# 滚刷输出轴速度，单位 r/min；协议切换后由节点参数选择。
AIMOTOR_BRUSH_SPEED_RPM = 70.0
KINCO_BRUSH_SPEED_RPM = 100.0

# RTK导航配置
RTK_WAYPOINT_TOLERANCE = 0.10 # 多点导航距离阈值
# 桥架端点反复航向异常时，0.10m 阈值可能因原地转向反复越过围栏而永远无法确认；
# 仅在同一航点已连续 2 次航向异常重校准后放宽到 0.20m，由后续航段继续修正；
# 正常桥架航点仍按 0.10m 停准，避免急转角点提前停车后转向滑移越界。
BRIDGE_CLOSE_ARRIVAL_TOLERANCE = 0.20
RTK_HEADING_TOLERANCE = 1.0  # 多点导航角度阈值 0.2
# 校准总超时时的二次判定：残余误差不超过该值则放行，交给后续 Stanley 航段修正。
CALIB_TIMEOUT_ACCEPT_TOLERANCE = 2.0
LINEAR_SPEED_BASE = CRUISE_WHEEL_SPEED_RPM
# TURN_SPEED = 1.0 *2     # origin 0.1
INITIAL_MOVE_TOLERANCE = 0.1 #起始点距离阈值
RTK_CALIBRATION_TIMEOUT = 5.0
RTK_DATA_TIMEOUT = 10.0
# 长时间收不到有效 RTK 数据时自动调用 /wtrtk/restart 让模块重新配置输出布局。
# 现场 2026-12-10 14:51：模块改发非标准 GGA（缺纬度半球、多两个字段），驱动
# 只能丢帧，/wtrtk_data 停发 282s，重启服务也救不回来，必须重配模块。
WTRTK_DATA_RESTART_MAX_ATTEMPTS = 3      # 本次断流最多自动重启次数
WTRTK_DATA_RESTART_COOLDOWN_SEC = 90.0   # 两次自动重启的最小间隔（秒）
# RTK 瞬断恢复需要连续新鲜且双 Fixed 的稳定时间，避免单帧恢复后立即再次超时。
RTK_RECOVERY_STABLE_SEC = 0.5
RTK_RECOVERY_MIN_SAMPLES = 5
CALIBRATION_QUALITY_RECOVERY_SEC = 1.0
RTK_ZERO_ANGLE_TIMEOUT = RTK_DATA_TIMEOUT  # angle_x/angle_y持续为0时视为RTK数据异常
RTK_TIMEOUT_LOG_INTERVAL = 2.0
IMU_CALIBRATION_TIMEOUT = 3.0
HEADING_CALIBRATION_TIMEOUT = 40.0
HEADING_ABNORMAL_TIMEOUT = 15.0  # 航向角异常全局超时（秒），超时后暂停导航
HEADING_RECOVERY_CHECK_INTERVAL = 3.0  # 航向异常超时后恢复检查间隔（秒）
CALIB_STUCK_MAX_RETRIES = 3  # 校准卡滞最大重试次数，超此次数后才永久暂停
CALIB_RETRY_DELAY_SEC = 2.0  # 每次校准重试前的停车等待时间（秒）
CALIB_RETRY_TOTAL_TIMEOUT = 90.0  # 校准自动重试的总时限（秒）
CALIB_RETRY_BACKUP_SPEED = 6.684508  # 航向校准卡滞重试的后退速度（r/min）。
CALIB_RETRY_BACKUP_DURATION = 1.5  # 校准卡滞重试的后退脱困时长（秒）
# 最终航向校准会原地转向，打滑或转向中心与定位参考点不重合时会产生位移；
# 该偏差可信时先自动回对准原航点，不直接按人工介入停车。
#
# 该常量同时是两个门限：`_can_continue_after_calibration()` 用它决定
# "能否跳过最终回位"，校准收尾也用它判定"位置回位后仍超差 → 报 128 停车"。
# 收紧到 0.25/0.30 会把 2026-12-10 现场 49 次放行里的 11/9 次（22%/18%）
# 变成"先回位、再判失败停车"，而平移回位只沿航向纠偏、横向分量本来就
# "留待后续航段处理"，收紧换不来横向精度（12 月记录：正是为了避免斜坡上
# 无限重转，才把放行交给 POST_CALIB_RELEASE_LATERAL_M 横向门限）。
# 需要减少"把残留带进下一段"时，请调回线触发/交接判据，不要动这里。
CALIB_POSITION_DRIFT_TOLERANCE = 1.0  # 校准后允许的航点位置偏差（米），兼顾斜坡转向下滑
CALIB_REALIGN_MAX_RETRIES = 2  # 校准后位置超差的自动回对准次数上限
CALIB_SLIP_PREBIAS_MAX = 0.8
# 现场为约 10° 斜坡，angle_x/angle_y 动态噪声大；按 45° 一段转向，
# 段间停车并纯平移回校准起点，尽量让 90° 掉头只在中间停一次。
CALIB_SEGMENT_TURN_DEG = 45.0  # 固定分段角度（度）
CALIB_POSITION_CORRECTION_TRIGGER_M = 0.12  # 段间位移超过此值才平移回位（米）
CALIB_POSITION_CORRECTION_TOLERANCE_M = 0.05  # 平移回位的到位容差（米）
CALIB_POSITION_CORRECTION_SPEED = 6.684508  # 平移回位轮速（r/min）。
# 电子围栏自动回边转向速度，与打滑调位保持一致。
GEOFENCE_RECOVERY_TURN_SPEED = CALIB_POSITION_CORRECTION_SPEED
CALIB_POSITION_CORRECTION_TIMEOUT = 6.0  # 单次平移回位超时（秒）
CALIB_POSITION_CORRECTION_MAX_ATTEMPTS = 2  # 单段最多平移回位次数
CALIB_SEGMENT_EXTRA_TIMEOUT = 8.0  # 分段转向每增加一段的额外超时（秒）
RESUME_MIN_PATH_BASELINE = 0.5  # 恢复时无路径起点且距目标小于此值（米），不得用方位角
# 异常退出后重启时，活动标记在该时间窗内才允许自动恢复路线/航点。
STARTUP_RESTORE_MAX_AGE_SEC = 600.0
# 文件 mtime 可能有轻微未来偏差，允许小负年龄；更大负值仍按时钟跳变处理。
STARTUP_RESTORE_CLOCK_TOLERANCE_SEC = 5.0
# 运行中刷新活动标记 mtime 的周期（秒）；内容只在进度变化时重写。
ACTIVE_MARKER_REFRESH_SEC = 2.0

TURN_SPEED_FAST = 10.026761  # 航向误差较大时的转向基准速度（r/min）。
TURN_SPEED_MID = 6.684508  # 航向误差中等时的转向基准速度（r/min）。
TURN_SPEED_SLOW = 2.673803  # 航向误差较小时的转向基准速度（r/min）。
MAX_CORRECTION = 13.369015  # 航向闭环附加纠偏量上限（r/min）。
ROOF_RIDGE_TURN_WINDOW = 3.0
ROOF_RIDGE_TURN_PROGRESS_DEG = 2.0
ROOF_RIDGE_STOP_SETTLE = 0.3
# 普通航向校准的小误差最低轮速，避免中速下限导致目标附近反复过冲。
CALIB_TURN_MIN_SPEED = 3.342254
# 脱困转向使用快速转向轮速，避免 3 秒窗口内没有进展。
ROOF_RIDGE_ESCAPE_TURN_SPEED = TURN_SPEED_FAST
ROOF_RIDGE_STRAIGHT_DURATION = 1.5
ROOF_RIDGE_STRAIGHT_WORSEN_DEG = 2.0
ROOF_RIDGE_STRAIGHT_RECOVER_DEG = 15.0
ROOF_RIDGE_MAX_ATTEMPTS_PER_DIRECTION = 5
ROOF_RIDGE_SIDE_THRESHOLD_DEG = 5.0
# 直行脱困按正常巡航行驶速度执行，避免坡面/屋脊上低速空转没有进展。
ROOF_RIDGE_STRAIGHT_SPEED = LINEAR_SPEED_BASE
ROOF_RIDGE_TOTAL_TIMEOUT = 35.0
ROOF_RIDGE_MIN_DISPLACEMENT_M = 0.10
# 轮速推算的角速度只能延长一次观察，车轮空转时车体可能完全静止。
ROOF_RIDGE_FEEDBACK_TURNING_RAD_S = 0.08
# RTK直线运行纠偏上限，单位为轮子输出轴 r/min。
STRAIGHT_PID_SCALE = 2.0  # 2.0
RTK_MAX_CORRECTION_SPEED = CRUISE_WHEEL_SPEED_RPM * 0.15  # RTK纠偏上限为巡航轮速的15%，不随硬上限放大。
# 最终输出限幅不能超过 0.40 m/s 对应的轮子输出轴转速。
RTK_OUTPUT_SPEED_LIMIT = MAX_WHEEL_SPEED_RPM  # 左右轮最终输出上限（r/min）。

#近距离减速/REVERSE阈值
LOW_DISTANCE = 1.5
BACKUP_DURATION = 2.0  # 后退纠正持续时间（秒）
BACKUP_SPEED_SCALE = 0.3  # 后退速度缩放系数（相对于基础速度）
BRIDGE_AREA_PREFIX = "bridge"
BRIDGE_REVERSE_TURN_THRESHOLD_DEG = 90.0
# 桥架端部距目标小于该距离时，固定使用航点/桥架方向，避免航段方向与目标方位反复切换。
BRIDGE_WAYPOINT_HOLD_DISTANCE = 1.0
BRIDGE_STRAIGHT_APPROACH_DISTANCE = 0.8
BRIDGE_STRAIGHT_HEADING_TOLERANCE_DEG = 5.0
BRIDGE_STRAIGHT_MAX_LATERAL_ERROR_M = 0.16
# 桥架回边后航向差超过该值时改用分段航向校准（每段 CALIB_SEGMENT_TURN_DEG），
# 不再在窄桥内拒绝大角度转向或直接停车。
BRIDGE_RECOVERY_MAX_HEADING_ERROR_DEG = 45.0
# 桥架回边后航向差过大时，先只转半程（≤该角度），再沿廊直行
# BRIDGE_RECOVERY_STRAIGHT_M 米，最后才补剩余航向校准。窄廊（±0.3m）里一次
# 掉头 89° 会侧移 0.19~0.20m，把回边挣来的 0.21m 余量抵消并把车推出围栏
# （2026-12-10 15:38 现场，010 bridge-16-2-130-131-end 三轮耗尽转 HOLD）。
BRIDGE_RECOVERY_STRAIGHT_FIRST_TURN_DEG = 45.0
BRIDGE_RECOVERY_STRAIGHT_M = 0.40
BRIDGE_RECOVERY_STRAIGHT_TIMEOUT_SEC = 8.0
INITIAL_REVERSE_MAX_DISTANCE = 10.0
DISTANCE_INCREASE_THRESHOLD = 0.05  # 距离增大触发阈值（米）
DISTANCE_INCREASE_COUNT = 3  # 连续增大次数阈值
ANGLE_ABNORMAL_COUNT = 5  # 连续角度异常次数阈值（触发重新进入角度校准）
HEADING_ABNORMAL_THRESHOLD = 15.0  # 航向异常阈值（度），连续超限后重新校准
SLOPE_RECOVERY_LATERAL_OFFSET = 0.15  # 首次航向异常且横向偏移超过此值（米），按目标方位恢复
# 航点途中打滑专项恢复：连续航向异常且横向偏差明显时，先分段转向并沿
# 航向回位，再由校准后横向回线执行 0.15m 放行门限。
WAYPOINT_SLIP_RECOVERY_LATERAL_TRIGGER_M = 0.15
WAYPOINT_SLIP_RECOVERY_MIN_MOTION_M = 0.10
WAYPOINT_SLIP_RECOVERY_MAX_RETRIES = 3
WAYPOINT_SLIP_RECOVERY_TIMEOUT_SEC = 90.0
WAYPOINT_SLIP_RECOVERY_MAX_FEEDBACK_GAP_FRAMES = 5
# 专项校准只检查原地转向和短距离回位包络，不要求整条接近路径都在围栏内。
WAYPOINT_SLIP_RECOVERY_ENVELOPE_M = 0.5
WAYPOINT_SLIP_RECOVERY_MOTION_WINDOW_SEC = 1.0
# 有速度指令但轮速反馈持续为零，判定失去牵引并停车。
TRACTION_LOSS_CMD_MIN_RPM = 10.0
TRACTION_LOSS_LINEAR_MPS = 0.02
TRACTION_LOSS_ANGULAR_RAD_S = 0.03
TRACTION_LOSS_CONFIRM_SEC = 1.0
TRACTION_LOSS_PAUSE_REASON = "traction_lost"
# 航点最终校准后先按 bearing-only 朝目标点行驶，避免起步滑移立即触发航向重校准。
POST_CALIB_BEARING_HOLD_DISTANCE = 3.0  # bearing-only 保持距离上限（米）
POST_CALIB_BEARING_HOLD_TIMEOUT = 4.0  # bearing-only 保持超时（秒）
# 校准后分层处理横向滑移：小滑移交给 Stanley，中大滑移进入安全回线。
POST_CALIB_SMALL_SLIP_MAX_M = 0.35
POST_CALIB_LARGE_SLIP_MIN_M = 0.60
# 回线只在横向误差超过放行硬门限时启动；0.15m以内允许正常Stanley，
# 避免0.10~0.15m区间反复启动回线却达不到0.06m退出阈值的启停循环。
# 校准后回线默认触发阈值。区域配置可针对窄廊或坡面显式提高该值。
POST_CALIB_LATERAL_RECOVERY_TRIGGER_M = 0.5
POST_CALIB_LATERAL_RECOVERY_EXIT_M = 0.12
POST_CALIB_LATERAL_RECOVERY_DISTANCE = 2.0
# 现场航点71：差速纠偏上限下仅转出约16°车头就用掉约4s，回线超时需留出转向后的直行时间。
POST_CALIB_LATERAL_RECOVERY_TIMEOUT = 9.0
# 异步围栏规划单独计时；pending期间不计入6s运动超时。
POST_CALIB_LATERAL_RECOVERY_PLAN_TIMEOUT = 10.0
# 规划还在途时复用上一拍已通过围栏校验的方位。起点按 0.30m 分桶，
# 并保留仍在运行的规划任务，避免每前进约 0.1m 就取消并重新 pending，
# 导致回线在 9s 预算内只走约 1m（2026-12-10 16:35 现场 wp27）。
# 复用窗口按 clearance(0.15m) 定：0.5s 内位移不足 0.2m，仍在余量之内。
POST_CALIB_PLAN_START_BUCKET_M = 0.30
POST_CALIB_PLAN_REUSE_MAX_AGE_SEC = 0.5
POST_CALIB_LATERAL_RECOVERY_LOOKAHEAD_M = 1.5
POST_CALIB_LATERAL_RECOVERY_INITIAL_DISTANCE_M = 0.5
POST_CALIB_LATERAL_RECOVERY_INITIAL_LOOKAHEAD_M = 1.0
POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG = 20.0
# 校准后放行硬门限：横向误差未回到该值以内时，不得按普通 Stanley 大差速纠偏。
POST_CALIB_RELEASE_LATERAL_M = 0.5
# 交接判据的第二条通道：6~9s 预算内够不到放行门限、但已明显改善的滑移，
# 允许交给 Stanley，避免大滑移被"必须降到 0.50"憋成 HOLD + 128。
POST_CALIB_HANDOFF_MAX_LATERAL_M = 0.60
POST_CALIB_HANDOFF_MIN_IMPROVE_M = 0.05
# 交接放行后同一航段内允许再次触发回线所需的额外恶化量（米）。
# release 高于区域触发阈值时必须靠该滞回断开"交接→再触发"循环。
POST_CALIB_RECOVERY_RETRIGGER_MARGIN_M = 0.05
# 首次触发必须由连续的新鲜可信定位样本确认，过滤转向后的单帧 RTK 抖动。
POST_CALIB_RECOVERY_TRIGGER_CONFIRM_SAMPLES = 2
# 近点结束起步保护时允许直接交给 Stanley/航点校准的横向容差；
# 0.15~0.20m 属于定位抖动范围，直接判失败会造成反复停顿。
POST_CALIB_NEAR_POINT_LATERAL_TOLERANCE_M = 0.55
# 回线成功必须由连续多个新可信定位样本确认，避免单帧跳变误判收敛。
POST_CALIB_LATERAL_RECOVERY_MIN_SAMPLES = 3
# 边缘转向 reverse 滚刷助力：转向结束后继续覆盖换边短距离，
# 直到到达下一航点、超距或超时后恢复滚刷正常方向。
EDGE_TURN_BRUSH_REVERSE_EXTEND_M = 1.5
EDGE_TURN_BRUSH_REVERSE_EXTEND_TIMEOUT = 10.0
# 回线期间横向误差比初始值继续恶化超过该值，立即判定失败并暂停。
POST_CALIB_LATERAL_RECOVERY_WORSEN_M = 0.15
# 回线阶段降低基础轮速并限制参与 Stanley 的航向误差，避免坡面画弧越界。
POST_CALIB_LATERAL_RECOVERY_SPEED_SCALE = 0.9
POST_CALIB_LATERAL_RECOVERY_MAX_CONTROL_HEADING_DEG = 10.0
POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON = "post_calib_lateral_recovery_failed"
# 回线指令非零但反馈长期无运动时立即失败，避免原地空转耗尽超时。
POST_CALIB_LATERAL_RECOVERY_COMMAND_MIN_RPM = 3.0
POST_CALIB_LATERAL_RECOVERY_STALL_SEC = 1.0
# 回线起步宽限：暂停-恢复、异步规划返回和底盘起步都在这段时间内完成，
# 此窗口内的零速反馈不能作为“无运动”证据。
POST_CALIB_LATERAL_RECOVERY_START_GRACE_SEC = 3.0
POST_CALIB_LATERAL_RECOVERY_FEEDBACK_MAX_AGE_SEC = 0.35
# 反馈接收短时断流时停车重采样，最多等待 10 秒，不消耗回线重试次数。
POST_CALIB_LATERAL_RECOVERY_FEEDBACK_WAIT_SEC = 10.0
POST_CALIB_RECOVERY_FEEDBACK_WAIT_REASON = "post_calib_recovery_feedback_stale"
POST_CALIB_LATERAL_RECOVERY_MIN_MOVEMENT_M = 0.10
# 首次回线失败保持AUTO/PAUSE并在内部重试一次，只有重试耗尽才切HOLD进入终态。
POST_CALIB_RECOVERY_INTERNAL_RETRY_DELAY_SEC = 1.0
POST_CALIB_RECOVERY_PHASE_IDLE = "IDLE"
POST_CALIB_RECOVERY_PHASE_RUNNING = "RUNNING"
POST_CALIB_RECOVERY_PHASE_PAUSE_RETRY = "PAUSE_RETRY"
POST_CALIB_RECOVERY_PHASE_RETRYING = "RETRYING"
POST_CALIB_RECOVERY_PHASE_SUCCESS = "SUCCESS"
POST_CALIB_RECOVERY_PHASE_TERMINAL = "TERMINAL"
# 前向回线被围栏阻断时，允许先短距离回到上一航点（线段起点/转向垫中心）
# 再重新规划；使用解析覆盖和端点余量检查，不进入重量路径规划。
POST_CALIB_ANCHOR_RETURN_MAX_DISTANCE_M = 1.0
POST_CALIB_ANCHOR_RETURN_MIN_DISTANCE_M = 0.15
POST_CALIB_ANCHOR_RETURN_ARRIVE_M = 0.20
POST_CALIB_ANCHOR_RETURN_SPEED_RPM = 8.0
POST_CALIB_ANCHOR_RETURN_TIMEOUT_SEC = 10.0
FORCE_BEARING_MAX_RECALIB = 3  # force_bearing 反复原地对准上限，超限判定为极限环并暂停上报
# 倒车越点恢复时放宽航向对准门限，并限制原地对准频率，避免坡面漂移反复打断倒车。
FORCE_BEARING_RECOVERY_ALIGN_DEG = 8.0
FORCE_BEARING_ALIGN_COOLDOWN_SEC = 5.0
FORCE_BEARING_ALIGN_MIN_PROGRESS_M = 0.20
FORCE_BEARING_ALIGN_RESET_PROGRESS_M = 0.30
# 普通 force_bearing（桥架/坡面航点）触发原地对准的航向门限。原硬编码 15°
# 与航向异常阈值相同，2026-12-11 现场航点 91 多次以 15.1°/15.6° 的边界
# 偏差触发整轮原地转向，既打断行驶又把计数推到极限环上限。
FORCE_BEARING_ALIGN_DEG = 25.0
FORCE_BEARING_DIVERGE_DIST = 0.5  # force_bearing 背离目标阈值（米），比历史最近点远出此值开始计数
FORCE_BEARING_DIVERGE_COUNT = 10  # force_bearing 连续背离帧数上限（10Hz≈1s），超限暂停上报
# force_bearing 原地对准的基线下限：小于该距离时"当前位置→航点"的方位被横向
# 偏移和 RTK 噪声主导（0.4m 基线上 0.1m 横向误差就是 14°），2026-12-10 14:35
# 现场因此出现 -125/-104/-78 反复原地转并撞上 force_bearing_limit_cycle。
# 此时改用当前航段方向（无航段方向则用航点航向字段）。
FORCE_BEARING_MIN_BASE_M = 0.70
# 首点接入保留比例门限，普通航段使用米制越点距离。
WAYPOINT_OVERSHOOT_MIN_PROJECTION = 1.02
WAYPOINT_OVERSHOOT_STOP_M = 0.15  # 普通航段越过终点截面的纵向距离
WAYPOINT_OVERSHOOT_DIVERGE_COUNT = 3
# 越点恢复阶段的直线轮速，降低打滑和再次横向修正的概率（r/min）。
WAYPOINT_RECOVERY_SPEED = 15.6
BOUNDARY_GEOMETRIC_ESCALATE_AFTER_CYCLES = 1  # 局部矫正无效一次后升级GPS几何回退
BOUNDARY_CYCLE_MAX = 3  # 同一传感器组连续完成的边界矫正周期上限
RETREAT_ESCAPE_DURATION = 3.0  # 锚点附近原地触发时的短距离脱困时长（秒）
RETREAT_ESCAPE_MAX_ATTEMPTS = 2  # 原地脱困最多尝试次数
GEOFENCE_PATH_MAX_RETRIES = 3  # 几何变化后的有限重试次数
GEOFENCE_PATH_RETRY_DELAY_SEC = 1.0  # 阻断后等待几何稳定/人工移动的防抖时间
GEOFENCE_PATH_BLOCKED_PAUSE_REASON = "geofence_recovery_path_blocked"
GEOFENCE_PATH_BLOCKED_REASONS = frozenset({
    "waypoint_recovery_outside_allowed_region",
    "slope_recovery_outside_allowed_region",
    "post_calib_lateral_recovery_outside_allowed_region",
    "waypoint_recovery_intermediate_conversion_failed",
})
# 阻断几何按该容差分桶比较；原地校准产生的小位移不算条件变化，
# 条件未变化时保持停车等待人工移动或新的桥架出口候选。
GEOFENCE_PATH_BLOCKED_GEOMETRY_TOLERANCE_M = 0.30
GEOFENCE_RECOVERY_CLEARANCE_M = 0.15
GEOFENCE_RECOVERY_TARGET_CLEARANCE_M = 0.80
# 退化退让：起点自身已落在余量带内时，任何候选段在第一个采样点就过不了
# 余量判定（2026-12-09 现场 15:36，余量 0.09m < 0.15m，24 个方向全被拒）。
# 允许先做一段 0.30~0.50m 的短退让退出余量带，退让段单独用更小的余量，
# 但退让终点必须恢复到常规余量，之后重新规划。
DEGENERATE_ESCAPE_MIN_M = 0.30
DEGENERATE_ESCAPE_MID_M = 0.40
DEGENERATE_ESCAPE_MAX_M = 0.50
DEGENERATE_ESCAPE_CLEARANCE_M = 0.05
DEGENERATE_ESCAPE_SPEED_RPM = 6.0
DEGENERATE_ESCAPE_TURN_RPM = 8.0
DEGENERATE_ESCAPE_HEADING_GAIN = 0.25
DEGENERATE_ESCAPE_TURN_TOL_DEG = 5.0
DEGENERATE_ESCAPE_ARRIVE_M = 0.06
DEGENERATE_ESCAPE_TIMEOUT_SEC = 12.0
DEGENERATE_ESCAPE_MAX_ATTEMPTS = 2
# 航段投影恢复：不再构建可见性图，直接沿当前 A→B 航段退回中心线安全点。
# margin 取桥架半宽量级，保证退回到端点内侧而不是贴着边界停车。
SEGMENT_RECOVERY_MARGIN_M = 0.45
SEGMENT_RECOVERY_MAX_DISTANCE_M = 1.0
SEGMENT_RECOVERY_MIN_MOVE_M = 0.05
SEGMENT_RECOVERY_MIN_SEGMENT_M = 0.30
SEGMENT_RECOVERY_MERGE_TARGET_M = 0.05
# 航段投影几何检查的硬截止时间，避免异常几何阻塞10Hz导航定时器。
SEGMENT_RECOVERY_PLAN_BUDGET_SEC = 0.25
# 航点恢复时若整段仍在围栏内、但贴边没有 0.15m 余量，允许一次
# 不超过 1m 的低速低余量接回；滚刷关闭、四路 IO 全程监控，每个航点限一次。
WAYPOINT_LOW_CLEARANCE_MAX_DISTANCE_M = 1.0
WAYPOINT_LOW_CLEARANCE_SPEED_MPS = 0.10
WAYPOINT_LOW_CLEARANCE_SPEED_RPM = (
    WAYPOINT_LOW_CLEARANCE_SPEED_MPS / WHEEL_RPM_TO_MPS
)
WAYPOINT_LOW_CLEARANCE_TIMEOUT_SEC = 20.0
WAYPOINT_LOW_CLEARANCE_PAUSE_REASON = "waypoint_low_clearance_failed"
# 真实越界回边必须实际行驶的最小距离，避免仅凭位置在区内就原地放行。
GEOFENCE_RECOVERY_MIN_DRIVE_DISTANCE = 0.20
# 回边到达目标点的停车容差；先停车再做 3 个新样本确认，避免冲过目标后超限。
GEOFENCE_RECOVERY_TARGET_TOLERANCE_M = 0.10
# 回边过程中 RTK/IO 短暂断流的等待时间；超时才中止本次回边。
GEOFENCE_RECOVERY_DATA_WAIT_SEC = 5.0
GEOFENCE_RECOVERY_DATA_LOST_MAX_SEC = 90.0
# 回边转向/方向被边界短暂阻断时，本次回边内部的重试次数和间隔。
GEOFENCE_RECOVERY_BLOCKED_RETRIES = 2
GEOFENCE_RECOVERY_BLOCKED_RETRY_DELAY_SEC = 1.0
GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS = 3
GEOFENCE_AUTO_RECOVERY_DELAY_SEC = 1.0
GEOFENCE_AUTO_RECOVERY_REQUEST_RETRY_SEC = 1.0
GEOFENCE_AUTO_RECOVERY_MAX_WAIT_SEC = 90.0
GEOFENCE_AUTO_RECOVERY_PROGRESS_RESET_M = 1.0
# 桥架走廊内回线：完整前视不安全时，依次尝试缩短前视和降低补偿角。
BRIDGE_LIMITED_RECOVERY_LOOKAHEADS_M = (0.5, 0.3)
BRIDGE_LIMITED_RECOVERY_SCALES = (1.0, 0.5, 0.25)
# 车体中心刚越出桥架时，允许短距离回到最近中心线投影点。
BRIDGE_REENTRY_MAX_DIST = 1.5
BRIDGE_REENTRY_CORRIDOR_TOLERANCE_M = 0.15
BRIDGE_REENTRY_SAMPLE_STEP_M = 0.05
# 桥架内确认回区时至少离开走廊边缘的距离，避免贴着0.3m边界反复越界。
BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M = 0.05
MANUAL_INTERVENTION_PAUSE_REASONS = frozenset({
    "calib_stuck",
    "calib_heading_timeout",
    "calib_slip_compensation_failed",
    "initial_heading_calib_failed",
    "force_bearing_limit_cycle",
    "force_bearing_diverge",
    "force_bearing_calib_failed",
    "waypoint_recovery_diverge",
    "waypoint_recovery_bridge_turn_blocked",
    "post_calib_lateral_recovery_failed",
    "waypoint_slip_no_motion",
    "waypoint_slip_path_blocked",
    "waypoint_slip_io_blocked",
    "waypoint_slip_correction_timeout",
    "waypoint_slip_diverged",
    "traction_lost",
    "boundary_retreat_timeout",
    "boundary_cycle_exhausted",
    "boundary_feedback_missing",
    "imu_odom_fallback_ineligible",
    "imu_odom_fallback_stale_data",
    "imu_odom_fallback_boundary_blocked",
    "imu_odom_fallback_recovery_mismatch",
    "imu_odom_fallback_manual_takeover",
    "unspecified_pause",
})


def select_geofence_recovery_heading(current: float, bearing: float) -> Tuple[float, str]:
    forward_error = (bearing - current + 180.0) % 360.0 - 180.0
    backward = (bearing + 180.0) % 360.0
    backward_error = (backward - current + 180.0) % 360.0 - 180.0
    return (bearing, "FORWARD") if abs(forward_error) <= abs(backward_error) else (backward, "BACKWARD")


def select_initial_approach_heading(
    current: float, bearing: float, distance: float
) -> Tuple[float, str]:
    if distance > INITIAL_REVERSE_MAX_DISTANCE:
        return bearing, "FORWARD"
    return select_geofence_recovery_heading(current, bearing)


def apply_drive_direction(left_speed: float, right_speed: float, direction: str) -> Tuple[float, float]:
    if direction == "FORWARD":
        return left_speed, right_speed
    if direction == "BACKWARD":
        return -left_speed, -right_speed
    raise ValueError(f"unsupported drive direction: {direction}")


# 出仓后首次进入清扫时，除稳定性外还必须确认车头朝向作业方向。
# 运行中 RTK 恢复或姿态突变恢复不使用该绝对方向限制。
INITIAL_HEADING_MIN = -180 #-100.0
INITIAL_HEADING_MAX = 180 #  -80.0
# Stanley控制器参数
STANLEY_K = 2.0  # Stanley增益，控制横向误差响应强度
STANLEY_MIN_SPEED_RPM = 0.15 / WHEEL_RPM_TO_MPS  # Stanley计算使用的最小等效轮速（r/min）。
STANLEY_K_BASE = 0.5
STANLEY_MAX_K = 1.0
MAX_LATERAL_ERROR = 1.0
SPEED_CMD_TO_MPS = WHEEL_RPM_TO_MPS  # 兼容旧名称：轮子输出轴 r/min -> m/s。

# 固定进仓RTK航点: (lon, lat, heading)。
# 填入现场标定的固定进仓点后，RTK导航结束会把进仓前置点追加到最后一个航点，且每轮任务只追加一次。
BUILTIN_LOADING_GPS = (0.0, 0.0, 0.0)
EARTH_RADIUS_M = 6378137.0


def offset_latlon_by_heading(
    lon: float, lat: float, heading_deg: float, distance_m: float
) -> Tuple[float, float]:
    """沿真北顺时针航向偏移经纬度，返回偏移后的经度和纬度。"""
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


def combine_rtk_correction(
    stanley_angle_deg: float, rtk_max_correction: float,
    rtk_correction_ratio: float = 1.0,
) -> Tuple[float, float, float]:
    """将 Stanley 航向/横向项限制为 RTK 单一轮速纠偏输出。"""
    try:
        stanley_angle_deg = float(stanley_angle_deg)
        rtk_max_correction = float(rtk_max_correction)
        rtk_correction_ratio = float(rtk_correction_ratio)
    except (TypeError, ValueError, OverflowError):
        return 0.0, 0.0, 0.0

    if not math.isfinite(rtk_max_correction) or rtk_max_correction < 0.0:
        rtk_max_correction = 0.0
    if not math.isfinite(stanley_angle_deg):
        stanley_angle_deg = 0.0
    if not math.isfinite(rtk_correction_ratio) or rtk_correction_ratio < 0.0:
        rtk_correction_ratio = 0.0

    stanley_angle_deg = max(-45.0, min(45.0, stanley_angle_deg))
    stanley_speed_correction = max(
        -rtk_max_correction,
        min(
            rtk_max_correction,
            stanley_angle_deg / 45.0 * rtk_max_correction * rtk_correction_ratio,
        ),
    )
    total_correction = stanley_speed_correction
    return (
        stanley_speed_correction,
        0.0,
        total_correction,
    )

# 边界去抖时间窗；不依赖 /io_data 的发布频率。
BOUNDARY_TRIGGER_CONFIRM_SEC = 0.3
BOUNDARY_CLEAR_CONFIRM_SEC = 0.2
BOUNDARY_IO_MAX_AGE = 0.5  # IO 接收时效（秒），覆盖实测抖动，包括桥架区域。
# 超时暂停后需要连续新鲜 IO 的稳定时间，避免单个迟到样本立即解除暂停。
BOUNDARY_IO_RECOVERY_STABLE_SEC = 0.5
BOUNDARY_STOP_MIN_SEC = 0.2  # 原始短触发停车的最短保持时间。
BOUNDARY_DRIVE_FEEDBACK_MAX_AGE = 0.5  # 停稳确认所用实测轮速的时效（秒）。
# 暂停恢复只要求反馈链路存活；/motor/drive_twist 的 header 时间戳取左右轮
# 实际采样中较早的一路，正常运行也可能比接收时刻旧约 0.35s，故按接收时间放宽。
RESUME_DRIVE_FEEDBACK_MAX_AGE = 0.5
# 恢复门控只把"新鲜反馈且明确仍在运动"视为未停稳；静止时电机可能停发反馈，
# 残留采样也会在低速区间抖动，按停稳阈值硬判会永久阻塞人工放行。
RESUME_DRIVE_STILL_LINEAR_MPS = 0.05
RESUME_DRIVE_STILL_ANGULAR_RAD_S = 0.20
BOUNDARY_STOP_CONFIRM_TIMEOUT = 2.0  # 停稳反馈缺失时，边界停车锁存的最长时间（秒）。
BOUNDARY_STOP_SLOW_WARN_SEC = 0.8  # 反馈新鲜但仍在减速超过该时长才告警（秒）。
BOUNDARY_STOP_LINEAR_MPS = 0.01
BOUNDARY_STOP_ANGULAR_RAD_S = 0.05
BOUNDARY_TIGHT_ARC_WHEEL_RATIO = 0.5
# 边界航向角闭环矫正
BOUNDARY_SLOW_PERSIST_SEC = 1.5  # 单传感器慢速通道持续时间（秒）
BOUNDARY_CORRECTION_TIMEOUT = 15.0 # 整体纠偏超时（秒）
ERROR_RTK_NOT_FIXED = 4
ERROR_RTK_TIMEOUT = 8  # RTK断流/零角度超过10s，或运行中航向误差>15°持续15s；恢复仅检查数据新鲜度
ERROR_HEADING_STABILITY_TIMEOUT = 64  # AUTO航向稳定门控超时，需人工介入
ERROR_CALIB_TIMEOUT = 128    # 航向校准卡滞、脱困/回位失败及相关人工介入故障
# 航向校准总超时后残余航向误差仍大于 CALIB_TIMEOUT_ACCEPT_TOLERANCE，与卡滞类故障分开上报。
ERROR_CALIB_HEADING_NOT_REACHED = 2048
ERROR_CALIB_FAULT_MASK = ERROR_CALIB_TIMEOUT | ERROR_CALIB_HEADING_NOT_REACHED

# 航向稳定性检查（基于 ins_heading，静止时无漂移才放行）
# 不限制固定角度范围——出仓后遥控接管等场景下车头朝向不固定，只要IMU不漂移就判定为稳定
HEADING_STABILITY_WINDOW = 3.0      # 稳定性检查窗口（秒）
HEADING_STABILITY_RANGE = 1.0       # 窗口内最大允许变化（度），超出判定漂移中
HEADING_STABILITY_SETTLE_WINDOW = 5.0  # 慢漂移收敛窗口（秒）
HEADING_STABILITY_SETTLE_RANGE = 1.0    # 收敛窗口内最大允许变化（度）
# 保留少量边界余量，避免滚动队列在窗口边界时先删掉首帧，导致窗口永远无法 ready。
HEADING_STABILITY_HISTORY_RETENTION = HEADING_STABILITY_SETTLE_WINDOW + 1.0
# 人工HOLD只是暂停正在执行的AUTO任务时，若车辆未被明显移动/转动，HOLD→AUTO
# 跳过完整3s+5s稳定门控；仍先按当前路径原地对齐再行驶。
HOLD_RESUME_GATE_MAX_AGE_SEC = 120.0
HOLD_RESUME_GATE_MAX_POSITION_M = 1.0
HOLD_RESUME_GATE_MAX_HEADING_DEG = 20.0
HOLD_RESUME_GATE_MAX_DATA_AGE_SEC = 0.5
# 短时定向失锁可保留航向稳定资格；稳定的定位Fixed/定向Float可降速运行，
# 未满足降级条件的质量丢失持续超过去抖时间后才进入暂停。
HEADING_QUALITY_GAP_MAX = 3.0        # 可桥接的最长非 Fixed 间隔（秒）
HEADING_FIXED_CONFIRM_WINDOW = 1.0     # 短时桥接恢复双 Fixed 后的停车确认时间（秒）
RTK_QUALITY_LOSS_DEBOUNCE = 8.0     # RTK非Fixed持续此时长后才暂停导航（秒）
RTK_FALLBACK_QUALITY_LOSS_DELAY = 0.3
RTK_FALLBACK_SENSOR_MAX_AGE = 0.25
# /wtrtk_data 接收间隔超过该值时打印时间戳诊断，区分串口断流与回调调度延迟。
WTRTK_RECEIVE_GAP_WARN_SEC = 0.5
RTK_MOTION_MAX_GGA_AGE_SEC = 0.5
RTK_FALLBACK_SPEED_SCALE = 0.20
RTK_FALLBACK_MAX_DISTANCE_M = 1.0
RTK_FALLBACK_MAX_ACTIVE_SEC = 3.0
RTK_FALLBACK_RECOVERY_FIXED_SEC = 1.0
RTK_FALLBACK_RECOVERY_TOLERANCE_M = 0.30
RTK_FALLBACK_RECOVERY_BLEND_SEC = 0.5
RTK_FALLBACK_BUDGET_RESET_FIXED_SEC = 5.0
RTK_FALLBACK_HEADING_KP = 0.90
RTK_FALLBACK_MAX_CORRECTION_RPM = 10.0
RTK_FALLBACK_HEADING_DEADBAND_DEG = 0.30
AUTO_HEADING_GATE_TIMEOUT = 600.0   # AUTO入口持续不稳定时进入可自动恢复的PAUSE  180秒改为600秒
# 跳变后持续偏移的自动基准重建：仅在静止、双Fixed且新位置稳定时放行。
POSITION_RELOCATE_MIN_SAMPLES = 5
POSITION_RELOCATE_MIN_SPAN_SEC = 2.0
POSITION_RELOCATE_WINDOW_SEC = 5.0
POSITION_RELOCATE_RADIUS_M = 0.10
POSITION_RELOCATE_MAX_OFFSET_M = 2.0
POSITION_RELOCATE_MAX_SPEED_MPS = 0.02
# 定位 Fixed、定向 Float 时，仅在直线行驶中允许基于稳定 IMU 航向降级运行。
# 这些阈值只决定是否允许继续低速运动，不会把状态伪装成双 Fixed。
ORIENTATION_FLOAT_MAX_DEVIATION = 10.0  # 相对最近双Fixed航向的最大偏差（度）
ORIENTATION_FLOAT_STABILITY_WINDOW = 5.0  # 评估Float航向所需的连续窗口（秒）
ORIENTATION_FLOAT_STABILITY_RANGE = 3.0  # 窗口内相对当前航向的最大变化（度）
ORIENTATION_FLOAT_SPEED_SCALE = 0.5  # 定向Float降级运行时的整体速度比例

# 仅在直线航段运行中监视姿态角突变。触发后复用AUTO入口的航向稳定门控。
WAYPOINT_ATTITUDE_WINDOW = 1.0
WAYPOINT_ATTITUDE_CHANGE_THRESHOLD = 15.0
WAYPOINT_ATTITUDE_CONFIRM_FRAMES = 3


def has_rtk_quality_loss_exceeded(now: float, loss_since: Optional[float]) -> bool:
    """Return whether a continuous RTK quality loss has exceeded the debounce window."""
    return loss_since is not None and now - loss_since >= RTK_QUALITY_LOSS_DEBOUNCE


def is_orientation_float_heading_safe(
    now: float,
    heading: float,
    last_dual_fixed_heading: Optional[float],
    float_since: Optional[float],
    heading_history: List[Tuple[float, float]],
) -> bool:
    """判断定位Fixed/定向Float期间的IMU航向是否足够稳定以低速运行。

    该判定同时要求Float持续完成观察窗口、航向相对最近双Fixed基准未大幅跳变，
    且观察窗口内没有明显漂移。它只用于降级运动许可，不能替代双Fixed质量状态。
    """
    values = (now, heading, last_dual_fixed_heading, float_since)
    if any(value is None or not math.isfinite(float(value)) for value in values):
        return False
    if now - float_since < ORIENTATION_FLOAT_STABILITY_WINDOW:
        return False

    heading_deviation = abs(
        ((heading - last_dual_fixed_heading + 180.0) % 360.0) - 180.0
    )
    if heading_deviation > ORIENTATION_FLOAT_MAX_DEVIATION:
        return False

    recent_history = [
        (timestamp, sample_heading)
        for timestamp, sample_heading in heading_history
        if now - timestamp <= ORIENTATION_FLOAT_STABILITY_WINDOW
        and math.isfinite(float(timestamp))
        and math.isfinite(float(sample_heading))
    ]
    if not recent_history:
        return False
    if now - recent_history[0][0] < ORIENTATION_FLOAT_STABILITY_WINDOW:
        return False

    return max(
        abs(((sample_heading - heading + 180.0) % 360.0) - 180.0)
        for _, sample_heading in recent_history
    ) <= ORIENTATION_FLOAT_STABILITY_RANGE

# 控制模式（与电机节点保持一致）
class ControlMode:
    REMOTE = "REMOTE"
    NORMAL = "NORMAL"
    AUTO_CLEANING = "AUTO_CLEANING"

# 导航状态枚举
class NavState:
    IDLE = "IDLE"
    INITIAL_MOVE = "INITIAL_MOVE"
    WAYPOINT_MOVE = "WAYPOINT_MOVE"
    WAYPOINT_CALIB = "WAYPOINT_CALIB"
    COMPLETED = "COMPLETED"
    PAUSE = "PAUSE"  # RTK非固定解时暂停导航
    FENCE_STOP = "FENCE_STOP"

class BoundaryCorrectState:
    IDLE = "IDLE"
    BACKING = "BACKING"
    RETURNING = "RETURNING"


class RetreatResult:
    """GPS撤退生成器的显式完成结果。"""
    SUCCESS = "success"
    P1_TIMEOUT = "p1_timeout"
    P1_NO_SAFE_CANDIDATE = "p1_no_safe_candidate"
    P1_SENSOR_BLOCKED = "p1_sensor_blocked"
    P1_ESCAPE_TIMEOUT = "p1_escape_timeout"
    P2_TIMEOUT = "p2_timeout"
    P2_BACK_BLOCKED = "p2_back_blocked"  # 撤退平移方向被边界传感器阻断


class CalibrationResult:
    """校准生成器的非布尔失败结果。质量失锁必须区别于机械卡滞。"""

    class _QualityLoss:
        def __bool__(self):
            return False

    QUALITY_LOSS = _QualityLoss()


class CalibOrigin:
    """原地校准来源，独立于对外发布的导航状态。"""
    INITIAL_ALIGN = "initial_align"
    WAYPOINT_FINAL = "waypoint_final"
    HEADING_RECOVERY = "heading_recovery"
    FORCE_BEARING = "force_bearing"
    WAYPOINT_SLIP_RECOVERY = "waypoint_slip_recovery"


class RetreatPhase:
    IDLE = "idle"
    P1_PLAN = "p1_plan"
    P1_ESCAPE = "p1_escape"
    P1_TURN = "p1_turn"
    P2_DRIVE = "p2_drive"
# -------------------------- 合并后的RTK控制+导航节点 --------------------------
class RTKNavControlNode(Node):
    @staticmethod
    def map_stanley_wheel_speeds(
        left_speed: float, right_speed: float, drive_direction: str
    ) -> Tuple[float, float]:
        """Map controller-frame Stanley speeds to physical wheel commands."""
        if drive_direction == "FORWARD":
            return left_speed, right_speed
        if drive_direction == "BACKWARD":
            return -left_speed, -right_speed
        raise ValueError(f"unsupported drive direction: {drive_direction}")

    def __init__(self):
        super().__init__('rtk_nav_control_node')

        self.process_percent = 0.0  # 路径文件处理进度百分比
        # ================== 原有RTKNavigator属性 ==================
        self.waypoints: List[Tuple[float, float, float]] = []
        self.waypoint_areas: List[str] = []
        self.current_waypoint_idx = 0
        self.current_cleaning_area = ""
        self.last_published_cleaning_area = None
        self.ultrasonic_suppression_areas = set()
        self.ultrasonic_suppression_active = False
        self.ultrasonic_suppression_area = ""
        self.current_gps: Optional[Tuple[float, float]] = [0.0, 0.0]
        self.gps_update_sequence = 0
        self._position_guard = PositionJumpGuard()
        self._arrival_confirmation = ArrivalConfirmation()
        self._position_sample_trusted = False
        self._position_relocate_candidates: list = []
        self._last_wtrtk_stamp_ns = 0
        self._motion_gga_ns = 0
        self._rtk_motion_hold = False
        self.current_lon = 0.0
        self.current_lat = 0.0
        self.imu_yaw = 0.0
        self.rtk_install_offset = 90.95  # RTK安装偏移角度（度），根据真北实测标定

         # 例如：天线在车体中心前方0.31米，左侧0.2米（根据实际安装位置调整）
        self.antenna_offset_front = 0.263 #0.285 # old 0.2517   # 前向偏移（+：天线在车体前，-：在后）
        self.antenna_offset_left = 0.258 #0.245 # old 0.19625  #old -0.19625   # 左向偏移（-：天线在车体左，+：在右）

        # 新增：出仓点基准缓存与偏移量
        self.base_loading_waypoint = None  # 基准出仓点（首次接收的出仓点），格式：(lon, lat, heading)
        self.waypoint_offset = {
            "lon_offset": 0.0,    # 经纬度偏移量（°）
            "lat_offset": 0.0,
            "heading_offset": 0.0 # 航向角偏移量（°）
        }
        self.laste_state = None  # 保存上一个  "status": "ENABLE"状态
        self.offset_calculated = False  # 偏移量是否已计算（避免重复计算）

        self.imu_initialized = False
        self.raw_ins_heading = float("nan")
        self._waypoint_attitude_history = deque()  # (timestamp, angle_x, angle_y)
        self._wtrtk_drift_since = None
        self._wtrtk_restart_in_progress = False
        self._wtrtk_last_restart_time = None
        self._wtrtk_data_restart_attempts = 0
        self._wtrtk_data_restart_last_time = None
        self._wtrtk_data_restart_exhausted_logged = False
        self._wtrtk_attitude_history = deque(maxlen=300)
        self._wtrtk_restart_client = self.create_client(Trigger, '/wtrtk/restart')
        self._waypoint_attitude_abnormal_count = 0
        self._heading_stability_history = deque()  # (timestamp, vehicle_heading_360)
        self._last_heading_stable = False
        self._heading_short_range = float("inf")
        self._heading_settle_range = float("inf")
        self._heading_short_ready = False
        self._heading_settle_ready = False
        self._heading_quality_gap_elapsed = 0.0
        self._auto_heading_gate_prepared = False
        self._auto_heading_gate_pending = False
        self._auto_heading_gate_start_time = None
        self._auto_heading_gate_quality_fixed = False
        self._auto_heading_gate_fixed_since = None
        self._auto_heading_gate_quality_lost_since = None
        self._auto_heading_gate_quality_gap_invalidated = False
        self._auto_heading_gate_seen_fixed = False
        self._auto_heading_gate_path_alignment_pending = False
        self._auto_heading_gate_initial_direction_required = False
        self._hold_resume_snapshot = None
        self.imu_calibration_offset = 0.0
        self.last_yaw_error = 0.0
        self.integral_yaw = 0.0
        self.current_control_mode = ControlMode.NORMAL
        self.last_state = None  # 电机状态（用于监听HOLD切换）

        # Sensor 
        self.mid_left = None
        self.mid_right = None
        self.back_left = None
        self.back_right = None

        self.correct_speed_scale = 0.4 # boundary correct speed scale
        self.last_waypoint_cache = None
        self.has_printed_coincide_log = False
        # 新增：跨文件缓存（保存上一个文件的最后一个航点，用于计算跨文件偏角）
        self.cross_file_last_waypoint = None  # 格式：(lon, lat, heading)

        # 固定进仓点，由 loading_gps 参数提供
        self.declare_parameter("loading_gps", list(BUILTIN_LOADING_GPS))
        self.declare_parameter("loading_approach_distance_m", 0.0)
        self.declare_parameter("auto_cleaning_finish_to_loading", True)
        self.auto_cleaning_finish_to_loading = bool(
            self.get_parameter("auto_cleaning_finish_to_loading").value
        )
        self.loading_waypoint = self.load_builtin_loading_gps()  # 格式：(lon, lat, heading)
        self.loading_approach_distance_m = self._load_loading_approach_distance()
        self.loading_approach_waypoint = self._build_loading_approach_waypoint()
        self.return_to_loading_added = False  # 出仓点是否已追加标志
        self.pending_next_path_file = None
        self.waiting_for_next_unloading = False

        # 边界矫正状态机
        self.boundary_correct_state = BoundaryCorrectState.IDLE
        self.boundary_correct_start_time = None
        self.boundary_correct_direction = None  # FORWARD / BACKWARD
        self.boundary_correct_locked = False    # 矫正接管轮速，仍按当前动作检查传感器
        self.BOUNDARY_TURN_DURATION = 1.0    # 偏转持续时间（秒）
        self.BOUNDARY_BACK_DURATION = 2.0    # 边界矫正直线脱困持续时间（秒）
        self.BOUNDARY_RETURN_DURATION = 1.0  # 反向偏转退回持续时间（秒）
        self.boundary_clearance_distance_m = 0.5
        self.boundary_correct_start_position = None
        self.boundary_correct_clear_since = None
        self.boundary_active_since = None
        self.boundary_clear_since = None
        self.boundary_active_signature = None
        self.boundary_cycle_count = 0
        self.boundary_cycle_sensor_signature = ()
        self.boundary_cycle_anchor = None  # 本轮连续计数的首次触发位置 (lon, lat)
        self.boundary_last_raw_trigger = False
        self.boundary_trigger_yaw = 0.0                # 触发瞬间的IMU航向
        self.boundary_slow_since = None               # 单传感器持续起点（monotonic秒）
        self.boundary_slow_sensor = None
        self.boundary_correction_start_time = None    # 整体超时起点（monotonic秒）
        self.confirmed_sensors = set()               # 已确认触发的传感器名（经debounce后）
        self.blocked_directions = set()              # 基于confirmed_sensors计算的禁止方向
        self._last_motor_left = 0.0                  # 最近发布的左轮速度
        self._last_motor_right = 0.0                 # 最近发布的右轮速度
        self._boundary_stop_until = None
        self._boundary_stop_stamp_ns = None
        self._boundary_stop_monotonic = None
        self._boundary_drive_stamp_ns = 0
        self._boundary_drive_receive_monotonic = None
        self._boundary_drive_velocity = (float("nan"), float("nan"))
        self._boundary_feedback_warn_time = 0.0

        self.gps_cache = []
        # 距离历史缓存（用于异常检测）
        self.distance_cache = []
        # 目标航向角滑动缓存
        self.heading_cache = []
        # IMU偏航角滑动缓存
        self.imu_yaw_cache = []

        self.last_valid_heading = None  # 存储距离≥0.5m时最后一次计算的航向
        self.bad_error_counter = 0   #yaw_error绝对值大于15度的次数
        
        self.brush_start_indices = []  # 当前路线滚刷开启标记索引
        self.brush_stop_indices = []   # 当前路线滚刷关闭标记索引
        self.brush_active = False     # 滚刷是否激活
        self._last_brush_drive_direction = "FORWARD"
        # 区域边缘转向滚刷策略：仅在 #@edge_turn_brush 中配置 reverse 的区域，
        # 边缘转向时按正常清扫反方向运转滚刷提供助力；其余区域保持停刷。
        self.edge_turn_brush_area_modes = {}
        # 区域校准后回线触发阈值覆盖：未配置的区域回退到运行时全局参数。
        self.post_calib_lateral_recovery_trigger_areas = {}
        # self.is_boundary_triggered = False # test, False origin
        # 定义参数描述：bool类型, 名称：is_boundary_triggered, 默认值：False
        # boundary_param_desc = ParameterDescriptor(
        #     type=ParameterType.PARAMETER_BOOL,
        #     description='手动强制开启/关闭边界触发, True=触发矫正, False=强制关闭边界矫正(屏蔽传感器)'
        # )
        # 声明参数 + 绑定到类成员变量
        # self.declare_parameter('is_boundary_triggered', True, boundary_param_desc)
        # 读取初始值（程序启动时的默认值）
        self.is_boundary_triggered = False
        # self.get_parameter('is_boundary_triggered').value

        # ========== ✅ 必须添加：参数回调函数, 监听参数修改事件 ==========
        self.add_on_set_parameters_callback(self.update_boundary_parameter)


        # 声明RTK路径参数
        self.declare_parameter("rtk_path_file", "/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/cleaning_path/three_path_20260129_144149.txt")
        self.rtk_path_file = self.get_parameter("rtk_path_file").value
        self.declare_parameter("brush_use_kinco", False)
        self.brush_speed_rpm = (
            KINCO_BRUSH_SPEED_RPM
            if bool(self.get_parameter("brush_use_kinco").value)
            else AIMOTOR_BRUSH_SPEED_RPM
        )
        # 围栏边缘掉头（航点转角大）时停刷，避免原地旋转卷入异物；中间航点校准保持滚刷。
        self.declare_parameter("brush_off_on_edge_turn", True)
        self.brush_off_on_edge_turn = bool(
            self.get_parameter("brush_off_on_edge_turn").value
        )
        self.declare_parameter("brush_off_turn_threshold_deg", 30.0)
        self.brush_off_turn_threshold_deg = float(
            self.get_parameter("brush_off_turn_threshold_deg").value
        )
        self.declare_parameter("enable_geofence", True)
        self.declare_parameter("enable_geofence_candidate_path_planning", True)
        self.declare_parameter("enable_wtrtk_auto_restart", False)
        self.declare_parameter("wtrtk_auto_restart_drift_timeout_sec", 30.0)
        self.declare_parameter("wtrtk_auto_restart_angle_limit_deg", 30.0)
        self.declare_parameter("wtrtk_data_restart_timeout_sec", 60.0)
        self.declare_parameter(
            "wtrtk_auto_restart_script",
            "/home/forlinx/robot_cleaning/tools/wtrtk_ntrip_config_4gac.py",
        )
        self.enable_wtrtk_auto_restart = bool(
            self.get_parameter("enable_wtrtk_auto_restart").value
        )
        self.wtrtk_auto_restart_drift_timeout_sec = max(
            1.0, float(self.get_parameter("wtrtk_auto_restart_drift_timeout_sec").value)
        )
        self.wtrtk_auto_restart_angle_limit_deg = max(
            1.0, float(self.get_parameter("wtrtk_auto_restart_angle_limit_deg").value)
        )
        self.wtrtk_data_restart_timeout_sec = float(
            self.get_parameter("wtrtk_data_restart_timeout_sec").value
        )
        self.wtrtk_auto_restart_script = str(
            self.get_parameter("wtrtk_auto_restart_script").value
        )
        self.enable_geofence = bool(self.get_parameter("enable_geofence").value)
        self.enable_geofence_candidate_path_planning = bool(
            self.get_parameter("enable_geofence_candidate_path_planning").value
        )
        self.declare_parameter("enable_post_calib_bearing_hold", False)
        self.enable_post_calib_bearing_hold = bool(
            self.get_parameter("enable_post_calib_bearing_hold").value
        )
        self.declare_parameter("post_calib_lateral_recovery_trigger_m", 0.3)
        self.post_calib_lateral_recovery_trigger_m = max(
            0.0,
            float(self.get_parameter(
                "post_calib_lateral_recovery_trigger_m"
            ).value),
        )
        self.declare_parameter(
            "geofence_recovery_clearance_m", GEOFENCE_RECOVERY_CLEARANCE_M
        )
        self.geofence_recovery_clearance_m = max(
            0.0,
            float(self.get_parameter("geofence_recovery_clearance_m").value),
        )
        self.declare_parameter(
            "geofence_recovery_target_clearance_m",
            GEOFENCE_RECOVERY_TARGET_CLEARANCE_M,
        )
        self.geofence_recovery_target_clearance_m = max(
            self.geofence_recovery_clearance_m,
            float(self.get_parameter("geofence_recovery_target_clearance_m").value),
        )
        self.declare_parameter("enable_calib_slip_compensation", True)
        self.enable_calib_slip_compensation = bool(
            self.get_parameter("enable_calib_slip_compensation").value
        )
        self.declare_parameter("enable_calib_position_correction", True)
        self.enable_calib_position_correction = bool(
            self.get_parameter("enable_calib_position_correction").value
        )
        # 分段角度和回位触发距离支持运行中动态调整。
        self.declare_parameter("calib_segment_turn_deg", CALIB_SEGMENT_TURN_DEG)
        self.calib_segment_turn_deg = float(
            self.get_parameter("calib_segment_turn_deg").value
        )
        self.declare_parameter(
            "calib_position_correction_trigger_m",
            CALIB_POSITION_CORRECTION_TRIGGER_M,
        )
        self.calib_position_correction_trigger_m = float(
            self.get_parameter("calib_position_correction_trigger_m").value
        )
        # 航点途中打滑专项恢复参数，支持运行中独立调整。
        self.declare_parameter(
            "waypoint_slip_recovery_lateral_trigger_m",
            WAYPOINT_SLIP_RECOVERY_LATERAL_TRIGGER_M,
        )
        self.waypoint_slip_recovery_lateral_trigger_m = float(
            self.get_parameter("waypoint_slip_recovery_lateral_trigger_m").value
        )
        self.declare_parameter(
            "waypoint_slip_recovery_min_motion_m",
            WAYPOINT_SLIP_RECOVERY_MIN_MOTION_M,
        )
        self.waypoint_slip_recovery_min_motion_m = float(
            self.get_parameter("waypoint_slip_recovery_min_motion_m").value
        )
        self.declare_parameter(
            "waypoint_slip_recovery_max_retries",
            WAYPOINT_SLIP_RECOVERY_MAX_RETRIES,
        )
        self.waypoint_slip_recovery_max_retries = int(
            self.get_parameter("waypoint_slip_recovery_max_retries").value
        )
        self.declare_parameter(
            "waypoint_slip_recovery_timeout_sec",
            WAYPOINT_SLIP_RECOVERY_TIMEOUT_SEC,
        )
        self.waypoint_slip_recovery_timeout_sec = float(
            self.get_parameter("waypoint_slip_recovery_timeout_sec").value
        )
        self.declare_parameter("enable_traction_protection", False)
        self.enable_traction_protection = bool(
            self.get_parameter("enable_traction_protection").value
        )
        self.declare_parameter(
            "force_bearing_recovery_alignment_deg",
            FORCE_BEARING_RECOVERY_ALIGN_DEG,
        )
        self.force_bearing_recovery_alignment_deg = float(
            self.get_parameter("force_bearing_recovery_alignment_deg").value
        )
        # 起点→首航点（INITIAL_MOVE）阶段，距首航点不超过该距离时才启用区域超声波屏蔽。
        self.declare_parameter("initial_move_suppression_distance_m", 10.0)
        self.initial_move_suppression_distance_m = float(
            self.get_parameter("initial_move_suppression_distance_m").value
        )
        # 新边界触发点距本轮首次触发点超过该距离，视为新位置，周期计数重新开始。
        # 传感器释放不清零计数，否则原地反复撞同一边界永远到不了上限。
        self.declare_parameter("boundary_cycle_reset_distance_m", 1.0)
        self.boundary_cycle_reset_distance_m = float(
            self.get_parameter("boundary_cycle_reset_distance_m").value
        )
        self.declare_parameter("boundary_clearance_distance_m", 0.5)
        clearance_distance = float(self.get_parameter("boundary_clearance_distance_m").value)
        if not math.isfinite(clearance_distance) or clearance_distance <= 0.0:
            raise ValueError("boundary_clearance_distance_m must be finite and positive")
        self.boundary_clearance_distance_m = clearance_distance
        self.declare_parameter("geofence_entry_area_path", "")
        self.geofence_entry_area_path = str(
            self.get_parameter("geofence_entry_area_path").value or ""
        ).strip()
        self.get_logger().info(
            f"[电子围栏] 启动配置: enable_geofence={self.enable_geofence}, "
            "candidate_path_planning="
            f"{self.enable_geofence_candidate_path_planning}, "
            f"entry_area={self.geofence_entry_area_path or 'auto'}, "
            f"calib_slip_compensation={self.enable_calib_slip_compensation}, "
            f"calib_position_correction={self.enable_calib_position_correction}"
        )
        self.get_logger().info(
            f"[动态参数] calib_segment_turn_deg={self.calib_segment_turn_deg}"
        )
        self.get_logger().info(
            "[动态参数] calib_position_correction_trigger_m="
            f"{self.calib_position_correction_trigger_m}"
        )
        self.geofence_path = os.path.splitext(self.rtk_path_file)[0] + ".fence.json"
        self.geofence_payload = None
        self.geofence_outside_count = 0
        self.geofence_last_checked_sequence = None
        self.geofence_confirm_frames = 3
        self.geofence_latched = False
        self.geofence_recovery_ready = False
        self.geofence_recovery_active = False
        self.geofence_recovery = None
        self.geofence_entry_payload = None
        self.geofence_entry_pending = True
        self._position_trusted_time = None
        self.declare_parameter("enable_io_timeout_protection", True)
        self.enable_io_timeout_protection = self.get_parameter(
            "enable_io_timeout_protection"
        ).value
        if not self.enable_io_timeout_protection:
            self.get_logger().warn("[边界IO] 断流停车已关闭，仅用于受控台架测试")
        self.declare_parameter("enable_imu_odom_fallback", False)
        self.enable_imu_odom_fallback = bool(
            self.get_parameter("enable_imu_odom_fallback").value
        )
        # 现场要求：重启后始终使用默认路线，续点只能由人工 RESUME 触发，
        # 避免活动标记存留与否造成的“有时自动续点、有时不续点”。
        self.declare_parameter("restore_progress_on_abnormal_restart", False)
        self.restore_progress_on_abnormal_restart = bool(
            self.get_parameter("restore_progress_on_abnormal_restart").value
        )
        self.declare_parameter("stanley_k_path", 0.45)
        self.declare_parameter("stanley_k_near_target", 0.42)
        self.stanley_k_path = max(
            0.0, float(self.get_parameter("stanley_k_path").value)
        )
        self.stanley_k_near_target = max(
            0.0, float(self.get_parameter("stanley_k_near_target").value)
        )
        # RTK 纠偏比例和上限。
        self.declare_parameter("rtk_correction_ratio", 1.0)
        self.declare_parameter("rtk_max_correction", RTK_MAX_CORRECTION_SPEED)
        self.rtk_correction_ratio = max(0.0, float(self.get_parameter("rtk_correction_ratio").value))
        self.rtk_max_correction = max(0.0, float(self.get_parameter("rtk_max_correction").value))
        self.path_dir = os.path.dirname(self.rtk_path_file)
        self.progress_path = os.path.join(self.path_dir, ".rtk_nav_progress.json")
        # 活动标记用于区分干净退出与异常退出；干净退出时删除，异常退出后保留。
        self.active_marker_path = os.path.join(self.path_dir, ".rtk_nav_active.json")
        self._last_active_marker_refresh = time.monotonic()
        self.resume_progress_sub = None
        self._last_progress_persist_time = 0.0
        # self.rtk_path_file = self.declare_parameter(
        #     'rtk_path_file',
        #     # "/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/cleaning_path/cleaning_path_20251121_173149.txt"
        #     "/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/cleaning_path/cleaning_path_20251121_173149.txt"
        # )
        
        # self.path_dir = os.path.dirname(self.rtk_path_file)  # 获取路径文件所在目录


        # 导航上下文
        self.nav_context = {
            "nav_state": NavState.IDLE,
            "target_waypoint": None,
            "calib_generator": None,
            "last_distance": 0.0,
            "last_target_heading": 0.0,
            "pre_pause_state": None,
            "pause_reason": None,
            "manual_intervention_seen": False,
            "angle_abnormal_count": 0,  # 连续角度异常计数器
            "is_angle_recalib": False,  # 是否是角度异常后的重新校准
            "waypoint_recalib_count": 0,  # 同航点校准次数（打滑检测）
            "waypoint_effective_heading": None,  # 桥架端部固定的有效航向
            "force_bearing_mode": False,  # 跳过循迹，直接用方位角直行
            "force_bearing_target": None,  # 当前帧实时目标方位角（仅用于诊断）
            "force_bearing_recalib_count": 0,  # force_bearing 原地对准反复触发计数（极限环兜底）
            "force_bearing_align_last_time": None,
            "force_bearing_align_last_distance": None,
            "force_bearing_min_distance": float('inf'),  # force_bearing 期间到目标的历史最近距离（背离检测基准）
            "distance_increase_count": 0,  # force_bearing 连续背离目标帧数（背离兜底）
            "waypoint_min_distance": float('inf'),
            "waypoint_distance_growth_count": 0,
            "waypoint_divergence_last_sequence": None,
            "waypoint_recovery_active": False,
            "waypoint_recovery_aligned": False,
            "waypoint_recovery_direction": None,
            "recovery_leg": None,
            "waypoint_recovery_intermediate": None,
            "waypoint_recovery_leg_clearance_m": None,
            "waypoint_recovery_leg_clearances": None,
            "waypoint_recovery_leg_target": None,
            "waypoint_recovery_outside_leg": False,
            "waypoint_recovery_brush_held_off": False,
            "geofence_recovery_path": None,
            "geofence_recovery_path_index": 0,
            "geofence_post_calib_plan_state": None,
            "geofence_post_calib_plan_failure_key": None,
            "geofence_post_calib_plan_result": None,
            "geofence_path_retry_count": 0,
            "geofence_path_retry_until": 0.0,
            "geofence_path_blocked_reason": None,
            "geofence_path_blocked_terminal": False,
            "geofence_path_blocked_geometry_key": None,
            "degenerate_escape_active": False,
            "degenerate_escape_target": None,
            "degenerate_escape_bearing": None,
            "degenerate_escape_leg_m": None,
            "degenerate_escape_start_pos": None,
            "degenerate_escape_deadline": None,
            "degenerate_escape_attempts": 0,
            "geofence_path_blocked_wait_log_time": 0.0,
            "geofence_auto_recovery_attempts": 0,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_stop_issued": False,
            "geofence_auto_recovery_due": 0.0,
            "geofence_auto_recovery_reason": None,
            "geofence_auto_recovery_started": None,
            "geofence_auto_recovery_progress_origin": None,
            "geofence_auto_recovery_progress_sequence": None,
            "geofence_auto_recovery_request_sent": False,
            "geofence_auto_recovery_request_last_sent": 0.0,
            "geofence_auto_recovery_exhausted_logged": False,
            "geofence_auto_recovery_terminal": False,
            "geofence_recovery_requires_motion": False,
            "initial_recovery_pending": False,
            "skip_rejoin_pending": False,
            "skip_rejoin_origin": None,
            "skip_rejoin_waypoint_idx": None,
            "bearing_mode_locked": False,  # 一旦t>1.0锁定方位角模式，防振荡
            "calib_retry_count": 0,      # 校准卡滞重试次数
            "calib_retry_after": None,
            "calib_retry_deadline": None,
            "calib_realign_count": 0,    # 校准后位置超差自动回对准次数
            "calib_slip_compensation_active": False,
            "post_calib_bearing_hold_pending": False,
            "post_calib_bearing_hold_active": False,
            "post_calib_bearing_hold_start_time": None,
            "post_calib_bearing_hold_start_distance": None,
            "post_calib_bearing_hold_target": None,
            "post_calib_handoff_waypoint_idx": None,
            "post_calib_handoff_lateral_abs": None,
            "post_calib_recovery_trigger_waypoint_idx": None,
            "post_calib_recovery_trigger_sample_seq": None,
            "post_calib_recovery_trigger_samples": 0,
            "post_calib_lateral_recovery_active": False,
            "post_calib_lateral_recovery_tier": None,
            "post_calib_large_slip_recalibration_done": False,
            "post_calib_large_slip_recalibration_waypoint": None,
            "post_calib_lateral_recovery_limited_active": False,
            "post_calib_lateral_recovery_start_time": None,
            "post_calib_lateral_recovery_motion_start_time": None,
            "post_calib_recovery_blocked_straight_active": False,
            "post_calib_recovery_blocked_straight_waypoint": None,
            "post_calib_lateral_recovery_start_distance": None,
            "post_calib_lateral_recovery_correction_deg": 0.0,
            "post_calib_lateral_recovery_lateral_error": None,
            "post_calib_lateral_recovery_failed": False,
            "post_calib_recovery_phase": POST_CALIB_RECOVERY_PHASE_IDLE,
            "post_calib_recovery_retry_count": 0,
            "post_calib_recovery_terminal": False,
            "post_calib_recovery_attempt_id": 0,
            "post_calib_recovery_start_position": None,
            "post_calib_recovery_last_position": None,
            "post_calib_recovery_retry_due": 0.0,
            "post_calib_recovery_wait_logged": False,
            "post_calib_recovery_last_failure": None,
            "post_calib_recovery_feedback_wait_since": None,
            "post_calib_recovery_feedback_wait_logged": False,
            "post_calib_recovery_feedback_wait_expired_logged": False,
            "post_calib_brush_resume_pending": False,
            "post_calib_brush_resume_position": None,
            "post_calib_lateral_recovery_initial_error": None,
            "post_calib_lateral_recovery_samples": 0,
            "post_calib_lateral_recovery_sample_seq": None,
            "post_calib_lateral_recovery_max_heading_deg": (
                POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG
            ),
            "post_calib_recovery_trigger_waypoint_idx": None,
            "post_calib_recovery_trigger_sample_seq": None,
            "post_calib_recovery_trigger_samples": 0,
            "waypoint_slip_recovery_active": False,
            "waypoint_slip_recovery_retry_count": 0,
            "waypoint_slip_recovery_deadline": None,
            "waypoint_slip_recovery_trigger_gps": None,
            "waypoint_slip_recovery_segment_start": None,
            "waypoint_slip_recovery_segment_direction": None,
            "waypoint_slip_recovery_max_displacement": 0.0,
            "waypoint_slip_recovery_motion_observed": False,
            "waypoint_slip_feedback_missing_count": 0,
            "waypoint_slip_failure_reason": None,
            "traction_loss_since": None,
            "calib_target_heading": None,  # 当前校准目标航向（重试/恢复时复用，保证一致性）
            "calib_resume_target_heading": None,  # 暂停前校准目标，RTK恢复时优先复用
            "calibration_active": False,
            "calib_origin": None,
            "calib_edge_turn_brush_off": False,
            "edge_turn_brush_reverse_hold_pending": False,
            "edge_turn_brush_reverse_hold_active": False,
            "edge_turn_brush_reverse_hold_start_gps": None,
            "edge_turn_brush_reverse_hold_start_time": None,
            "edge_turn_brush_reverse_hold_until_waypoint": None,
            "retreat_enabled": False,
            "retreat_active": False,
            "retreat_phase": RetreatPhase.IDLE,
            "retreat_anchor": None,       # (lon, lat)，撤退前的实际坐标
            "retreat_drive_mode": None,   # FORWARD / BACKWARD
            "retreat_target_heading": None,
            "retreat_resume_pending": False,
            "retreat_escape_start_time": None,
            "retreat_escape_clear_since": None,
            "retreat_escape_attempts": 0,
            "bridge_entry_direction": None,
        }

        # ================== 原有RTKControlNode属性 ==================
        self.rate = self.create_rate(10)  # 10Hz, origin 4
        self.nav_generator: Optional[Generator] = None
        self.nav_running = False
        self.last_wtrtk_time = time.monotonic()
        self._wtrtk_receive_monotonic = None
        self._wtrtk_gap_warn_monotonic = None
        self.last_odom_time = None
        self.odom_linear_velocity_mps = float("nan")
        self.last_io_time = None
        # IO 采样使用独立回调组：只做时间戳/原始状态更新和原始触发即时停车，
        # 完整去抖由10Hz主定时器处理，避免长回调导致假断流。
        self._io_callback_group = MutuallyExclusiveCallbackGroup()
        # 高频 WTRTK 订阅放到独立互斥组，避免与 10Hz 导航定时器共用默认
        # 互斥组时被长时间规划/校准回调阻塞，造成 0.5~1.2s 接收延迟。
        self._wtrtk_callback_group = MutuallyExclusiveCallbackGroup()
        self._io_sample_pending = False
        self._raw_boundary_stop_pending = False
        self._io_gap_reset_requested = False
        self._io_timeout_pending = False
        self._io_timeout_gap_sec = None
        self._io_diag_seq_last = None
        self._io_diag_seq_missing = 0
        self._io_diag_sample_monotonic = None
        self._io_diag_received_monotonic = None
        self._boundary_io_recovery_since = None
        self._rtk_position_loss_since = None
        self._last_dual_fixed_position_xy = None
        self._last_dual_fixed_position_lonlat = None
        self._fallback_candidate = None
        self._fallback_episode = None
        self._fallback_lockout_reason = None
        self._fallback_position_blend = None
        self._fallback_localization_mode = "RTK_TRACKING"
        self._fallback_last_exit_reason = None
        self._fallback_last_heading_error = 0.0
        self._fallback_last_heading_correction_rpm = 0.0
        self.zero_angle_start_time = None
        self.rtk_data_timed_out = False
        self._rtk_recovery_since = None
        self._rtk_recovery_sample_count = 0
        self._rtk_recovery_max_gap = 0.0
        self._rtk_recovery_last_frame_time = None
        self.last_gps_status = -1
        self.last_orientation_status = -1
        self.position_data_valid = False
        self.rtk_solution_ready = False
        self._rtk_quality_loss_since = None
        self._last_rtk_quality_loss_log_time = 0.0
        self._last_rtk_pause_log_time = 0.0
        self._last_rtk_recovery_log_time = 0.0
        self._last_dual_fixed_heading_deg = None
        self._orientation_float_since = None
        self._orientation_float_heading_history = deque()
        self.rtk_orientation_degraded = False
        self._last_orientation_float_log_time = 0.0
        self._calibration_quality_fixed_since = None
        self.rtk_error_code = 0
        self.last_rtk_timeout_log_time = 0.0
        self.last_heading_check_log_time = 0.0
        self.last_heading_diagnostic_log_time = 0.0
        self.heading_abnormal_start_time = None  # 航向角异常开始时间，None表示当前正常
        self.heading_timed_out = False  # 航向角异常导致的超时标志
        self._last_heading_recovery_check = 0.0  # 上次航向恢复检查时间
        self._last_nav_context_publish = 0.0      # 上次 nav_context 发布时间
        self.multi_waypoint_generator = None  # 多点导航生成器
        # 候选围栏路径规划在独立进程执行，避免占用导航定时器和RTK回调。
        self._geofence_planner_executor = None
        # 航向门控恢复可能早于导航生成器初始化路径段。
        self.stanley_path_start = None
        self.stanley_path_direction = None
        self.real_velocity = 0.0  # 当前真实速度 (m/s)
        # All control inputs below are captured from one detector frame.
        self.visual_sample_heading_error_deg = 0.0
        self.visual_sample_lateral_error_m = 0.0
        self.visual_sample_heading_valid = False
        self.visual_sample_lateral_valid = False
        self.visual_sample_heading_confidence = 0.0
        self.visual_sample_lateral_confidence = 0.0
        self.last_visual_sample_time = 0.0
        self._last_visual_heading_correction = 0.0
        self._last_visual_lateral_correction = 0.0
        self._last_stanley_log_time = 0.0
        self._last_nav_heartbeat_log_time = 0.0
        self._last_lateral_warn_time = 0.0

        # ROS2发布器/订阅器
        self.motor_speed_pub = self.create_publisher(Vector3, "/rtk/motor_speed", 10)
        self.motion_command_pub = self.create_publisher(
            RtkMotionCommand, "/rtk/motion_command", 1
        )
        self.visual_path_context_pub = self.create_publisher(
            Vector3, "/rtk/visual_path_context", 10
        )
        self.visual_path_reference_pub = self.create_publisher(
            Vector3, "/rtk/visual_path_reference", 10
        )
        self.nav_state_pub = self.create_publisher(String, "/rtk/nav_state", 10)
        self.keyboard_control_pub = self.create_publisher(String, "/keyboard/control", 10)
        self.geofence_fault_pub = self.create_publisher(
            Int16, "/rtk/geofence_fault_code", 10
        )
        self.geofence_recovery_pub = self.create_publisher(
            Bool, "/rtk/geofence_recovery_ready", 10
        )
        self.geofence_recovery_active_pub = self.create_publisher(
            Bool, "/rtk/geofence_recovery_active", 10
        )
        self.geofence_recovery_complete_pub = self.create_publisher(
            Bool, "/rtk/geofence_recovery_complete", 10
        )
        self.geofence_auto_recovery_request_pub = self.create_publisher(
            String, "/rtk/geofence_auto_recovery_request", 10
        )
        self._nav_state_seq = 0
        self.cleaning_area_pub = self.create_publisher(String, "/rtk/cleaning_area", 10)
        # 路线 ID 使用 TRANSIENT_LOCAL，晚启动的 motor_control/MQTT 也能收到最后一条。
        route_id_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.current_route_pub = self.create_publisher(
            String, "/rtk/current_route_id", route_id_qos
        )
        self.rtk_error_pub = self.create_publisher(Int16, "/rtk/error_status", 10)
        self.imu_heading_pub = self.create_publisher(Float32, "/imu_heading", 10)
        self.heading_stable_pub = self.create_publisher(Bool, "/heading_stable", 10)
        self.velocity_pub = self.create_publisher(Float32, "/rtk/velocity", 10)
        self.car_center_gps_pub = self.create_publisher(NavSatFix, "car_center_gps", 10)
        nav_context_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.nav_context_pub = self.create_publisher(
            String, "/rtk/nav_context", nav_context_qos
        )


        self.control_mode_sub = self.create_subscription(String, "/control/mode", self.mode_callback, 10)
        # self.gps_sub = self.create_subscription(NavSatFix, '/fix', self.gps_callback, 10)
        self.heading_sub = self.create_subscription(
            WTRTK, '/wtrtk_data', self.heading_callback, 10,
            callback_group=self._wtrtk_callback_group,
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )
        self.drive_twist_sub = self.create_subscription(
            TwistStamped, "/motor/drive_twist", self.drive_twist_callback, 1
        )
        self.io_data_rtk_sub = self.create_subscription(
            UInt8, '/io_data', self.io_data_rtk_callback, 10,
            callback_group=self._io_callback_group,
        )
        self.io_data_diagnostics_sub = self.create_subscription(
            Float64MultiArray, '/io_data_diagnostics',
            self.io_data_diagnostics_callback, 10,
            callback_group=self._io_callback_group,
        )
        self.state_sub = self.create_subscription(String, "/motor/state", self.state_callback, 10)
        self.manual_intervention_ack_sub = self.create_subscription(
            String, "/rtk/manual_intervention_ack", self.manual_intervention_ack_callback, 10
        )
        self.route_change_sub = self.create_subscription(String, "/rtk/route_change", self.route_change_callback, 10)
        self.skip_area_sub = self.create_subscription(String, "/rtk/skip_to_area", self.skip_to_area_callback, 10)
        self.resume_progress_sub = self.create_subscription(
            String, "/rtk/resume_progress", self.resume_progress_callback, 10
        )

        # 定时器（10Hz驱动导航逻辑）
        self.rtk_nav_timer = self.create_timer(0.1, self.rtk_timer_callback)

        # 加载航点
        self.load_rtk_path()
        # 加载初始路径文件
        self.load_waypoints_from_file(self.rtk_path_file)
        self.load_geofence_sidecar(self.geofence_path)
        # 识别异常退出并恢复进度；正常启动保持默认路线。
        self._restore_after_abnormal_restart()
        self._write_active_marker()

    def _progress_route_id(self) -> str:
        return os.path.splitext(os.path.basename(self.rtk_path_file))[0]

    def _progress_payload(self) -> Optional[dict]:
        """Build the persisted route/waypoint snapshot shared by RESUME and restart recovery."""
        if not self.rtk_path_file or not self.waypoints:
            return None
        index = int(self.current_waypoint_idx)
        target = (
            self.waypoints[index]
            if 0 <= index < len(self.waypoints)
            else self.nav_context.get("target_waypoint")
        )
        return {
            "version": 1,
            "route_id": self._progress_route_id(),
            "route_path": os.path.abspath(self.rtk_path_file),
            "waypoint_idx": index,
            "area": self.get_cleaning_area_for_waypoint(),
            "nav_state": str(self.nav_context.get("nav_state", NavState.IDLE)),
            "target_waypoint": list(target) if target is not None else None,
            "updated_at": time.strftime(
                "%Y-%m-%dT%H:%M:%S+08:00",
                time.gmtime(time.time() + 8 * 3600),
            ),
        }

    def _persist_progress(self) -> None:
        """Persist the RESUME snapshot and the active-run marker together."""
        payload = self._progress_payload()
        if payload is None:
            return
        try:
            save_progress(self.progress_path, payload)
        except (OSError, ValueError, TypeError) as exc:
            self.get_logger().error(f"[RTK进度] 保存失败: {exc}")
        self._write_active_marker(payload)

    def _write_active_marker(self, payload: Optional[dict] = None) -> None:
        """Write the active-run marker; its mtime is refreshed periodically."""
        if not getattr(self, "restore_progress_on_abnormal_restart", False):
            # 自动恢复已关闭：不再写活动标记，避免留下永不读取的文件。
            return
        marker_path = getattr(self, "active_marker_path", None)
        if not marker_path:
            return
        if payload is None:
            payload = self._progress_payload()
        if payload is None:
            return
        try:
            save_progress(marker_path, payload)
        except (OSError, ValueError, TypeError) as exc:
            self.get_logger().error(f"[RTK重启] 活动标记写入失败: {exc}")

    def _touch_active_marker(self) -> None:
        """Refresh marker mtime so an abnormal exit can be recognized on restart."""
        self._last_active_marker_refresh = time.monotonic()
        marker_path = getattr(self, "active_marker_path", None)
        if not marker_path:
            return
        try:
            if os.path.exists(marker_path):
                os.utime(marker_path, None)
            else:
                self._write_active_marker()
        except OSError as exc:
            self.get_logger().warn(f"[RTK重启] 活动标记刷新失败: {exc}")

    def remove_active_marker(self) -> None:
        """Remove the marker on clean shutdown so the next start is treated as normal."""
        marker_path = getattr(self, "active_marker_path", None)
        if not marker_path:
            return
        try:
            if os.path.exists(marker_path):
                os.unlink(marker_path)
                self.get_logger().info(f"[RTK重启] 已删除活动标记: {marker_path}")
        except OSError as exc:
            self.get_logger().warn(f"[RTK重启] 删除活动标记失败: {exc}")

    def _clear_progress_snapshot(self) -> None:
        try:
            if os.path.exists(self.progress_path):
                os.unlink(self.progress_path)
                self.get_logger().info(f"[RTK进度] 已清除快照: {self.progress_path}")
        except OSError as exc:
            self.get_logger().error(f"[RTK进度] 清除快照失败: {exc}")

    def resume_progress_callback(self, msg: String) -> None:
        """Restore a saved route/waypoint without starting the motors."""
        if self.last_state not in ("DISABLE", "ENABLE"):
            self.get_logger().warn(
                f"[RTK进度] 当前电机状态={self.last_state or '未知'}，"
                "仅允许DISABLE或ENABLE状态恢复，拒绝RESUME"
            )
            return
        if (
            self.current_control_mode == ControlMode.AUTO_CLEANING
            or self.last_state == ControlMode.AUTO_CLEANING
            or bool(getattr(self, "is_in_bin_process", False))
        ):
            self.get_logger().warn("[RTK进度] AUTO_CLEANING运行中拒绝RESUME")
            return
        if self.waiting_for_next_unloading:
            self.get_logger().warn("[RTK进度] 当前路线已完成，拒绝恢复")
            return
        snapshot = load_progress(self.progress_path)
        if snapshot is None:
            self.get_logger().warn("[RTK进度] 没有可恢复的有效快照")
            return
        if not self._apply_progress_snapshot(snapshot):
            return
        self.get_logger().info("[RTK进度] 已恢复路线和航点，等待ENABLE和AUTO_CLEANING")

    def _apply_progress_snapshot(self, snapshot: dict) -> bool:
        """Apply a route/waypoint snapshot and rejoin the saved target from here."""
        route_path = os.path.abspath(snapshot["route_path"])
        if not os.path.isfile(route_path):
            self.get_logger().error(f"[RTK进度] 路线文件不存在，拒绝恢复: {route_path}")
            return False
        fence_path = os.path.splitext(route_path)[0] + ".fence.json"
        if self.enable_geofence and not os.path.isfile(fence_path):
            self.get_logger().error(f"[RTK进度] 围栏文件不存在，拒绝恢复: {fence_path}")
            return False
        if os.path.abspath(self.rtk_path_file) != route_path:
            self.pending_next_path_file = None
            self.waiting_for_next_unloading = False
            self.cross_file_last_waypoint = None
            self.rtk_path_file = route_path
            if not self.load_waypoints_from_file(route_path):
                self.get_logger().error("[RTK进度] 恢复路线加载失败")
                return False
            self.publish_current_route_id()
        index = int(snapshot["waypoint_idx"])
        if not 0 <= index < len(self.waypoints):
            self.get_logger().error(
                f"[RTK进度] 航点索引越界，拒绝恢复: {index}/{len(self.waypoints)}"
            )
            return False
        self.current_waypoint_idx = index
        self.stanley_path_start = None
        self.stanley_path_direction = None
        self.last_waypoint_cache = self.waypoints[index - 1] if index > 0 else None
        self.nav_context["target_waypoint"] = self.waypoints[index]
        self.nav_context["waypoint_effective_heading"] = None
        saved_state = snapshot.get("nav_state", "unknown")
        # 快照阶段只用于诊断；重启后无法安全恢复生成器或进行中的转向，
        # 统一按当前目标航点重新规划。
        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pre_pause_state"] = None
        self.nav_context["pause_reason"] = None
        self.nav_context["manual_intervention_seen"] = False
        self._reset_waypoint_tracking()
        # 逐航点恢复态（force_bearing 对准计数、越点/打滑恢复、桥架倒车
        # 方向）属于上一段行驶的瞬时状态，不能跨人工暂停或进程重启复用：
        # 2026-12-11 现场 RESUME 后立刻以 force_bearing_limit_cycle 暂停，
        # 且桥架入口保留了旧的 BACKWARD，与恢复后的车头方向冲突。
        self.nav_context["bridge_entry_direction"] = None
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.check_and_control_brush()
        self.nav_context["brush_active"] = self.brush_active
        self.publish_nav_state(self.nav_context["nav_state"])
        self.update_cleaning_area(force=True)
        self.get_logger().info(
            f"[RTK进度] 已恢复路线{snapshot['route_id']}，快照阶段={saved_state}，"
            f"当前目标航点={index}/{len(self.waypoints)}，将从当前位置重新规划"
        )
        self._persist_progress()
        return True

    def _disable_waypoints_for_manual_recovery(self) -> None:
        """Block AUTO motion when an abnormal restart snapshot cannot be restored."""
        self.waypoints = []
        self.waypoint_areas = []
        self.current_waypoint_idx = 0
        self.nav_context["nav_state"] = NavState.IDLE
        self.nav_context["target_waypoint"] = None
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.publish_nav_state(NavState.IDLE)
        self.get_logger().error(
            "[RTK重启] 无法恢复异常退出前的路线/航点，已清空航点；"
            "请检查路线、围栏和快照后重启服务"
        )

    def _restore_after_abnormal_restart(self) -> None:
        """Restore the active route when the previous process did not exit cleanly."""
        marker_path = getattr(self, "active_marker_path", None)
        if not marker_path:
            return
        if not getattr(self, "restore_progress_on_abnormal_restart", False):
            # 默认关闭自动恢复：无论上次是否干净退出，都保持默认路线，
            # 续点只走人工 RESUME（读 .rtk_nav_progress.json）。这里顺手
            # 清掉残留标记，避免留下一个永远不再读取的文件。
            if os.path.exists(marker_path):
                try:
                    os.unlink(marker_path)
                except OSError as exc:
                    self.get_logger().warn(f"[RTK重启] 清理残留活动标记失败: {exc}")
                self.get_logger().info(
                    "[RTK重启] 已禁用异常退出自动恢复：保持默认路线；"
                    "如需从上次航点继续，请手动下发RESUME"
                )
            return
        try:
            age = time.time() - os.path.getmtime(marker_path)
        except OSError:
            return
        if (
            age < -STARTUP_RESTORE_CLOCK_TOLERANCE_SEC
            or age > STARTUP_RESTORE_MAX_AGE_SEC
        ):
            try:
                os.unlink(marker_path)
            except OSError as exc:
                self.get_logger().warn(f"[RTK重启] 清理过期活动标记失败: {exc}")
            return
        age = max(0.0, age)
        snapshot = load_progress(marker_path)
        try:
            os.unlink(marker_path)
        except OSError as exc:
            self.get_logger().warn(f"[RTK重启] 清理旧活动标记失败: {exc}")
        if snapshot is None or not self._apply_progress_snapshot(snapshot):
            self.get_logger().error(
                f"[RTK重启] 检测到异常退出（{age:.1f}s前），但快照无效"
            )
            self._disable_waypoints_for_manual_recovery()
            return
        self.get_logger().warn(
            f"[RTK重启] 检测到异常退出（{age:.1f}s前），已恢复异常退出前的路线和航点"
        )
    

    # def load_waypoints_from_file(self, file_path: str) -> bool:
    #     """从文件加载航点数据（新增跨文件缓存逻辑）"""
    #     try:
    #         # 核心：加载新文件前，保存当前文件的最后一个航点到跨文件缓存
    #         if self.waypoints:  # 若当前有已加载的航点（即切换文件场景）
    #             self.cross_file_last_waypoint = self.waypoints[-1]  # 保存最后一个航点
    #             self.get_logger().info(f"[跨文件缓存] 保存上一个文件最后一个航点：{self.cross_file_last_waypoint}")
            
    #         # 重置当前文件航点数据（原有逻辑保留）
    #         self.waypoints = []
    #         self.current_waypoint_idx = 0
            
    #         with open(file_path, 'r', encoding='utf-8') as f:
    #             lines = f.readlines()[1:]  # 跳过表头
    #             for line in lines:
    #                 line = line.strip()
    #                 if not line or line.startswith('#'):
    #                     continue
    #                 seq, lon, lat, heading_deg = line.split(',')
    #                 self.waypoints.append((float(lon), float(lat), float(heading_deg)))
            
    #         # 初始化当前文件的上一个航点缓存（原有逻辑优化）
    #         if self.waypoints:
    #             self.last_waypoint_cache = self.waypoints[0]
    #             self.get_logger().info(f"[当前文件缓存] 首次加载初始化：上一个航点为{self.waypoints[0]}")
    #         else:
    #             self.last_waypoint_cache = None
    #             self.cross_file_last_waypoint = None
    #             self.get_logger().warn("[RTKNav] 未加载到有效航点，缓存重置")
            
    #         # 原有日志和返回逻辑保留
    #         self.get_logger().info(f"[RTKNav] 成功加载路径文件: {file_path}, 共 {len(self.waypoints)} 个航点")
    #         self.rtk_path_file = file_path  # 更新当前路径文件
    #         return True
            
    #     except Exception as e:
    #         self.get_logger().error(f"[RTKNav] 加载路径文件失败: {e}")
    #         return False
    def load_waypoints_from_file(self, file_path: str) -> bool:
        """从文件加载航点数据（正确顺序：先区分场景，再执行缓存逻辑）"""
        try:
            self.path_dir = os.path.dirname(os.path.abspath(file_path))
            self.progress_path = os.path.join(self.path_dir, ".rtk_nav_progress.json")
            # ================== 第一步：先区分「首次加载」和「文件切换」==================
            # 定义首次加载的判断条件：程序启动后第一次加载文件（用一个标记位控制）
            if not hasattr(self, 'is_first_file_load'):
                self.is_first_file_load = True  # 首次进入时初始化标记位
            
            # ================== 第二步：仅文件切换时，执行缓存逻辑==================
            if not self.is_first_file_load and self.waypoints:
                # 只有「文件切换」（非首次加载），才保存上一文件最后一个航点
                self.cross_file_last_waypoint = self.waypoints[-1]
                self.get_logger().info(f"[跨文件缓存] 保存上一个文件最后一个航点：{self.cross_file_last_waypoint}")
            else:
                # 首次加载：强制重置 cross_file_last_waypoint 为 None
                self.cross_file_last_waypoint = None
                self.get_logger().info(f"[首次加载] 不执行跨文件缓存，cross_file_last_waypoint 置空")
            
            # ================== 第三步：重置当前文件航点数据（原有逻辑）==================
            self.waypoints = []
            self.waypoint_areas = []
            self.current_waypoint_idx = 0
            self.return_to_loading_added = False
            self.brush_start_indices.clear()
            self.brush_stop_indices.clear()
            self.brush_active = False
            self.edge_turn_brush_area_modes = {}
            self.post_calib_lateral_recovery_trigger_areas = {}
            self.ultrasonic_suppression_areas = set()
            self._reset_ultrasonic_suppression_runtime()
            current_area = ""
            
            with open(file_path, 'r', encoding='utf-8') as f:
                lines = f.readlines()[1:]  # 跳过表头
                for line in lines:
                    line = line.strip()
                    if not line:
                        continue
                    
                    # 检查是否为注释行（包含#）
                    if line.startswith('#'):
                        if line.startswith('#@ultrasonic_suppression='):
                            metadata = line.split('=', 1)[1].strip()
                            try:
                                suppression = json.loads(metadata)
                                areas = suppression.get('areas', [])
                                if isinstance(areas, list):
                                    self.ultrasonic_suppression_areas = {
                                        str(name).strip() for name in areas
                                        if str(name).strip()
                                    }
                                self.get_logger().info(
                                    f"[RTKNav] 已加载区域超声波屏蔽配置: "
                                    f"areas={sorted(self.ultrasonic_suppression_areas)}"
                                )
                            except (ValueError, TypeError, json.JSONDecodeError) as exc:
                                self.get_logger().error(
                                    f"[RTKNav] 区域超声波屏蔽元数据无效: {exc}"
                                )
                            continue
                        if line.startswith('#@edge_turn_brush='):
                            metadata = line.split('=', 1)[1].strip()
                            try:
                                edge_turn_config = json.loads(metadata)
                                if not isinstance(edge_turn_config, dict):
                                    raise ValueError("元数据必须是对象")
                                areas_config = edge_turn_config.get('areas', {})
                                if not isinstance(areas_config, dict):
                                    raise ValueError("areas 必须是对象")
                                parsed_modes = {}
                                for name, raw_mode in areas_config.items():
                                    mode = str(raw_mode).strip().lower()
                                    if mode == "reverse":
                                        parsed_modes[str(name).strip()] = mode
                                    elif mode != "off":
                                        raise ValueError(
                                            f"区域{name!r}的模式{raw_mode!r}无效"
                                        )
                                self.edge_turn_brush_area_modes.update(
                                    parsed_modes
                                )
                                self.get_logger().info(
                                    f"[RTKNav] 已加载区域边缘转向滚刷策略: "
                                    f"{sorted(parsed_modes)}"
                                )
                            except (ValueError, TypeError, json.JSONDecodeError) as exc:
                                self.get_logger().error(
                                    f"[RTKNav] 边缘转向滚刷元数据无效: {exc}"
                                )
                            continue
                        if line.startswith(
                            '#@post_calib_lateral_recovery_trigger_m='
                        ):
                            metadata = line.split('=', 1)[1].strip()
                            try:
                                parsed_triggers = (
                                    self._parse_post_calib_trigger_metadata(
                                        metadata
                                    )
                                )
                                self.post_calib_lateral_recovery_trigger_areas.update(
                                    parsed_triggers
                                )
                                self.get_logger().info(
                                    f"[RTKNav] 已加载区域校准后回线阈值: "
                                    f"{parsed_triggers}"
                                )
                            except (
                                ValueError,
                                TypeError,
                                json.JSONDecodeError,
                            ) as exc:
                                self.get_logger().error(
                                    f"[RTKNav] 校准后回线阈值元数据无效: {exc}"
                                )
                            continue
                        comment = line[1:].strip().lower()
                        if 'start' in comment:
                            start_idx = len(self.waypoints)
                            self.brush_start_indices.append(start_idx)
                            self.get_logger().info(f"[RTKNav] 检测到#start标记，滚刷将在航点{start_idx}开启")
                            if start_idx == 0:
                                self.brush_active = True
                        elif 'stop' in comment:
                            stop_idx = len(self.waypoints)
                            self.brush_stop_indices.append(stop_idx)
                            self.get_logger().info(f"[RTKNav] 检测到#stop标记，滚刷将在航点{stop_idx}关闭")
                        if comment:
                            current_area = line[1:].strip()
                        continue
                    
                    parts = line.split(',')
                    if len(parts) < 4:
                        self.get_logger().warn(f"[RTKNav] 航点行格式错误，跳过: {line}")
                        continue
                    
                    seq, raw_lon, raw_lat, raw_heading = parts[0], parts[1], parts[2], parts[3]
                    self.waypoints.append((float(raw_lon), float(raw_lat), float(raw_heading)))
                    self.waypoint_areas.append(current_area)
                    # # 核心修改：对当前航点应用出仓点偏移修正
                    # # 核心修复：强制转换为浮点数（之前未转换，导致字符串类型）
                    # raw_lon = float(raw_lon.strip())
                    # raw_lat = float(raw_lat.strip())
                    # raw_heading = float(raw_heading.strip())
                    # corrected_lon, corrected_lat, corrected_heading = self.correct_waypoint_by_offset(
                    #     raw_lon, raw_lat, raw_heading
                    # )
                    
                    # # 替换原有逻辑：添加修正后的航点
                    # self.waypoints.append((corrected_lon, corrected_lat, corrected_heading))
            
            # 验证航点有效性
            if not self.waypoints:
                self.last_waypoint_cache = None
                self.cross_file_last_waypoint = None
                self.get_logger().warn("[RTKNav] 未加载到有效航点，缓存重置")
                return False
            
            first_waypoint = self.waypoints[0]
            self.get_logger().info(f"[当前文件航点验证] 第一个航点已加载：{first_waypoint}（总航点数：{len(self.waypoints)}）")
            
            # ================== 第四步：初始化 last_waypoint_cache（基于场景）==================
            if self.cross_file_last_waypoint is not None:
                # 场景1：文件切换 - 参考上一文件最后一个航点
                self.last_waypoint_cache = self.cross_file_last_waypoint
                self.get_logger().info(f"[当前文件缓存] 跨文件衔接：当前第一个航点[{first_waypoint}] 的前置参考航点为[{self.cross_file_last_waypoint}]")
                self.cross_file_last_waypoint = None  # 清空缓存，防止重复使用
            else:
                # 场景2：首次加载 - 参考当前文件第一个航点自身
                self.last_waypoint_cache = first_waypoint
                self.get_logger().info(f"[当前文件缓存] 首次加载初始化：当前第一个航点[{first_waypoint}] 作为初始参考航点")
            
            # ================== 第五步：更新标记位（首次加载后改为 False）==================
            self.is_first_file_load = False
            
            # 原有日志和返回逻辑
            self.get_logger().info(f"[RTKNav] 成功加载路径文件: {file_path}, 共 {len(self.waypoints)} 个航点（第一个航点已就绪）")
            self.rtk_path_file = file_path
            self.geofence_path = os.path.splitext(file_path)[0] + ".fence.json"
            self.load_geofence_sidecar(self.geofence_path)
            self.update_cleaning_area(force=True)
            return True
            
        except Exception as e:
            self.get_logger().error(f"[RTKNav] 加载路径文件失败: {e}")
            return False

    def load_geofence_sidecar(self, path: str) -> bool:
        """Load the legacy dense planner's fence sidecar for the active route."""
        if not self.enable_geofence:
            self.geofence_payload = None
            self.geofence_entry_payload = None
            self.geofence_entry_pending = True
            self.geofence_outside_count = 0
            self.geofence_last_checked_sequence = None
            self.geofence_latched = False
            self._clear_geofence_path_retry()
            self._reset_geofence_auto_recovery_budget()
            return True
        self.publish_geofence_recovery_ready(False)
        self.geofence_entry_payload = None
        self.geofence_entry_pending = True
        try:
            self.geofence_payload = load_geofence_payload(path)
            self._load_common_entry_area()
            self._append_loading_bridges_to_geofence()
            self.geofence_outside_count = 0
            self.geofence_last_checked_sequence = None
            self.geofence_latched = False
            self._clear_geofence_path_retry()
            self._reset_geofence_auto_recovery_budget()
            self.get_logger().info(
                f"[电子围栏] 已加载 {path}: "
                f"areas={len(self.geofence_payload.get('areas', []))}, "
                f"bridges={len(self.geofence_payload.get('bridges', []))}"
            )
            return True
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self.geofence_payload = None
            self.geofence_last_checked_sequence = None
            self._clear_geofence_path_retry()
            self.get_logger().error(f"[电子围栏] 加载失败，自动清扫将被锁定: {exc}")
            return False

    def _load_common_entry_area(self) -> None:
        """Load the pre-surveyed common route-entry area for initial navigation."""
        configured_path = self.geofence_entry_area_path
        if configured_path:
            entry_path = configured_path
            if not os.path.isfile(entry_path):
                raise OSError(f"公共接入区域文件不存在: {entry_path}")
        else:
            entry_path = os.path.join(
                os.path.dirname(self.geofence_path),
                "common_entry_area.fence.json",
            )
            ensure_generated(output_path=entry_path)
            if not os.path.isfile(entry_path):
                return

        entry_payload = load_geofence_payload(entry_path)
        route_zone = self.geofence_payload.get("utm_zone")
        entry_zone = entry_payload.get("utm_zone")
        if not route_zone or not entry_zone or list(route_zone) != list(entry_zone):
            raise ValueError(
                f"公共接入区域UTM分带不一致: route={route_zone}, entry={entry_zone}"
            )
        entry_areas = entry_payload.get("areas", [])
        if not isinstance(entry_areas, list) or not entry_areas:
            raise ValueError("公共接入区域文件必须包含非空 areas")
        for area in entry_areas:
            validate_convex_polygon(area.get("boundary_utm", []))
        entry_bridges = entry_payload.get("bridges", [])
        if not isinstance(entry_bridges, list):
            raise ValueError("公共接入区域 bridges 必须为列表")
        self.geofence_entry_payload = {
            "areas": entry_areas,
            "bridges": entry_bridges,
        }
        self.get_logger().info(
            f"[电子围栏] 已合并公共接入区域: {entry_path}, "
            f"areas={len(entry_areas)}, bridges={len(entry_bridges)}"
        )

    @staticmethod
    def _build_initial_approach_payload(route_payload: dict, entry_payload: dict) -> dict:
        approach_payload = dict(route_payload)
        if entry_payload:
            approach_payload["areas"] = [
                *approach_payload.get("areas", []),
                *entry_payload.get("areas", []),
            ]
            approach_payload["bridges"] = [
                *approach_payload.get("bridges", []),
                *entry_payload.get("bridges", []),
            ]
        return approach_payload

    def _append_loading_bridges_to_geofence(self) -> None:
        """Add narrow route-end/loading corridors to the loaded fence payload."""
        if not self.geofence_payload or len(self.waypoints) < 1:
            return
        if self.loading_waypoint is None:
            return
        approach_waypoint = getattr(
            self, "loading_approach_waypoint", None
        ) or self.loading_waypoint
        zone = self.geofence_payload.get("utm_zone")
        if not isinstance(zone, (list, tuple)) or len(zone) != 2:
            return
        radius = float(self.geofence_payload.get(
            "bridge_expansion_radius_m",
            self.geofence_payload.get("expansion_radius_m", 0.2),
        ))
        pad_radius = float(self.geofence_payload.get(
            "bridge_turn_pad_radius_m", 0.0
        ) or 0.0)
        first = self.waypoints[0]
        last = self.waypoints[-1]
        loading_e, loading_n = self.latlon_to_utm(
            self.loading_waypoint[1], self.loading_waypoint[0]
        )
        approach_e, approach_n = self.latlon_to_utm(
            approach_waypoint[1], approach_waypoint[0]
        )
        bridges = self.geofence_payload.setdefault("bridges", [])
        first_e, first_n = self.latlon_to_utm(first[1], first[0])
        last_e, last_n = self.latlon_to_utm(last[1], last[0])
        endpoint_pairs = (
            ("loading_to_route_start", [[loading_e, loading_n], [first_e, first_n]]),
            ("route_end_to_loading", [[last_e, last_n], [approach_e, approach_n]]),
        )
        if not getattr(self, "auto_cleaning_finish_to_loading", True):
            endpoint_pairs = endpoint_pairs[:1]
        for name, centerline in endpoint_pairs:
            if any(bridge.get("name") == name for bridge in bridges):
                continue
            if centerline[0] == centerline[1]:
                continue
            bridges.append({
                "name": name,
                "from_area": "route_endpoint",
                "to_area": "route_endpoint",
                "centerline_utm": centerline,
                "turn_pad_radius_m": pad_radius,
                "turn_pads_utm": (
                    [list(centerline[0]), list(centerline[-1])]
                    if pad_radius > 0.0 else []
                ),
                "corridors_utm": [
                    [list(point) for point in corridor]
                    for corridor in build_polyline_corridor(centerline, radius)
                ],
            })

    def publish_geofence_recovery_ready(self, ready: bool) -> None:
        """Publish whether a latched fence stop has been manually recovered."""
        ready = bool(ready)
        if ready == self.geofence_recovery_ready:
            return
        self.geofence_recovery_ready = ready
        msg = Bool()
        msg.data = ready
        self.geofence_recovery_pub.publish(msg)

    def _update_geofence_recovery_ready(self) -> None:
        """Report inside-fence readiness while the robot remains in HOLD."""
        ready = bool(
            self.geofence_latched
            and self.geofence_payload is not None
            and self.rtk_solution_ready
            and self._position_sample_trusted
            and self._fallback_age(time.monotonic(), self._position_trusted_time) <= 0.5
            and self.check_geofence_position()
        )
        self.publish_geofence_recovery_ready(ready)

    def check_geofence_position(self) -> bool:
        """Check the current car-center position against the sidecar geometry."""
        if self.geofence_payload is None:
            return False
        if not self.current_gps or len(self.current_gps) < 2:
            return False
        lon, lat = self.current_gps
        if not (math.isfinite(lon) and math.isfinite(lat)):
            return False
        point = self.latlon_to_utm(lat, lon)
        return bool(self.geofence_payload and point_allowed_by_payload(
            point, self.geofence_payload
        )) or bool(
            self.geofence_entry_pending and self.geofence_entry_payload
            and point_allowed_by_payload(point, self.geofence_entry_payload)
        )

    def _geofence_position_inside_allowed_region(self) -> bool:
        """Return whether the latest trusted car-center sample is inside the fence."""
        try:
            return bool(
                self.enable_geofence
                and self.geofence_payload is not None
                and self.current_gps
                and self._position_sample_trusted
                and self.check_geofence_position()
            )
        except (AttributeError, TypeError, ValueError, OverflowError):
            return False

    def _geofence_position_inside_recovery_clearance(self) -> bool:
        """当前位置是否已在允许区域内并满足回边目标余量。

        满足时移动车辆不会产生回边效果，自动回边只剩原地确认，不能用来
        解决路径越界问题。
        """
        if self.geofence_payload is None or not self.current_gps:
            return False
        lon, lat = self.current_gps[:2]
        if not (math.isfinite(lon) and math.isfinite(lat)):
            return False
        point = self.latlon_to_utm(lat, lon)
        clearance = self.geofence_recovery_target_clearance_m
        entry_inside = (
            self.geofence_entry_pending
            and self.geofence_entry_payload is not None
            and point_allowed_with_clearance(
                point, self.geofence_entry_payload, clearance
            )
        )
        bridge_inside = self._point_in_bridge_corridor(
            point, self.geofence_payload, BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M
        )
        return bool(
            point_allowed_with_clearance(
                point, self.geofence_payload, clearance
            )
            or entry_inside
            or bridge_inside
        )

    def enforce_geofence(self) -> bool:
        """Return True when navigation must remain stopped by the geofence."""
        if not self.enable_geofence:
            return False
        if self.geofence_latched:
            self.publish_stop_speed()
            return True
        if self.geofence_payload is None:
            self.trip_geofence_stop("sidecar_missing")
            return True
        if not self.rtk_solution_ready or not self.current_gps:
            return False
        if not self._position_sample_trusted:
            self.publish_stop_speed()
            return True
        if self.check_geofence_position():
            self.geofence_outside_count = 0
            self.geofence_last_checked_sequence = self.gps_update_sequence
            return False
        self.publish_stop_speed()
        if self.geofence_last_checked_sequence == self.gps_update_sequence:
            return True
        self.geofence_last_checked_sequence = self.gps_update_sequence
        self.geofence_outside_count += 1
        self.get_logger().warn(
            f"[电子围栏] 新可信定位在允许区域外："
            f"sample={self.gps_update_sequence}, "
            f"outside={self.geofence_outside_count}/{self.geofence_confirm_frames}, "
            f"car_center=({self.current_gps[0]:.8f},{self.current_gps[1]:.8f})，先停车复核"
        )
        if self.geofence_outside_count >= self.geofence_confirm_frames:
            self.trip_geofence_stop("outside_allowed_region")
            return True
        return True

    def _clear_geofence_path_retry(self) -> None:
        self.nav_context["geofence_path_retry_count"] = 0
        self.nav_context["geofence_path_retry_until"] = 0.0
        self.nav_context["geofence_path_blocked_reason"] = None
        self.nav_context["geofence_path_blocked_terminal"] = False
        self.nav_context["geofence_path_blocked_geometry_key"] = None
        self.nav_context["geofence_path_blocked_wait_log_time"] = 0.0

    def _clear_geofence_path_blocked_terminal(self) -> None:
        """Clear the terminal blocked-path state and resume the paused segment."""
        self.nav_context["geofence_path_blocked_terminal"] = False
        self.nav_context["geofence_path_retry_count"] = 0
        self.nav_context["geofence_path_blocked_reason"] = None
        self.nav_context["geofence_path_blocked_geometry_key"] = None
        self.nav_context["geofence_path_blocked_wait_log_time"] = 0.0
        if self.nav_context.get("pause_reason") == GEOFENCE_PATH_BLOCKED_PAUSE_REASON:
            self.nav_context["nav_state"] = (
                self.nav_context.get("pre_pause_state") or NavState.WAYPOINT_MOVE
            )
            self.nav_context["pause_reason"] = None
            self.nav_context["pre_pause_state"] = None
            self.multi_waypoint_generator = None
            self.nav_running = False

    def _geofence_blocked_geometry_key(self):
        """Build a coarse key for the paused recovery geometry.

        原地校准或 RTK 抖动引起的小位移不应改变该 key；只有人工移动、
        航点变化、路线/围栏更新等真实条件变化后才允许重新规划。
        """
        target = self.nav_context.get("target_waypoint")
        current_gps = getattr(self, "current_gps", None)
        if current_gps is None or target is None:
            return None
        try:
            start = self.latlon_to_utm(current_gps[1], current_gps[0])
            # nav_context 的航点为 (lon, lat, heading)。
            goal = self.latlon_to_utm(target[1], target[0])
        except (TypeError, ValueError, IndexError, OverflowError):
            return None
        tolerance = GEOFENCE_PATH_BLOCKED_GEOMETRY_TOLERANCE_M

        def quantize(value):
            return round(float(value) / tolerance)

        payload = self.geofence_payload or {}
        return (
            os.path.abspath(str(getattr(self, "rtk_path_file", "") or "")),
            id(self.geofence_payload),
            int(payload.get("version", 0)),
            int(getattr(self, "current_waypoint_idx", -1)),
            quantize(start[0]),
            quantize(start[1]),
            quantize(goal[0]),
            quantize(goal[1]),
        )

    def _reset_geofence_auto_recovery_budget(self) -> None:
        """Start a fresh automatic fence-recovery episode."""
        self.nav_context["geofence_auto_recovery_attempts"] = 0
        self.nav_context["geofence_auto_recovery_pending"] = False
        self.nav_context["geofence_auto_recovery_stop_issued"] = False
        self.nav_context["geofence_auto_recovery_due"] = 0.0
        self.nav_context["geofence_auto_recovery_reason"] = None
        self.nav_context["geofence_auto_recovery_started"] = None
        self.nav_context["geofence_auto_recovery_progress_origin"] = None
        self.nav_context["geofence_auto_recovery_progress_sequence"] = None
        self.nav_context["geofence_auto_recovery_request_sent"] = False
        self.nav_context["geofence_auto_recovery_request_last_sent"] = 0.0
        self.nav_context["geofence_auto_recovery_exhausted_logged"] = False
        self.nav_context["geofence_auto_recovery_terminal"] = False

    def _schedule_geofence_auto_recovery(
        self, reason: str, now: Optional[float] = None
    ) -> bool:
        """Queue a bounded AUTO re-entry after a latched geofence stop."""
        if not self.geofence_latched:
            return False
        if self.nav_context.get("geofence_auto_recovery_terminal", False):
            return False
        attempts = int(self.nav_context.get("geofence_auto_recovery_attempts", 0))
        if attempts >= GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS:
            self.nav_context["geofence_auto_recovery_pending"] = False
            self.nav_context["geofence_auto_recovery_terminal"] = True
            self.nav_context["geofence_auto_resume_allowed"] = False
            if not self.nav_context.get(
                "geofence_auto_recovery_exhausted_logged", False
            ):
                self.nav_context["geofence_auto_recovery_exhausted_logged"] = True
                # 第3次请求可能仍在途，必须再发一次HOLD取消它，避免耗尽
                # 日志之后又执行一轮门控/回边。
                hold_msg = String()
                hold_msg.data = "h"
                self.keyboard_control_pub.publish(hold_msg)
                self.publish_stop_speed()
                self.get_logger().error(
                    "[电子围栏] 自动恢复次数已耗尽，保持HOLD等待人工处理"
                )
            return False
        self.nav_context["geofence_auto_recovery_exhausted_logged"] = False
        if self.geofence_payload is None or not self.waypoints:
            self.get_logger().error(
                "[电子围栏] 缺少有效围栏或航点，不能自动启动回边"
            )
            return False
        if self.nav_context.get("geofence_auto_recovery_pending", False):
            return True
        current_time = time.monotonic() if now is None else float(now)
        if self.nav_context.get("geofence_auto_recovery_started") is None:
            self.nav_context["geofence_auto_recovery_started"] = current_time
        self.nav_context["geofence_auto_recovery_pending"] = True
        self.nav_context["geofence_auto_recovery_due"] = (
            current_time + GEOFENCE_AUTO_RECOVERY_DELAY_SEC
        )
        self.nav_context["geofence_auto_recovery_reason"] = reason
        self.get_logger().warn(
            f"[电子围栏] 已锁存，准备自动重新进入AUTO执行第{attempts + 1}次回边"
        )
        return True

    def _geofence_recovery_target_clearance(self) -> float:
        """Increase inward recovery clearance after each automatic retry."""
        attempts = max(
            0, int(self.nav_context.get("geofence_auto_recovery_attempts", 0))
        )
        return max(
            self.geofence_recovery_target_clearance_m,
            self.geofence_recovery_target_clearance_m
            + attempts * self.geofence_recovery_clearance_m,
        )

    def _geofence_recovery_safety_payload(self) -> dict:
        """Union of the route fence and the common entry area for recovery."""
        payload = self.geofence_payload or {}
        entry_areas = (
            (self.geofence_entry_payload or {}).get("areas", [])
            if self.geofence_entry_pending else []
        )
        return {
            "areas": [*payload.get("areas", []), *entry_areas],
            "bridges": payload.get("bridges", []),
            "expansion_radius_m": payload.get("expansion_radius_m", 0.0),
            "bridge_expansion_radius_m": payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
            "bridge_turn_pad_radius_m": payload.get(
                "bridge_turn_pad_radius_m", 0.0
            ),
        }

    def _point_in_bridge_corridor(self, point, payload, clearance_m=0.0) -> bool:
        """Return True when the point lies inside a surveyed bridge corridor."""
        if not payload:
            return False
        bridges = payload.get("bridges", [])
        if not bridges:
            return False
        bridge_payload = {
            "areas": [],
            "bridges": bridges,
            "expansion_radius_m": payload.get("expansion_radius_m", 0.0),
            "bridge_expansion_radius_m": payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
            "bridge_turn_pad_radius_m": payload.get(
                "bridge_turn_pad_radius_m", 0.0
            ),
        }
        if clearance_m > 0.0:
            return point_allowed_with_clearance(
                point, bridge_payload, clearance_m
            )
        return point_allowed_by_payload(point, bridge_payload)

    def _bridge_only_payload(self) -> Optional[dict]:
        """Return a payload containing only surveyed bridge corridors."""
        payload = self.geofence_payload or {}
        bridges = payload.get("bridges", [])
        if not bridges:
            return None
        return {
            "areas": [],
            "bridges": bridges,
            "expansion_radius_m": payload.get("expansion_radius_m", 0.0),
            "bridge_expansion_radius_m": payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
            "bridge_turn_pad_radius_m": payload.get(
                "bridge_turn_pad_radius_m", 0.0
            ),
        }

    def _waypoint_recovery_segment_allowed(self, start, target) -> bool:
        """Check a recovery leg with exact union coverage, not dense sampling.

        Target clearance is checked once during planning. During the drive only
        the straight line's coverage is rechecked; 2cm sampling and the
        32-direction clearance scan are intentionally not repeated every tick.
        """
        if self.geofence_payload is None:
            return False
        if (
            self.nav_context.get("waypoint_recovery_outside_leg", False)
            or not point_allowed_by_payload(start, self.geofence_payload)
        ):
            return self._outside_retreat_leg_allowed(
                start, target, self.geofence_payload
            )
        # 规划阶段已检查目标点余量；逐帧只复核直线是否仍被允许区域完整覆盖，
        # 不再做逐采样点的32方向余量扫描。
        return segment_allowed_by_payload(
            start, target, self.geofence_payload
        )

    def _nearest_bridge_recovery_target(self, point, payload, max_distance):
        """Nearest bridge centerline projection for a short re-entry retreat."""
        best = None
        for bridge in payload.get("bridges", []):
            centerline = bridge.get("centerline_utm", [])
            for start, end in zip(centerline, centerline[1:]):
                dx = end[0] - start[0]
                dy = end[1] - start[1]
                length_sq = dx * dx + dy * dy
                if length_sq <= 1e-12:
                    continue
                ratio = max(0.0, min(1.0, (
                    (point[0] - start[0]) * dx
                    + (point[1] - start[1]) * dy
                ) / length_sq))
                projection = (
                    start[0] + ratio * dx,
                    start[1] + ratio * dy,
                )
                distance = math.hypot(
                    point[0] - projection[0], point[1] - projection[1]
                )
                if best is None or distance < best[0]:
                    best = (distance, projection, bridge)
        if best is None or best[0] > max_distance:
            return None
        return best[1], best[2]

    def _bridge_reentry_path_allowed(self, start, target, bridge, payload) -> bool:
        """Allow a short retreat that stays next to one surveyed bridge."""
        centerline = bridge.get("centerline_utm", [])
        if len(centerline) < 2 or not point_allowed_by_payload(target, payload):
            return False
        distance = math.hypot(target[0] - start[0], target[1] - start[1])
        if distance > BRIDGE_REENTRY_MAX_DIST:
            return False
        radius = float(bridge.get(
            "expansion_radius_m",
            payload.get(
                "bridge_expansion_radius_m",
                payload.get("expansion_radius_m", 0.0),
            ),
        ))
        limit = radius + BRIDGE_REENTRY_CORRIDOR_TOLERANCE_M
        pad_radius = float(bridge.get("turn_pad_radius_m", 0.0) or 0.0)
        pad_centers = bridge.get("turn_pads_utm", [])

        def _inside_turn_pad(point) -> bool:
            return pad_radius > 0.0 and any(
                math.hypot(point[0] - center[0], point[1] - center[1])
                <= pad_radius + 1e-6
                for center in pad_centers
            )

        steps = max(2, int(math.ceil(
            distance / BRIDGE_REENTRY_SAMPLE_STEP_M
        )))
        for index in range(steps + 1):
            ratio = index / steps
            sample = (
                start[0] + (target[0] - start[0]) * ratio,
                start[1] + (target[1] - start[1]) * ratio,
            )
            if (point_to_polyline_distance(sample, centerline) > limit
                    and not _inside_turn_pad(sample)):
                return False
        return True

    def _build_bridge_limited_lateral_candidates(
        self, current_lat, current_lon, target_lat, target_lon,
        bridge_direction
    ):
        """Build limited bridge candidates without performing geometry checks."""
        if not getattr(self, "enable_geofence_candidate_path_planning", True):
            return None, []
        lateral_error = self.nav_context.get(
            "post_calib_lateral_recovery_lateral_error"
        )
        correction = float(self.nav_context.get(
            "post_calib_lateral_recovery_correction_deg", 0.0
        ) or 0.0)
        if (self.geofence_payload is None
                or lateral_error is None
                or not math.isfinite(lateral_error)
                or abs(correction) < 1e-6):
            return None, []
        nominal = self.calculate_bearing(
            current_lat, current_lon, target_lat, target_lon
        )
        if bridge_direction == "BACKWARD":
            nominal = self.normalize_angle(nominal + 180.0)
        start = self.latlon_to_utm(current_lat, current_lon)
        candidates = []
        for lookahead in BRIDGE_LIMITED_RECOVERY_LOOKAHEADS_M:
            for scale in BRIDGE_LIMITED_RECOVERY_SCALES:
                candidate = self.normalize_angle(
                    nominal + correction * scale
                )
                lon, lat = offset_latlon_by_heading(
                    current_lat, current_lon, candidate, lookahead
                )
                candidates.append({
                    "end": self.latlon_to_utm(lat, lon),
                    "bearing": candidate,
                    "correction": correction * scale,
                    "lookahead": lookahead,
                })
        return start, candidates

    def _select_bridge_limited_lateral_recovery(
        self, current_lat, current_lon, target_lat, target_lon,
        bridge_direction
    ):
        """Pick the largest compensation that keeps the short lookahead safe."""
        start, candidates = self._build_bridge_limited_lateral_candidates(
            current_lat, current_lon, target_lat, target_lon, bridge_direction
        )
        if start is None:
            return None
        for candidate in candidates:
            if segment_allowed_with_clearance(
                start,
                candidate["end"],
                self.geofence_payload,
                self.geofence_recovery_clearance_m,
            ):
                return (
                    candidate["bearing"],
                    candidate["correction"],
                    candidate["lookahead"],
                )
        return None

    def _resolve_post_calib_lateral_recovery(
        self, current_lat, current_lon, target_lat, target_lon,
        bridge_direction
    ):
        """Decide whether limited lateral recovery can continue safely."""
        limited = self._select_bridge_limited_lateral_recovery(
            current_lat, current_lon, target_lat, target_lon,
            bridge_direction,
        )
        if limited is None:
            return "pause", None, None, None
        bearing, correction, lookahead = limited
        return "continue", bearing, correction, lookahead

    def _current_segment_recovery_bounds(self, target_point):
        """Return the active Stanley segment as UTM (A, B) for projection."""
        if (not self.waypoints
                or not (0 <= self.current_waypoint_idx < len(self.waypoints))):
            return None
        if self.current_gps is None:
            return None
        try:
            end = (float(target_point[0]), float(target_point[1]))
            if self.stanley_path_start is not None:
                start = self.latlon_to_utm(
                    self.stanley_path_start[1], self.stanley_path_start[0]
                )
            elif self.current_waypoint_idx > 0:
                previous = self.waypoints[self.current_waypoint_idx - 1]
                start = self.latlon_to_utm(previous[1], previous[0])
            else:
                start = self.latlon_to_utm(
                    self.current_gps[1], self.current_gps[0]
                )
        except (TypeError, ValueError, IndexError, OverflowError):
            return None
        if math.dist(start, end) >= SEGMENT_RECOVERY_MIN_SEGMENT_M:
            return start, end
        # 重复航点或极小航段无法给出可靠投影，退回前一航点作为 A。
        if self.current_waypoint_idx > 0:
            try:
                previous = self.waypoints[self.current_waypoint_idx - 1]
                start = self.latlon_to_utm(previous[1], previous[0])
            except (TypeError, ValueError, IndexError, OverflowError):
                return None
            if math.dist(start, end) >= SEGMENT_RECOVERY_MIN_SEGMENT_M:
                return start, end
        return None

    def _segment_recovery_clearance_levels(self):
        return (
            self.geofence_recovery_clearance_m,
            BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M,
            0.0,
        )

    def _point_clearance_level(self, point, payload):
        for level in self._segment_recovery_clearance_levels():
            if level <= 0.0:
                if point_allowed_by_payload(point, payload):
                    return 0.0
            elif point_allowed_with_clearance(point, payload, level):
                return level
        return None

    def _outside_retreat_leg_allowed(self, start, target, payload) -> bool:
        """Allow a leg that starts outside and stays inside after entry.

        The coverage interval is calculated exactly, so the whole line is
        checked without 2cm point sampling. For an inside start this is
        equivalent to full-line coverage.
        """
        if math.dist(start, target) <= 1e-9:
            return point_allowed_by_payload(target, payload)
        return segment_coverage_entry(start, target, payload) is not None

    def _segment_recovery_analysis(
        self, start_point, target_point, allow_outside_start=False, payload=None
    ):
        """Return one bounded segment-projection recovery plan.

        The analysis owns the hard deadline, the per-leg clearances and the
        outside-start one-way check. Callers either use the returned target
        (true fence recovery) or the returned path (waypoint recovery).
        """
        payload = payload if payload is not None else self.geofence_payload
        if payload is None:
            return None
        bounds = self._current_segment_recovery_bounds(target_point)
        if bounds is None:
            return None
        segment_start, segment_end = bounds
        start_inside = point_allowed_by_payload(start_point, payload)
        if not start_inside and not allow_outside_start:
            return None
        deadline = time.monotonic() + SEGMENT_RECOVERY_PLAN_BUDGET_SEC
        candidates = segment_recovery_candidates(
            start_point,
            segment_start,
            segment_end,
            SEGMENT_RECOVERY_MARGIN_M,
        )
        for candidate in candidates:
            if time.monotonic() > deadline:
                self.get_logger().warn(
                    "[电子围栏] 航段投影几何检查超时，保持停车"
                )
                return None
            distance = math.dist(start_point, candidate)
            if (distance < SEGMENT_RECOVERY_MIN_MOVE_M
                    or distance > SEGMENT_RECOVERY_MAX_DISTANCE_M):
                continue
            target_clearance = self._point_clearance_level(candidate, payload)
            if target_clearance is None:
                continue
            if start_inside:
                # 起点在围栏内时整条回边都必须保持覆盖，不能借道围栏外。
                if not segment_allowed_by_payload(
                    start_point, candidate, payload
                ):
                    continue
            elif not self._outside_retreat_leg_allowed(
                start_point, candidate, payload
            ):
                continue
            merge_distance = math.dist(candidate, segment_end)
            path = [tuple(start_point), tuple(candidate)]
            leg_clearances = [target_clearance]
            if merge_distance > SEGMENT_RECOVERY_MERGE_TARGET_M:
                end_clearance = self._point_clearance_level(
                    segment_end, payload
                )
                if end_clearance is None:
                    continue
                if not segment_allowed_by_payload(
                    candidate, segment_end, payload
                ):
                    continue
                path.append(tuple(segment_end))
                leg_clearances.append(end_clearance)
            return {
                "target": tuple(candidate),
                "path": path,
                "target_clearance": target_clearance,
                "leg_clearances": leg_clearances,
                "outside_start": not start_inside,
            }
        return None

    def _segment_recovery_plan(self, start_point, target_point):
        """Project the current position onto A→B and retreat to its centerline."""
        analysis = self._segment_recovery_analysis(
            start_point, target_point, allow_outside_start=True
        )
        if analysis is None:
            return None
        if self.nav_context.get("waypoint_projection_pending"):
            # 两片围栏可能只在理想射线上相接。额外核验允许航向误差两侧的射线，
            # 贴近终点时优先用有余量的真实航点替代不稳健的投影点。
            def approach_covered(candidate):
                dx = candidate[0] - start_point[0]
                dy = candidate[1] - start_point[1]
                spread = math.tan(math.radians(FORCE_BEARING_RECOVERY_ALIGN_DEG))
                return all(segment_allowed_by_payload(
                    start_point, (candidate[0] - dy * t, candidate[1] + dx * t),
                    self.geofence_payload,
                ) for t in (0.0, -spread, spread))

            if not approach_covered(analysis["target"]):
                distance = math.dist(start_point, target_point)
                if (not SEGMENT_RECOVERY_MIN_MOVE_M <= distance <= SEGMENT_RECOVERY_MAX_DISTANCE_M
                        or not point_allowed_with_clearance(
                            target_point, self.geofence_payload, self.geofence_recovery_clearance_m
                        ) or not approach_covered(target_point)):
                    return None
                analysis = {
                    "target": target_point,
                    "path": [start_point, target_point],
                    "target_clearance": self.geofence_recovery_clearance_m,
                    "leg_clearances": [self.geofence_recovery_clearance_m],
                    "outside_start": False,
                }
        leg_clearances = list(analysis["leg_clearances"])
        self.nav_context["waypoint_recovery_leg_clearances"] = leg_clearances
        self.nav_context["waypoint_recovery_leg_clearance_m"] = leg_clearances[0]
        self.nav_context["waypoint_recovery_leg_target"] = None
        self.nav_context["waypoint_recovery_outside_leg"] = bool(
            analysis["outside_start"]
        )
        self.nav_context["waypoint_recovery_brush_held_off"] = True
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.check_and_control_brush()
        distance = math.dist(start_point, analysis["target"])
        self.get_logger().warn(
            f"[电子围栏] 航段投影恢复：航点{self.current_waypoint_idx} "
            f"退回{distance:.2f}m，目标余量"
            f"{analysis['target_clearance']:.2f}m，分段余量"
            f"{'/'.join(f'{value:.2f}' for value in leg_clearances)}"
            + ("（起点在围栏外）" if analysis["outside_start"] else "")
        )
        return analysis["path"]

    def _reset_waypoint_recovery_leg_policy(self) -> None:
        self.nav_context["waypoint_recovery_leg_clearance_m"] = None
        self.nav_context["waypoint_recovery_leg_clearances"] = None
        self.nav_context["waypoint_recovery_leg_target"] = None
        self.nav_context["waypoint_recovery_outside_leg"] = False
        self._release_waypoint_recovery_brush_hold()

    def _select_waypoint_recovery_leg(
        self, current_lat, current_lon, target_lat, target_lon
    ) -> bool:
        """Latch direction and heading for one recovery leg.

        The reverse/forward choice is evaluated again for every leg, so a
        reverse first leg never leaks into a forward second leg after a
        corner. Large heading changes are handled by the segmented
        recalibration instead of being rejected here.
        """
        try:
            bearing = self.calculate_bearing(
                current_lat, current_lon, target_lat, target_lon
            )
            if not math.isfinite(bearing):
                return False
        except (AttributeError, TypeError, ValueError, OverflowError):
            return False
        reverse = abs(self.normalize_angle(bearing - self.imu_yaw)) > 90.0
        heading = self.normalize_angle(
            bearing + (180.0 if reverse else 0.0)
        )
        self.nav_context["waypoint_recovery_direction"] = -1 if reverse else 1
        self.nav_context["recovery_leg"] = {
            "start": (current_lon, current_lat),
            "target": (target_lon, target_lat),
            "best": 0.0,
            "sequence": None,
            "regressions": 0,
            "started": time.monotonic(),
            "turn_target": None,
            "turn_sign": None,
            "waypoint": self.nav_context.get("target_waypoint"),
            "line_start": getattr(self, "stanley_path_start", None),
        }
        self.nav_context["waypoint_min_distance"] = float("inf")
        self.nav_context["waypoint_distance_growth_count"] = 0
        self.nav_context["force_bearing_target"] = heading
        self.nav_context["waypoint_recovery_leg_target"] = (
            target_lon, target_lat
        )
        self.nav_context["waypoint_recovery_aligned"] = False
        return True

    def _pause_waypoint_recovery_turn_blocked(self) -> None:
        """Stop a segment recovery whose heading cannot be resolved."""
        self._release_waypoint_recovery_brush_hold()
        self.nav_context["waypoint_recovery_active"] = False
        self.nav_context["waypoint_recovery_aligned"] = False
        self.nav_context["waypoint_recovery_pending"] = False
        self.nav_context["waypoint_recovery_intermediate"] = None
        self.nav_context["waypoint_recovery_leg_clearance_m"] = None
        self.nav_context["waypoint_recovery_leg_clearances"] = None
        self.nav_context["waypoint_recovery_leg_target"] = None
        self.nav_context["waypoint_recovery_outside_leg"] = False
        self.nav_context["force_bearing_mode"] = False
        self.nav_context["force_bearing_target"] = None
        self.nav_context["geofence_recovery_path"] = None
        self.nav_context["geofence_recovery_path_index"] = 0
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pause_reason"] = (
            "waypoint_recovery_bridge_turn_blocked"
        )
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(
            "[Stanley] 航段投影恢复无法确定下一段方向，"
            "保持停车等待人工处理"
        )

    def _release_waypoint_recovery_brush_hold(self) -> None:
        if not self.nav_context.get("waypoint_recovery_brush_held_off"):
            return
        self.nav_context["waypoint_recovery_brush_held_off"] = False
        self.check_and_control_brush()

    def _find_geofence_recovery_path(self, start_point, target_point, payload):
        """Direct segment fallback: endpoint clearance + exact union coverage."""
        if self._point_clearance_level(target_point, payload) is None:
            return None
        if point_allowed_by_payload(start_point, payload):
            allowed = segment_allowed_by_payload(
                start_point, target_point, payload
            )
        else:
            allowed = self._outside_retreat_leg_allowed(
                start_point, target_point, payload
            )
        if not allowed:
            return None
        return [start_point, target_point]

    def _ensure_geofence_planner_executor(self):
        if self._geofence_planner_executor is None:
            context = multiprocessing.get_context("spawn")
            self._geofence_planner_executor = ProcessPoolExecutor(
                max_workers=1,
                mp_context=context,
            )
        return self._geofence_planner_executor

    def _direct_geofence_recovery_plan(self, start_point, target_point):
        """Use only bounded direct checks when candidate search is disabled."""
        recovery_path = None
        if self.geofence_payload is not None:
            recovery_path = self._find_geofence_recovery_path(
                start_point,
                target_point,
                self.geofence_payload,
            )
        if recovery_path is not None:
            return recovery_path

        safety_payload = self._geofence_recovery_safety_payload()
        bridge_target = self._nearest_bridge_recovery_target(
            start_point,
            safety_payload,
            BRIDGE_REENTRY_MAX_DIST,
        )
        if bridge_target is None:
            return None
        bridge_point, _ = bridge_target
        bridge_path = self._find_geofence_recovery_path(
            start_point,
            bridge_point,
            safety_payload,
        )
        target_path = self._find_geofence_recovery_path(
            bridge_point,
            target_point,
            safety_payload,
        )
        if bridge_path and target_path:
            return bridge_path[:-1] + target_path
        return None

    def _service_geofence_recovery_plan(self, start_point, target_point):
        """Return a bounded recovery path without any visibility search."""
        segment_path = self._segment_recovery_plan(start_point, target_point)
        if segment_path is not None:
            return "ready", segment_path
        self._reset_waypoint_recovery_leg_policy()
        path = self._direct_geofence_recovery_plan(start_point, target_point)
        return ("ready", path) if path else ("blocked", None)

    def _geofence_post_calib_plan_key(self, start_point, full_end, bridge_direction):
        # 关键：起点/终点按0.30m、补偿角按5°分桶，避免定位/横向误差抖动
        # 每帧改变key，导致在途规划被反复取消、始终停留在pending。
        quantize = lambda value: round(
            float(value) / POST_CALIB_PLAN_START_BUCKET_M
        )
        return (
            os.path.abspath(str(self.rtk_path_file or "")),
            id(self.geofence_payload),
            int(self.current_waypoint_idx),
            str(bridge_direction),
            quantize(start_point[0]),
            quantize(start_point[1]),
            quantize(full_end[0]),
            quantize(full_end[1]),
            round(float(self.geofence_recovery_clearance_m), 3),
            round(float(
                self.nav_context.get(
                    "post_calib_lateral_recovery_correction_deg", 0.0
                ) or 0.0
            ) / 5.0),
        )

    def _pending_post_calib_plan_fallback(self):
        """规划在途时复用上一拍已校验通过的方位，避免每 0.1m 停车等规划。

        只复用非 blocked 且足够新的结果；起点位移增量受窗口约束，仍在
        geofence_recovery_clearance_m 余量内。没有可用结果时照旧停车等待。
        """
        cached = self.nav_context.get("geofence_post_calib_plan_result")
        if not cached:
            return "pending", None, None, None
        stamp = cached.get("time")
        if stamp is None or (
            time.monotonic() - float(stamp) > POST_CALIB_PLAN_REUSE_MAX_AGE_SEC
        ):
            return "pending", None, None, None
        value = tuple(cached.get("value") or ())
        if not value or value[0] == "blocked":
            return "pending", None, None, None
        return value

    def _service_post_calib_lateral_recovery(
        self, current_lat, current_lon, target_lat, target_lon,
        path_direction, recovery_lookahead, bridge_direction,
    ):
        """Poll the post-calibration fence check in the planner process."""
        start = self.latlon_to_utm(current_lat, current_lon)
        recovery_lon, recovery_lat = offset_latlon_by_heading(
            current_lon, current_lat, path_direction, recovery_lookahead
        )
        full_end = self.latlon_to_utm(recovery_lat, recovery_lon)
        if not getattr(self, "enable_geofence_candidate_path_planning", True):
            if segment_allowed_with_clearance(
                start,
                full_end,
                self.geofence_payload,
                self.geofence_recovery_clearance_m,
            ):
                return "full", None, None, None
            return "blocked", None, None, None

        key = self._geofence_post_calib_plan_key(
            start, full_end, bridge_direction
        )
        cached_result = self.nav_context.get("geofence_post_calib_plan_result")
        if cached_result and cached_result.get("key") == key:
            # 起点/方向未明显变化时复用上次规划结果，避免每帧重新规划
            # 造成pending抖动，使回线始终发不出速度。
            return tuple(cached_result["value"])
        if self.nav_context.get("geofence_post_calib_plan_failure_key") == key:
            return "blocked", None, None, None
        state = self.nav_context.get("geofence_post_calib_plan_state")
        if state is not None and state.get("key") != key:
            # 保留已提交且仍在运行的规划。当前帧可以复用上一拍的安全结果，
            # 等任务完成后再按新的位置桶启动下一次规划，避免 pending 抖动。
            future = state.get("future")
            if future is not None and not future.done():
                return self._pending_post_calib_plan_fallback()
            state = None
            self.nav_context["geofence_post_calib_plan_state"] = None

        if state is None:
            _, candidates = self._build_bridge_limited_lateral_candidates(
                current_lat, current_lon, target_lat, target_lon,
                bridge_direction,
            )
            try:
                future = self._ensure_geofence_planner_executor().submit(
                    evaluate_post_calib_recovery,
                    {
                        "start": tuple(start),
                        "full_end": tuple(full_end),
                        "payload": self.geofence_payload,
                        "clearance_m": self.geofence_recovery_clearance_m,
                        "candidate_enabled": True,
                        "candidates": candidates,
                    },
                )
            except Exception as exc:
                self.get_logger().error(
                    f"[电子围栏] 校准后回线规划启动失败，保持停车: {exc}"
                )
                self.nav_context["geofence_post_calib_plan_failure_key"] = key
                return "blocked", None, None, None
            self.nav_context["geofence_post_calib_plan_state"] = {
                "key": key,
                "future": future,
            }
            return self._pending_post_calib_plan_fallback()

        future = state.get("future")
        if future is None or not future.done():
            return self._pending_post_calib_plan_fallback()
        self.nav_context["geofence_post_calib_plan_state"] = None
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"[电子围栏] 校准后回线规划失败，保持停车: {exc}"
            )
            self.nav_context["geofence_post_calib_plan_failure_key"] = key
            return "blocked", None, None, None
        status = result.get("status")
        if status == "full":
            self.nav_context["geofence_post_calib_plan_failure_key"] = None
            value = ("full", None, None, None)
            self.nav_context["geofence_post_calib_plan_result"] = {
                "key": key,
                "sequence": self.gps_update_sequence,
                "time": time.monotonic(),
                "value": value,
            }
            return value
        if status == "limited":
            self.nav_context["geofence_post_calib_plan_failure_key"] = None
            value = (
                "limited",
                result["bearing"],
                result["correction"],
                result["lookahead"],
            )
            self.nav_context["geofence_post_calib_plan_result"] = {
                "key": key,
                "sequence": self.gps_update_sequence,
                "time": time.monotonic(),
                "value": value,
            }
            return value
        self.nav_context["geofence_post_calib_plan_failure_key"] = key
        return "blocked", None, None, None

    def _shutdown_geofence_planner(self):
        executor = self._geofence_planner_executor
        self._geofence_planner_executor = None
        if executor is not None:
            executor.shutdown(wait=False, cancel_futures=True)

    def _cancel_geofence_planner_state(self):
        post_state = self.nav_context.get("geofence_post_calib_plan_state")
        if post_state is not None:
            future = post_state.get("future")
            if future is not None:
                future.cancel()
        self.nav_context["geofence_post_calib_plan_state"] = None
        self.nav_context["geofence_post_calib_plan_failure_key"] = None
        self.nav_context["geofence_post_calib_plan_result"] = None

    def _geofence_recovery_resume_path_safe(
        self, recovery_point, leg_clearance=None
    ) -> bool:
        """Require a complete safe segment before releasing the fence latch."""
        if not self.geofence_payload or not self.waypoints:
            return False
        try:
            target_waypoint = self.waypoints[self.current_waypoint_idx]
            target_point = self.latlon_to_utm(
                target_waypoint[1], target_waypoint[0]
            )
            safety_payload = self._geofence_recovery_safety_payload()
            target_clearance = self._point_clearance_level(
                target_point, safety_payload
            )
            if target_clearance is None:
                return False
            required = self.geofence_recovery_clearance_m
            if leg_clearance is not None:
                required = max(0.0, float(leg_clearance))
            if (target_clearance + 1e-9 < required
                    and not self._point_in_bridge_corridor(
                        target_point, safety_payload
                    )):
                return False
            # CONFIRM 阶段已确认回边点位于允许区域内，续行必须是完整的
            # 允许区域覆盖；不适用起点在外的单向进入语义。
            return segment_allowed_by_payload(
                recovery_point, target_point, safety_payload
            )
        except (IndexError, TypeError, ValueError, OverflowError):
            return False

    def _service_geofence_auto_recovery(self, now: float) -> bool:
        """Re-enter AUTO only after HOLD and fresh stopped feedback are present."""
        if not self.geofence_latched:
            self.nav_context["geofence_auto_recovery_pending"] = False
            return False
        if not self.nav_context.get("geofence_auto_recovery_pending", False):
            return False
        if not self.nav_context.get("geofence_auto_recovery_stop_issued", False):
            self.publish_stop_speed()
            self.nav_context["geofence_auto_recovery_stop_issued"] = True
        started = self.nav_context.get("geofence_auto_recovery_started")
        if (started is not None
                and now - float(started) > GEOFENCE_AUTO_RECOVERY_MAX_WAIT_SEC):
            self.nav_context["geofence_auto_recovery_pending"] = False
            self.nav_context["geofence_auto_recovery_terminal"] = True
            self.nav_context["geofence_auto_resume_allowed"] = False
            hold_msg = String()
            hold_msg.data = "h"
            self.keyboard_control_pub.publish(hold_msg)
            self.publish_nav_state(NavState.PAUSE)
            self.get_logger().error(
                "[电子围栏] 自动恢复等待超过90秒，保持HOLD等待人工处理"
            )
            return True
        if now < float(self.nav_context.get("geofence_auto_recovery_due", 0.0)):
            return True
        if self.current_control_mode == ControlMode.AUTO_CLEANING:
            return True
        if (getattr(self, "last_state", None) != "HOLD"
                or not self._boundary_chassis_stopped()
                or getattr(self, "web_control_active", False)
                or getattr(self, "rc_control", False)):
            return True
        request_sent = self.nav_context.get(
            "geofence_auto_recovery_request_sent", False
        )
        last_sent = float(self.nav_context.get(
            "geofence_auto_recovery_request_last_sent", 0.0
        ))
        if (request_sent
                and now - last_sent < GEOFENCE_AUTO_RECOVERY_REQUEST_RETRY_SEC):
            return True
        attempts = int(self.nav_context.get("geofence_auto_recovery_attempts", 0)) + 1
        if not request_sent:
            if attempts > GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS:
                self.nav_context["geofence_auto_recovery_pending"] = False
                self.nav_context["geofence_auto_recovery_terminal"] = True
                self.nav_context["geofence_auto_resume_allowed"] = False
                hold_msg = String()
                hold_msg.data = "h"
                self.keyboard_control_pub.publish(hold_msg)
                self.publish_nav_state(NavState.PAUSE)
                return True
            self.nav_context["geofence_auto_recovery_attempts"] = attempts
        self.nav_context["geofence_auto_recovery_pending"] = True
        self.nav_context["geofence_auto_recovery_due"] = 0.0
        msg = String()
        msg.data = "AUTO_CLEANING"
        self.geofence_auto_recovery_request_pub.publish(msg)
        self.nav_context["geofence_auto_recovery_request_sent"] = True
        self.nav_context["geofence_auto_recovery_request_last_sent"] = now
        self.get_logger().warn(
            f"[电子围栏] 底盘已停稳，发送第{int(self.nav_context.get('geofence_auto_recovery_attempts', 0))}次自动回边请求"
        )
        return True

    def _service_geofence_auto_recovery_progress(self) -> None:
        """Reset the retry budget only after navigation has made real progress."""
        origin = self.nav_context.get("geofence_auto_recovery_progress_origin")
        last_sequence = self.nav_context.get(
            "geofence_auto_recovery_progress_sequence"
        )
        if (origin is None or self.geofence_latched
                or self.current_control_mode != ControlMode.AUTO_CLEANING
                or not self.current_gps or not self._position_sample_trusted
                or self.gps_update_sequence == last_sequence
                or not self.check_geofence_position()):
            return
        try:
            waypoint = self.waypoints[self.current_waypoint_idx]
            origin_point = self.latlon_to_utm(origin[1], origin[0])
            current_point = self.latlon_to_utm(
                self.current_gps[1], self.current_gps[0]
            )
            waypoint_point = self.latlon_to_utm(waypoint[1], waypoint[0])
            origin_distance = math.dist(origin_point, waypoint_point)
            current_distance = math.dist(current_point, waypoint_point)
            current_has_clearance = point_allowed_with_clearance(
                current_point, self.geofence_payload,
                self.geofence_recovery_clearance_m,
            )
        except (TypeError, ValueError, IndexError, OverflowError):
            return
        progress = origin_distance - current_distance
        self.nav_context["geofence_auto_recovery_progress_sequence"] = (
            self.gps_update_sequence
        )
        if (progress >= GEOFENCE_AUTO_RECOVERY_PROGRESS_RESET_M
                and current_has_clearance):
            self.nav_context["geofence_recovery_requires_motion"] = False
            self._reset_geofence_auto_recovery_budget()
            self.get_logger().info(
                f"[电子围栏] 回边后已安全前进{progress:.2f}m，重置自动恢复次数"
            )

    def _waypoint_low_clearance_recovery_allowed(
        self, current_point, target_point, distance
    ) -> bool:
        """仅当整段仍在围栏内、距离≤1m 且本航点未尝试过时允许低余量接回。"""
        if not self.enable_geofence or not self.geofence_payload:
            return False
        if distance > WAYPOINT_LOW_CLEARANCE_MAX_DISTANCE_M:
            return False
        if (
            self.nav_context.get("waypoint_low_clearance_attempt_waypoint")
            == self.current_waypoint_idx
        ):
            return False
        return (
            point_allowed_by_payload(current_point, self.geofence_payload)
            and point_allowed_by_payload(target_point, self.geofence_payload)
            and segment_allowed_by_payload(
                current_point, target_point, self.geofence_payload
            )
        )

    def _start_waypoint_low_clearance_recovery(
        self, current_point, target_point, target_lat, target_lon, distance
    ) -> bool:
        if not self._waypoint_low_clearance_recovery_allowed(
            current_point, target_point, distance
        ):
            return False
        self.nav_context["waypoint_recovery_pending"] = False
        if not self._select_waypoint_recovery_leg(
            self.current_gps[1], self.current_gps[0], target_lat, target_lon
        ):
            return False
        self._clear_post_calib_bearing_hold()
        self.nav_context["post_calib_bearing_hold_pending"] = False
        self.nav_context["geofence_recovery_path"] = None
        self.nav_context["waypoint_recovery_active"] = True
        self.nav_context["waypoint_recovery_brush_held_off"] = True
        self.nav_context["waypoint_low_clearance_active"] = True
        self.nav_context["waypoint_low_clearance_target"] = (target_lat, target_lon)
        self.nav_context["waypoint_low_clearance_attempt_waypoint"] = (
            self.current_waypoint_idx
        )
        self.nav_context["waypoint_low_clearance_start_time"] = time.monotonic()
        self.nav_context["waypoint_low_clearance_start_distance"] = distance
        self.nav_context["waypoint_low_clearance_log_time"] = 0.0
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.nav_context["waypoint_low_clearance_brush_held_off"] = True
        self.get_logger().warn(
            f"[Stanley] 恢复路径无0.15m余量但整段在围栏内，"
            f"启用{distance:.2f}m低速回线"
            f"（≤{WAYPOINT_LOW_CLEARANCE_MAX_DISTANCE_M:.1f}m，滚刷关闭）"
        )
        return True

    def _end_waypoint_low_clearance_recovery(
        self, reason=None, restore_brush=True
    ) -> None:
        was_active = bool(self.nav_context.get("waypoint_low_clearance_active"))
        self.nav_context["waypoint_low_clearance_active"] = False
        self.nav_context["waypoint_low_clearance_target"] = None
        self.nav_context["waypoint_low_clearance_start_time"] = None
        self.nav_context["waypoint_low_clearance_start_distance"] = None
        self.nav_context["waypoint_low_clearance_log_time"] = 0.0
        if self.nav_context.get("waypoint_low_clearance_brush_held_off"):
            self.nav_context["waypoint_low_clearance_brush_held_off"] = False
            if restore_brush:
                self.brush_active = True
                self.nav_context["brush_active"] = True
            else:
                self.brush_active = False
                self.nav_context["brush_active"] = False
        if was_active and reason:
            self.get_logger().warn(f"[Stanley] 低余量回线结束：{reason}")

    def _abort_waypoint_low_clearance_recovery(self, reason) -> None:
        self._end_waypoint_low_clearance_recovery(reason, restore_brush=False)
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pause_reason"] = WAYPOINT_LOW_CLEARANCE_PAUSE_REASON
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()

    def _degenerate_clearance_distance(self, point, payload) -> float:
        """该点能通过的最大围栏余量（二分，0.01 m 量级），即到允许区边界的距离。"""
        lo, hi = 0.0, 1.5
        if not point_allowed_with_clearance(point, payload, lo):
            return 0.0
        for _ in range(7):
            mid = (lo + hi) / 2.0
            if point_allowed_with_clearance(point, payload, mid):
                lo = mid
            else:
                hi = mid
        return lo

    def _degenerate_clearance_shortfall(self):
        """当前点已落在余量带内时返回其实有余量，否则返回 None。"""
        payload = self.geofence_payload
        if payload is None or not self.current_gps:
            return None
        point = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
        if not point_allowed_by_payload(point, payload):
            return None
        required = float(self.geofence_recovery_clearance_m)
        if point_allowed_with_clearance(point, payload, required):
            return None
        return self._degenerate_clearance_distance(point, payload)

    def _degenerate_escape_bearings(self):
        """退让方向候选：优先沿航段反向，再按 ±30° 展开；没有航段方向时用纯倒车。"""
        direction = self.stanley_path_direction
        if direction is None or not math.isfinite(float(direction)):
            target = self.nav_context.get("target_waypoint")
            direction = (
                self._get_resume_path_direction(target) if target else None
            )
        if direction is None or not math.isfinite(float(direction)):
            if self.imu_yaw is None or not math.isfinite(float(self.imu_yaw)):
                return []
            direction = float(self.imu_yaw)
        back_bearing = (float(direction) + 180.0) % 360.0
        order = [back_bearing]
        for offset in (30.0, -30.0, 60.0, -60.0, 90.0, -90.0,
                       120.0, -120.0, 150.0, -150.0, 180.0):
            order.append((back_bearing + offset) % 360.0)
        return order

    def _plan_degenerate_escape(self, payload=None):
        """起点在余量带内时，规划一段最短的合法短退让。

        退让段用 DEGENERATE_ESCAPE_CLEARANCE_M 判定，但终点必须恢复到
        geofence_recovery_clearance_m，保证之后重新规划时有可行解。
        优先沿航段反向；沿航段反向无法退出余量带时（边界与航段平行）退化为
        横移，方向按"最短距离优先、其次最接近航段反向"挑选。
        """
        payload = payload if payload is not None else self.geofence_payload
        if payload is None or not self.current_gps:
            return None
        start = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
        if not point_allowed_by_payload(start, payload):
            return None
        required = float(self.geofence_recovery_clearance_m)
        if point_allowed_with_clearance(start, payload, required):
            return None
        bearings = self._degenerate_escape_bearings()
        if not bearings:
            return None
        for distance in (DEGENERATE_ESCAPE_MIN_M, DEGENERATE_ESCAPE_MID_M,
                         DEGENERATE_ESCAPE_MAX_M):
            for bearing in bearings:
                rad = math.radians(bearing)
                target = (
                    start[0] + distance * math.sin(rad),
                    start[1] + distance * math.cos(rad),
                )
                if not point_allowed_by_payload(target, payload):
                    continue
                if self._degenerate_clearance_distance(target, payload) < required:
                    continue
                if not segment_allowed_with_clearance(
                    start, target, payload, DEGENERATE_ESCAPE_CLEARANCE_M
                ):
                    continue
                try:
                    lat, lon = utm_to_latlon(target, payload.get("utm_zone"))
                except (TypeError, ValueError):
                    return None
                return {
                    "bearing": bearing,
                    "distance": distance,
                    "latlon": (lon, lat),
                }
        return None

    def _clear_degenerate_escape(self) -> None:
        for key in (
            "degenerate_escape_active",
            "degenerate_escape_target",
            "degenerate_escape_bearing",
            "degenerate_escape_leg_m",
            "degenerate_escape_start_pos",
            "degenerate_escape_deadline",
        ):
            self.nav_context[key] = None if key != "degenerate_escape_active" else False

    def _degenerate_escape_due(self, now: float) -> bool:
        """是否可以再发起一次短退让。"""
        if self.nav_context.get("degenerate_escape_active"):
            return False
        if int(self.nav_context.get("degenerate_escape_attempts", 0) or 0) >= (
            DEGENERATE_ESCAPE_MAX_ATTEMPTS
        ):
            return False
        if not self.enable_geofence or self.geofence_payload is None:
            return False
        if (not self._position_sample_trusted
                or not self.rtk_solution_ready
                or self.last_gps_status != 4
                or self.last_orientation_status != 4):
            return False
        if self._boundary_io_timed_out(now):
            return False
        return self._degenerate_clearance_shortfall() is not None

    def _start_degenerate_escape(self, plan, now: float, shortfall) -> bool:
        self.nav_context["degenerate_escape_active"] = True
        self.nav_context["degenerate_escape_target"] = plan["latlon"]
        self.nav_context["degenerate_escape_bearing"] = plan["bearing"]
        self.nav_context["degenerate_escape_leg_m"] = plan["distance"]
        self.nav_context["degenerate_escape_start_pos"] = self.current_gps
        self.nav_context["degenerate_escape_deadline"] = (
            now + DEGENERATE_ESCAPE_TIMEOUT_SEC
        )
        self.nav_context["degenerate_escape_attempts"] = int(
            self.nav_context.get("degenerate_escape_attempts", 0) or 0
        ) + 1
        # 退让需要非零轮速，发布器在 PAUSE 下会强制清零，这里先切回行驶态；
        # 退让期间每拍都由 _service_geofence_path_retry 提前 return，
        # 主循迹生成器不会推进。
        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
        self.get_logger().warn(
            f"[电子围栏] 起点已在余量带内（{shortfall:.2f}m < "
            f"{self.geofence_recovery_clearance_m:.2f}m），先向{plan['bearing']:.0f}°"
            f"短距离退让{plan['distance']:.2f}m后再重新规划"
        )
        return True

    def _finish_degenerate_escape(self) -> None:
        self._clear_degenerate_escape()
        self.nav_context["pause_reason"] = None
        self.nav_context["pre_pause_state"] = None
        self.nav_context["geofence_path_blocked_geometry_key"] = None
        self.nav_context["geofence_path_retry_count"] = 0
        self.nav_context["geofence_path_retry_until"] = 0.0
        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.publish_stop_speed()
        self.get_logger().warn("[电子围栏] 短距离退让完成，已退出余量带，重新规划恢复路线")

    def _abort_degenerate_escape(self, reason: str) -> None:
        self._clear_degenerate_escape()
        self.nav_context["nav_state"] = NavState.PAUSE
        self.publish_stop_speed()
        self.get_logger().error(
            f"[电子围栏] 短距离退让中止：{reason}，保持暂停等待人工处理"
        )

    def _service_degenerate_escape(self, now: float) -> bool:
        """推进短退让：先原地转到退让方位，再低速直行到目标点。"""
        if not self.nav_context.get("degenerate_escape_active"):
            return False
        target = self.nav_context.get("degenerate_escape_target")
        bearing = self.nav_context.get("degenerate_escape_bearing")
        deadline = float(
            self.nav_context.get("degenerate_escape_deadline") or 0.0
        )
        if target is None or bearing is None or not self.current_gps:
            self._abort_degenerate_escape("状态缺失")
            return True
        if self._is_calibration_boundary_active():
            self._abort_degenerate_escape("退让过程中触发边界传感器")
            return True
        if now > deadline:
            self._abort_degenerate_escape(
                f"退让超时{DEGENERATE_ESCAPE_TIMEOUT_SEC:.0f}s"
            )
            return True
        remaining = self._distance_between_lonlat(self.current_gps, target)
        if remaining <= DEGENERATE_ESCAPE_ARRIVE_M:
            self._finish_degenerate_escape()
            return True
        heading_error = self.get_heading_error(float(bearing))
        base = (
            DEGENERATE_ESCAPE_SPEED_RPM
            if abs(heading_error) <= DEGENERATE_ESCAPE_TURN_TOL_DEG else 0.0
        )
        turn = max(
            -DEGENERATE_ESCAPE_TURN_RPM,
            min(DEGENERATE_ESCAPE_TURN_RPM,
                heading_error * DEGENERATE_ESCAPE_HEADING_GAIN),
        )
        self._publish_motor_speed(-base + turn, base + turn, keep_brush=False)
        return True

    def _service_geofence_path_retry(self, now: float) -> bool:
        """Hold a blocked path stopped until its geometry actually changes."""
        if self.nav_context.get("pause_reason") != GEOFENCE_PATH_BLOCKED_PAUSE_REASON:
            return False
        if self.nav_context.get("geofence_path_blocked_terminal", False):
            self.publish_stop_speed()
            return True
        # 退化情形：起点自身已在余量带内，同一位置重规划永远无解。
        # 先做一段 0.30~0.50m 的短退让（该段单独用更小的余量），再重新规划。
        escape_service = getattr(self, "_service_degenerate_escape", None)
        if escape_service is not None and escape_service(now):
            return True
        escape_due = getattr(self, "_degenerate_escape_due", None)
        if escape_due is not None and escape_due(now):
            shortfall = self._degenerate_clearance_shortfall()
            plan = self._plan_degenerate_escape()
            if (shortfall is not None and plan is not None
                    and self._start_degenerate_escape(plan, now, shortfall)):
                return True
        blocked_key = self.nav_context.get("geofence_path_blocked_geometry_key")
        key_builder = getattr(self, "_geofence_blocked_geometry_key", None)
        if blocked_key is not None and key_builder is not None:
            if key_builder() == blocked_key:
                # 几何没有变化时不重试，避免同一不可行路径反复停车/校准。
                self.publish_stop_speed()
                last_log = float(self.nav_context.get(
                    "geofence_path_blocked_wait_log_time", 0.0
                ))
                if now - last_log >= 10.0:
                    self.nav_context["geofence_path_blocked_wait_log_time"] = now
                    self.get_logger().warn(
                        "[电子围栏] 阻断几何未变化，保持停车；"
                        "等待移动车辆、切换航点或重新AUTO"
                    )
                return True
        retry_until = float(
            self.nav_context.get("geofence_path_retry_until", 0.0) or 0.0
        )
        if now < retry_until:
            self.publish_stop_speed()
            return True
        decision = self._motion_resume_gate(now)
        if decision != "ok":
            if self._gate_resume_or_start_calibration(
                now, "路径阻断几何变化重试"
            ):
                return True
            self.publish_stop_speed()
            return True
        self._reset_heading_abnormal_tracking()
        resume_state = (
            self.nav_context.get("pre_pause_state") or NavState.WAYPOINT_MOVE
        )
        self.nav_context["nav_state"] = resume_state
        self.nav_context["pause_reason"] = None
        self.nav_context["pre_pause_state"] = None
        self.nav_context["geofence_path_blocked_geometry_key"] = None
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.get_logger().info(
            "[电子围栏] 阻断几何已变化，重新执行一次航段投影/直接线段规划"
        )
        return False

    def _pause_geofence_recovery_path_blocked(self, reason: str) -> bool:
        """Pause a rejected recovery segment and wait for a geometry change."""
        release_brush_hold = getattr(
            self, "_release_waypoint_recovery_brush_hold", None
        )
        if release_brush_hold is not None:
            release_brush_hold()
        self._reset_heading_abnormal_tracking()
        retry_count = int(self.nav_context.get("geofence_path_retry_count", 0)) + 1
        self.nav_context["geofence_path_retry_count"] = retry_count
        self.nav_context["geofence_path_blocked_reason"] = reason
        if reason == "post_calib_lateral_recovery_outside_allowed_region":
            correction_limit = float(self.nav_context.get(
                "post_calib_lateral_recovery_max_heading_deg",
                POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG,
            ))
            self.nav_context["post_calib_lateral_recovery_max_heading_deg"] = max(
                0.0, correction_limit - 5.0
            )
        if retry_count > GEOFENCE_PATH_MAX_RETRIES:
            if (
                reason in GEOFENCE_PATH_BLOCKED_REASONS
                and getattr(
                    self,
                    "_geofence_position_inside_allowed_region",
                    lambda: False,
                )()
            ):
                already_terminal = bool(self.nav_context.get(
                    "geofence_path_blocked_terminal", False
                ))
                self.nav_context["geofence_path_blocked_terminal"] = True
                self.nav_context["nav_state"] = NavState.PAUSE
                self.nav_context["pause_reason"] = (
                    GEOFENCE_PATH_BLOCKED_PAUSE_REASON
                )
                self.nav_context["pre_pause_state"] = (
                    self.nav_context.get("pre_pause_state")
                    or NavState.WAYPOINT_MOVE
                )
                self.nav_running = False
                self.multi_waypoint_generator = None
                self.publish_nav_state(NavState.PAUSE)
                self.publish_stop_speed()
                if not already_terminal:
                    hold_pub = getattr(self, "keyboard_control_pub", None)
                    if hold_pub is not None:
                        hold_msg = String()
                        hold_msg.data = "h"
                        hold_pub.publish(hold_msg)
                    self.get_logger().error(
                        "[电子围栏] 阻断几何已连续变化仍无法恢复，"
                        f"保持HOLD等待人工处理（第{retry_count}次阻断）"
                    )
                return False
            self.trip_geofence_stop(reason)
            return False

        key_builder = getattr(self, "_geofence_blocked_geometry_key", None)
        if key_builder is not None:
            self.nav_context["geofence_path_blocked_geometry_key"] = key_builder()
            self.nav_context["geofence_path_blocked_wait_log_time"] = 0.0
        current_state = self.nav_context.get("nav_state", NavState.WAYPOINT_MOVE)
        if current_state == NavState.PAUSE:
            current_state = (
                self.nav_context.get("pre_pause_state") or NavState.WAYPOINT_MOVE
            )
        self.nav_context["pre_pause_state"] = current_state
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pause_reason"] = GEOFENCE_PATH_BLOCKED_PAUSE_REASON
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_context["geofence_path_retry_until"] = (
            time.monotonic() + GEOFENCE_PATH_RETRY_DELAY_SEC
        )
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().warn(
            f"[电子围栏] 候选恢复路线未覆盖允许区域：{reason}，"
            f"保持停车；几何变化后重试"
            f"（第{retry_count}/{GEOFENCE_PATH_MAX_RETRIES}次）"
        )
        return True

    def trip_geofence_stop(self, reason: str) -> None:
        release_brush_hold = getattr(
            self, "_release_waypoint_recovery_brush_hold", None
        )
        if release_brush_hold is not None:
            release_brush_hold()
        already_latched = self.geofence_latched
        cancel_plan = getattr(self, "_cancel_geofence_planner_state", None)
        if cancel_plan is not None:
            cancel_plan()
        if reason == "outside_allowed_region":
            # 回边完成由安全余量和连续可信定位样本确认。不要再要求
            # 脱离后沿清扫方向前进1m，自动恢复次数仍跨轮次保留。
            self.nav_context["geofence_recovery_requires_motion"] = False
        # 真实越界在自动恢复预算内保持AUTO，直接执行回边；只有次数耗尽
        # 或非位置越界的安全类故障才切HOLD。
        attempts = int(self.nav_context.get("geofence_auto_recovery_attempts", 0))
        keep_auto_for_recovery = (
            reason == "outside_allowed_region"
            and self.current_control_mode == ControlMode.AUTO_CLEANING
            and not self.nav_context.get("geofence_auto_recovery_terminal", False)
            and attempts < GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS
        )
        self.geofence_recovery_active = False
        self.geofence_recovery = None
        self._publish_geofence_recovery_active(False)
        self.geofence_latched = True
        self.publish_geofence_recovery_ready(False)
        self.nav_running = False
        self.multi_waypoint_generator = None
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pause_reason"] = "geofence_stop"
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["geofence_auto_resume_allowed"] = keep_auto_for_recovery
        self.publish_stop_speed()
        self.nav_context["geofence_auto_recovery_stop_issued"] = True
        self.publish_nav_state(NavState.PAUSE)
        if not already_latched or self.current_control_mode == ControlMode.AUTO_CLEANING:
            if not keep_auto_for_recovery:
                hold_msg = String()
                hold_msg.data = "h"
                self.keyboard_control_pub.publish(hold_msg)
            fault_msg = Int16()
            fault_msg.data = ERROR_GEOFENCE_OUTSIDE
            self.geofence_fault_pub.publish(fault_msg)
            self.get_logger().error(
                f"[电子围栏] {'保持AUTO并' if keep_auto_for_recovery else '已请求HOLD并'}上报故障码: {ERROR_GEOFENCE_OUTSIDE}"
            )
        self.get_logger().error(f"[电子围栏] 已停车并锁定: {reason}")
        if keep_auto_for_recovery:
            self._begin_geofence_recovery(auto_trigger=True, reason=reason)
        elif self._geofence_position_inside_recovery_clearance():
            # 路径越界时车辆可能仍稳稳停在允许区域内，此时自动回边只会
            # 原地确认后再次执行同一条越界路径，必须直接转人工。
            self.nav_context["geofence_auto_recovery_pending"] = False
            self.nav_context["geofence_auto_recovery_terminal"] = True
            self.nav_context["geofence_auto_resume_allowed"] = False
            hold_msg = String()
            hold_msg.data = "h"
            self.keyboard_control_pub.publish(hold_msg)
            self.get_logger().error(
                "[电子围栏] 当前位置已在允许区域内且满足回边余量，"
                f"自动回边不会产生位移，保持HOLD等待人工处理（原因：{reason}）"
            )
        else:
            self._schedule_geofence_auto_recovery(reason)

    def _retry_geofence_recovery_blocked(
        self, recovery: dict, now: float, reason: str
    ) -> bool:
        """Retry a transient turn/direction block inside the same recovery."""
        retries = int(recovery.get("blocked_retries", 0))
        if retries >= GEOFENCE_RECOVERY_BLOCKED_RETRIES:
            return False
        recovery["blocked_retries"] = retries + 1
        recovery["retry_after"] = now + GEOFENCE_RECOVERY_BLOCKED_RETRY_DELAY_SEC
        recovery["phase"] = "WAIT"
        recovery["entered_drive"] = False
        recovery["drive_start_point"] = None
        recovery["inside_count"] = 0
        self.publish_stop_speed()
        self.get_logger().warn(
            f"[电子围栏] 回边{reason}，停车等待后重试 "
            f"{retries + 1}/{GEOFENCE_RECOVERY_BLOCKED_RETRIES}"
        )
        return True

    def _abort_geofence_recovery(self, reason: str) -> None:
        """Stop automatic retries for an unrecoverable recovery failure."""
        release_brush_hold = getattr(
            self, "_release_waypoint_recovery_brush_hold", None
        )
        if release_brush_hold is not None:
            release_brush_hold()
        self.nav_context["geofence_auto_recovery_terminal"] = True
        self.nav_context["geofence_auto_recovery_pending"] = False
        self.nav_context["geofence_auto_recovery_exhausted_logged"] = True
        self.get_logger().error(
            f"[电子围栏] 回边无法自动恢复：{reason}，保持HOLD等待人工处理"
        )
        self.trip_geofence_stop(reason)

    def _publish_geofence_recovery_active(self, active: bool) -> None:
        msg = Bool()
        msg.data = active
        self.geofence_recovery_active_pub.publish(msg)

    def _begin_geofence_recovery(
        self, auto_trigger: bool = False, reason: Optional[str] = None
    ) -> None:
        if not self.geofence_latched or self.geofence_recovery_active:
            return
        last_request = float(
            self.nav_context.get("geofence_auto_recovery_request_last_sent", 0.0)
            or 0.0
        )
        auto_reentry = (
            bool(self.nav_context.get("geofence_auto_recovery_request_sent", False))
            and time.monotonic() - last_request
            <= GEOFENCE_AUTO_RECOVERY_REQUEST_RETRY_SEC * 2.0
        )
        if (auto_reentry
                and self.nav_context.get("geofence_auto_recovery_terminal", False)):
            # 次数耗尽后仍在途的AUTO请求不得再启动回边。
            self.nav_context["geofence_auto_recovery_pending"] = False
            self.publish_stop_speed()
            hold_msg = String()
            hold_msg.data = "h"
            self.keyboard_control_pub.publish(hold_msg)
            self.get_logger().error(
                "[电子围栏] 自动恢复次数已耗尽，拒绝在途AUTO请求并保持HOLD"
            )
            return
        if not auto_reentry and not auto_trigger:
            # 人工切回AUTO视为新处理轮次，重新给足自动恢复预算。
            self._reset_geofence_auto_recovery_budget()
        if auto_trigger:
            attempts = int(
                self.nav_context.get("geofence_auto_recovery_attempts", 0)
            )
            if attempts >= GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS:
                self.nav_context["geofence_auto_recovery_pending"] = False
                self.nav_context["geofence_auto_recovery_terminal"] = True
                self.nav_context["geofence_auto_resume_allowed"] = False
                self.publish_stop_speed()
                hold_msg = String()
                hold_msg.data = "h"
                self.keyboard_control_pub.publish(hold_msg)
                self.get_logger().error(
                    "[电子围栏] 自动恢复次数已耗尽，保持HOLD等待人工处理"
                )
                return
            self.nav_context["geofence_auto_recovery_attempts"] = attempts + 1
            self.get_logger().warn(
                f"[电子围栏] 保持AUTO执行第{attempts + 1}次回边"
            )
        if self._auto_heading_gate_pending:
            # 回边自身会先转向恢复航向并校验误差，不再等待AUTO航向门控。
            self._auto_heading_gate_pending = False
            self._auto_heading_gate_start_time = None
            self.get_logger().info(
                "[电子围栏] 回边使用自身航向对准，跳过AUTO航向门控"
            )
        self.geofence_recovery_active = True
        self.nav_context["geofence_auto_recovery_pending"] = False
        self.nav_context["geofence_auto_recovery_request_sent"] = False
        self.nav_context["geofence_auto_recovery_request_last_sent"] = 0.0
        self.publish_geofence_recovery_ready(False)
        recovery_reason = reason or self.nav_context.get(
            "geofence_auto_recovery_reason"
        )
        requires_motion = bool(
            self.nav_context.get("geofence_recovery_requires_motion", False)
        )
        if recovery_reason == "outside_allowed_region":
            requires_motion = not self._geofence_position_inside_recovery_clearance()
            self.nav_context["geofence_recovery_requires_motion"] = requires_motion
        self.geofence_recovery = {
            "started": time.monotonic(),
            "phase": "WAIT",
            "last_sequence": self.gps_update_sequence,
            "inside_count": 0,
            # 真实位置越界且起点尚未安全回区时，必须实际行驶后才允许
            # CONFIRM 放行；人工接管或已在区内时不强制额外移动。
            "require_motion": requires_motion,
            "entered_drive": False,
            "drive_start_point": None,
            "motion_confirmed": False,
            "data_lost_since": None,
            "data_wait_total": 0.0,
            "path_distance_m": 0.0,
            "last_path_point": None,
            "max_position_jump_m": 0.0,
            "position_jump_count": 0,
            "blocked_retries": 0,
            "retry_after": None,
            "segment_recovery": False,
            "confirm_clearance": None,
            "segment_leg_clearances": None,
        }
        self.brush_active = False
        self._arrival_confirmation.reset()
        self.publish_stop_speed()
        self.get_logger().info("[电子围栏] 收到新的AUTO请求，等待安全条件后尝试回边")

    def _service_geofence_recovery(self, now: float) -> None:
        recovery = self.geofence_recovery
        if not recovery:
            self._abort_geofence_recovery("recovery_timeout")
            return
        if recovery.get("boundary_violation"):
            self._abort_geofence_recovery("recovery_boundary_violation")
            return
        current_lost = (
            now - float(recovery["data_lost_since"])
            if recovery.get("data_lost_since") is not None else 0.0
        )
        active_elapsed = (
            now - recovery["started"]
            - float(recovery.get("data_wait_total", 0.0))
            - max(0.0, current_lost)
        )
        if active_elapsed > 90.0:
            self._abort_geofence_recovery("recovery_timeout")
            return
        if self.nav_context.get("geofence_auto_recovery_terminal", False):
            # 次数耗尽后不得继续回边或再次打印“回边完成”。
            self.geofence_recovery_active = False
            self.geofence_recovery = None
            self.publish_stop_speed()
            hold_msg = String()
            hold_msg.data = "h"
            self.keyboard_control_pub.publish(hold_msg)
            self.get_logger().error(
                "[电子围栏] 自动恢复已终止，取消回边并保持HOLD"
            )
            return
        if (self.geofence_payload is None or not self.waypoints
                or self._position_guard.blocked or not self.rtk_solution_ready
                or not self._position_sample_trusted
                or not self.current_gps
                or self._fallback_age(now, self._position_trusted_time) > 0.5
                or self._fallback_age(now, self.last_wtrtk_time) > 0.5
                or self._fallback_age(now, self.last_io_time) > BOUNDARY_IO_MAX_AGE):
            lost_since = recovery.get("data_lost_since")
            if lost_since is None:
                recovery["data_lost_since"] = now
                lost_since = now
            if now - float(lost_since) > GEOFENCE_RECOVERY_DATA_LOST_MAX_SEC:
                self._abort_geofence_recovery("recovery_data_unavailable")
                return
            self.publish_stop_speed()
            return
        if recovery.get("data_lost_since") is not None:
            recovery["data_wait_total"] = (
                float(recovery.get("data_wait_total", 0.0))
                + max(0.0, now - float(recovery["data_lost_since"]))
            )
            recovery["data_lost_since"] = None
        retry_after = recovery.get("retry_after")
        if retry_after is not None:
            if now < float(retry_after):
                self.publish_stop_speed()
                return
            recovery["retry_after"] = None
        if self._boundary_motion_inhibited(now):
            self.trip_geofence_stop("recovery_motion_inhibited")
            return
        if self._boundary_stop_until is not None:
            self.trip_geofence_stop("recovery_boundary_triggered")
            return
        self._publish_geofence_recovery_active(True)
        recovery_point = self.latlon_to_utm(
            self.current_gps[1], self.current_gps[0]
        )
        previous_point = recovery.get("last_path_point")
        if previous_point is not None and self.gps_update_sequence != recovery.get(
                "last_sequence"):
            sample_distance = math.dist(recovery_point, previous_point)
            recovery["path_distance_m"] = (
                float(recovery.get("path_distance_m", 0.0))
                + max(0.0, sample_distance)
            )
            if sample_distance > 0.5:
                recovery["position_jump_count"] = int(
                    recovery.get("position_jump_count", 0)
                ) + 1
                recovery["max_position_jump_m"] = max(
                    float(recovery.get("max_position_jump_m", 0.0)),
                    sample_distance,
                )
                self.get_logger().warn(
                    f"[电子围栏] 回边定位跳变{sample_distance:.2f}m，"
                    f"累计路径{recovery['path_distance_m']:.2f}m，"
                    f"跳变次数{recovery['position_jump_count']}"
                )
        recovery["last_path_point"] = recovery_point
        if self.gps_update_sequence != recovery["last_sequence"]:
            recovery["last_sequence"] = self.gps_update_sequence
            base_clearance = self.geofence_recovery_target_clearance_m
            entry_clearance = (
                self.geofence_entry_pending
                and self.geofence_entry_payload is not None
                and point_allowed_with_clearance(
                    recovery_point,
                    self.geofence_entry_payload,
                    base_clearance,
                )
            )
            bridge_inside = self._point_in_bridge_corridor(
                recovery_point,
                self.geofence_payload,
                BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M,
            )
            inside_with_clearance = (
                self.check_geofence_position()
                and (
                    point_allowed_with_clearance(
                        recovery_point,
                        self.geofence_payload,
                        (
                            float(recovery.get("confirm_clearance"))
                            if recovery.get("segment_recovery")
                            and recovery.get("confirm_clearance") is not None
                            else base_clearance
                        ),
                    )
                    or entry_clearance
                    or bridge_inside
                )
            )
            if recovery.get("require_motion") and not recovery.get("motion_confirmed"):
                inside_with_clearance = False
            recovery["inside_count"] = (
                recovery["inside_count"] + 1 if inside_with_clearance else 0
            )
        can_confirm = (
            not recovery.get("require_motion", False)
            or recovery.get("motion_confirmed", False)
        )
        if recovery["inside_count"] and can_confirm:
            if recovery["phase"] != "CONFIRM":
                recovery["phase"] = "CONFIRM"
                self.publish_stop_speed()
            if (recovery["inside_count"] >= 3
                    and self._boundary_chassis_stopped()):
                if not self._geofence_recovery_resume_path_safe(
                    recovery_point,
                    (
                        (recovery.get("segment_leg_clearances") or [None])[-1]
                        if recovery.get("segment_recovery") else None
                    ),
                ):
                    self.trip_geofence_stop("recovery_resume_path_not_safe")
                    return
                self.geofence_latched = False
                self.geofence_outside_count = 0
                self.geofence_recovery_active = False
                self.geofence_recovery = None
                # 回边完成即重新开始航向异常计时，避免回边前的15秒计时
                # 在恢复后立即触发错误码8。
                self.heading_abnormal_start_time = None
                self.heading_timed_out = False
                self.nav_context["angle_abnormal_count"] = 0
                self.nav_context["bridge_recovery_heading_guard"] = (
                    self.current_waypoint_idx > 0
                    and self._is_bridge_area_name(
                        self.get_cleaning_area_for_waypoint()
                    )
                )
                # 新一轮回边重新武装直行窗口，不带上一轮的残余距离。
                self.nav_context["bridge_recovery_straight_armed"] = False
                self.nav_context["bridge_recovery_straight_start_distance"] = None
                self.nav_context["bridge_recovery_straight_start_time"] = None
                self.nav_context["nav_state"] = NavState.INITIAL_MOVE if self.current_waypoint_idx == 0 else NavState.WAYPOINT_MOVE
                self.nav_context["pause_reason"] = None
                self.nav_context["pre_pause_state"] = None
                # 越界前的越点恢复/force-bearing 目标可能仍在围栏外，
                # 不能原样续用；清除后从当前位置重新规划安全回线。
                self.nav_context["waypoint_recovery_pending"] = True
                self.nav_context["waypoint_projection_pending"] = False
                self.nav_context["waypoint_recovery_overshoot"] = False
                self.nav_context["waypoint_low_clearance_active"] = False
                self.nav_context["recovery_leg"] = None
                self.nav_context["waypoint_recovery_active"] = False
                self.nav_context["waypoint_recovery_aligned"] = False
                self.nav_context["waypoint_recovery_direction"] = None
                self.nav_context["waypoint_recovery_intermediate"] = None
                self.nav_context["waypoint_recovery_leg_clearance_m"] = None
                self.nav_context["waypoint_recovery_leg_clearances"] = None
                self.nav_context["waypoint_recovery_leg_target"] = None
                self.nav_context["waypoint_recovery_outside_leg"] = False
                self._release_waypoint_recovery_brush_hold()
                self.nav_context["force_bearing_mode"] = False
                self.nav_context["force_bearing_target"] = None
                self.nav_context["force_bearing_recalib_count"] = 0
                self.nav_context["force_bearing_min_distance"] = float("inf")
                self.nav_context["distance_increase_count"] = 0
                self.nav_context["geofence_recovery_path"] = None
                self.nav_context["geofence_recovery_path_index"] = 0
                self._arrival_confirmation.reset()
                self.stanley_path_start = self.stanley_path_direction = None
                self.multi_waypoint_generator = None
                self.nav_running = False
                if self.current_gps:
                    self.nav_context["geofence_auto_recovery_progress_origin"] = tuple(
                        self.current_gps
                    )
                    self.nav_context["geofence_auto_recovery_progress_sequence"] = (
                        self.gps_update_sequence
                    )
                # 回边期间不应把恢复前的航向异常计时带入新航段，否则
                # 恢复后约15秒会再次上报8并打断当前校准。
                self.heading_abnormal_start_time = None
                self.heading_timed_out = False
                self.nav_context["angle_abnormal_count"] = 0
                self.publish_geofence_recovery_ready(True)
                completed = Bool()
                completed.data = True
                self.geofence_recovery_complete_pub.publish(completed)
                self.publish_nav_state(self.nav_context["nav_state"])
                remaining_attempts = int(self.nav_context.get(
                    "geofence_auto_recovery_attempts", 0
                ))
                self.get_logger().info(
                    "[电子围栏] 回边完成，恢复当前航点；"
                    f"安全前进{GEOFENCE_AUTO_RECOVERY_PROGRESS_RESET_M:.1f}m后"
                    f"才重置恢复次数（当前{remaining_attempts}/"
                    f"{GEOFENCE_AUTO_RECOVERY_MAX_ATTEMPTS}）"
                )
            return
        if recovery["phase"] == "CONFIRM":
            recovery["phase"] = "WAIT"
        if recovery["phase"] == "WAIT":
            if not self._boundary_chassis_stopped():
                self.publish_stop_speed()
                return
            point = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
            safety_payload = self._geofence_recovery_safety_payload()
            segment_info = None
            target_is_bridge = False
            has_known_segment = (
                getattr(self, "stanley_path_start", None) is not None
                or self.current_waypoint_idx > 0
            )
            if has_known_segment:
                try:
                    waypoint = self.waypoints[self.current_waypoint_idx]
                    waypoint_utm = self.latlon_to_utm(
                        waypoint[1], waypoint[0]
                    )
                    segment_info = self._segment_recovery_analysis(
                        point,
                        waypoint_utm,
                        allow_outside_start=True,
                        payload=safety_payload,
                    )
                except (IndexError, TypeError, ValueError, OverflowError):
                    segment_info = None
            if segment_info is not None:
                target = segment_info["target"]
                target_is_bridge = self._point_in_bridge_corridor(
                    target,
                    safety_payload,
                    BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M,
                )
                if (not target_is_bridge
                        and segment_info["target_clearance"] + 1e-9
                        < self.geofence_recovery_clearance_m):
                    # 普通区域内的真实越界回边至少要有 0.15m 余量；
                    # 更低余量留给航点低余量接回，不用于 1024 回边。
                    segment_info = None
            if segment_info is not None:
                recovery["segment_recovery"] = True
                recovery["confirm_clearance"] = (
                    BRIDGE_RECOVERY_CONFIRM_CLEARANCE_M
                    if target_is_bridge else max(
                        self.geofence_recovery_clearance_m,
                        segment_info["target_clearance"],
                    )
                )
                recovery["segment_leg_clearances"] = list(
                    segment_info["leg_clearances"]
                )
                self.get_logger().warn(
                    "[电子围栏] 真实越界采用航段投影回边："
                    f"目标余量{segment_info['target_clearance']:.2f}m，"
                    f"起点在围栏外={segment_info['outside_start']}"
                )
            else:
                recovery["segment_recovery"] = False
                recovery["confirm_clearance"] = None
                target = nearest_recovery_target(
                    point,
                    safety_payload,
                    self._geofence_recovery_target_clearance(),
                )
                bridge_reentry = False
                bridge = None
                if (target is None or math.hypot(
                        target[0] - point[0],
                        target[1] - point[1]) > SEGMENT_RECOVERY_MAX_DISTANCE_M):
                    bridge_target = self._nearest_bridge_recovery_target(
                        point, safety_payload, BRIDGE_REENTRY_MAX_DIST
                    )
                    if bridge_target is None:
                        self._abort_geofence_recovery(
                            "recovery_target_unavailable_or_too_far"
                        )
                        return
                    target, bridge = bridge_target
                    bridge_reentry = True
                if bridge_reentry:
                    if not self._bridge_reentry_path_allowed(
                            point, target, bridge, safety_payload):
                        self._abort_geofence_recovery(
                            "recovery_path_not_in_surveyed_area"
                        )
                        return
                elif not segment_allowed_by_payload(
                    point, target, safety_payload
                ):
                    self._abort_geofence_recovery(
                        "recovery_path_not_in_surveyed_area"
                    )
                    return
            bearing = math.degrees(math.atan2(target[0] - point[0], target[1] - point[1]))
            recovery["heading"], recovery["direction"] = select_geofence_recovery_heading(self.imu_yaw, bearing)
            # 大角度转向按现有校准分段执行，避免窄桥内一次连续大转角打滑。
            final_heading = recovery["heading"]
            heading_error = self.get_heading_error(final_heading)
            segment_deg = float(getattr(
                self, "calib_segment_turn_deg", CALIB_SEGMENT_TURN_DEG
            ))
            if abs(heading_error) > segment_deg:
                recovery["turn_final_heading"] = final_heading
                step = math.copysign(segment_deg, heading_error)
                recovery["heading"] = self.normalize_angle(self.imu_yaw + step)
            else:
                recovery["turn_final_heading"] = None
            recovery["origin"] = point
            recovery["target"] = target
            recovery["phase"] = "TURN"
            self.nav_context["nav_state"] = "GEOFENCE_RECOVERY"
            self.nav_context["pause_reason"] = None
            self.publish_nav_state("GEOFENCE_RECOVERY")
        point = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
        origin_distance = math.hypot(
            point[0] - recovery["origin"][0],
            point[1] - recovery["origin"][1],
        )
        target = recovery.get("target")
        remaining = (
            math.hypot(point[0] - target[0], point[1] - target[1])
            if target is not None else float("inf")
        )
        # 已到达目标时不再用起点直线距离中止，避免 1.01m 这类过冲误判。
        if (origin_distance > SEGMENT_RECOVERY_MAX_DISTANCE_M
                and remaining > GEOFENCE_RECOVERY_TARGET_TOLERANCE_M):
            self.get_logger().error(
                "[电子围栏] 回边距离超限："
                f"起点直线={origin_distance:.2f}m，"
                f"上限={SEGMENT_RECOVERY_MAX_DISTANCE_M:.2f}m，"
                f"累计路径={float(recovery.get('path_distance_m', 0.0)):.2f}m，"
                f"最大定位跳变={float(recovery.get('max_position_jump_m', 0.0)):.2f}m，"
                f"跳变次数={int(recovery.get('position_jump_count', 0))}"
            )
            self._abort_geofence_recovery("recovery_distance_exceeded")
            return
        if (recovery.get("entered_drive") and target is not None
                and remaining > GEOFENCE_RECOVERY_TARGET_TOLERANCE_M):
            # 终点法平面后的距离会重新变大，不能照旧沿锁定航向倒车。
            origin = recovery["origin"]
            if sum((b - x) * (b - a) for a, b, x in zip(origin, target, point)) <= 0:
                self._abort_geofence_recovery("recovery_target_passed")
                return
        if recovery.get("entered_drive") and not recovery.get("motion_confirmed"):
            # 回边运动确认只使用 RTK 位移；里程计在打滑/原地转向时会为零，
            # 不能作为放行条件。
            start = recovery.get("drive_start_point")
            if start is not None:
                target = recovery.get("target")
                length = math.dist(start, target) if target is not None else 0.0
                moved = (sum((x - a) * (b - a) for x, a, b in zip(point, start, target))
                         / length if length > 1e-9 else 0.0)
                at_target = (
                    target is not None
                    and math.hypot(
                        point[0] - target[0], point[1] - target[1]
                    ) <= GEOFENCE_RECOVERY_TARGET_TOLERANCE_M
                )
                if (moved >= GEOFENCE_RECOVERY_MIN_DRIVE_DISTANCE
                        or (at_target
                            and moved >= SEGMENT_RECOVERY_MIN_MOVE_M)):
                    recovery["motion_confirmed"] = True
                    self.get_logger().info(
                        f"[电子围栏] 回边已实际移动{moved:.2f}m"
                        "（RTK确认），允许确认回边完成"
                    )
        error = self.get_heading_error(recovery["heading"])
        if recovery["phase"] == "TURN":
            if abs(error) <= 2.0:
                final_heading = recovery.get("turn_final_heading")
                if (
                    final_heading is not None
                    and abs(self.normalize_angle(
                        float(final_heading) - recovery["heading"]
                    )) > 2.0
                ):
                    # 分段转向：每段最多 segment_deg，段间停车。
                    segment_deg = float(getattr(
                        self, "calib_segment_turn_deg", CALIB_SEGMENT_TURN_DEG
                    ))
                    remaining = self.get_heading_error(float(final_heading))
                    step = math.copysign(
                        min(segment_deg, abs(remaining)), remaining
                    )
                    recovery["heading"] = self.normalize_angle(
                        self.imu_yaw + step
                    )
                    recovery["phase"] = "TURN_SETTLE"
                    recovery["blocked_retries"] = 0
                    self.publish_stop_speed()
                    return
                recovery["phase"] = "SETTLE"
                recovery["blocked_retries"] = 0
                self.publish_stop_speed()
                return
            if self._boundary_blocks_motion("TURN"):
                if self._retry_geofence_recovery_blocked(
                        recovery, now, "转向受阻"):
                    return
                self.trip_geofence_stop("recovery_turn_blocked")
                return
            speed = (
                -GEOFENCE_RECOVERY_TURN_SPEED
                if error > 0
                else GEOFENCE_RECOVERY_TURN_SPEED
            )
            self._publish_geofence_recovery_active(True)
            # 电机对称安装：左右轮同向为转向。
            self._publish_motor_speed(speed, speed)
            return
        if recovery["phase"] == "TURN_SETTLE":
            if not self._boundary_chassis_stopped():
                self.publish_stop_speed()
                return
            recovery["phase"] = "TURN"
            return
        if recovery["phase"] == "SETTLE":
            if not self._boundary_chassis_stopped():
                self.publish_stop_speed()
                return
            recovery["phase"] = "DRIVE"
        if not recovery.get("entered_drive"):
            recovery["entered_drive"] = True
            recovery["drive_start_point"] = point
        if abs(error) > 10.0 or self._boundary_blocks_motion(recovery["direction"]):
            if self._retry_geofence_recovery_blocked(
                    recovery, now, "方向受阻"):
                return
            self.trip_geofence_stop("recovery_heading_or_direction_blocked")
            return
        target = recovery.get("target")
        speed_scale = 1.0
        if target is not None:
            remaining = math.hypot(point[0] - target[0], point[1] - target[1])
            if remaining <= GEOFENCE_RECOVERY_TARGET_TOLERANCE_M:
                # 到点先停车，等待 3 个新样本和停稳确认，避免冲过目标。
                self.publish_stop_speed()
                return
            if remaining < LOW_DISTANCE:
                speed_scale = max(0.3, remaining / LOW_DISTANCE * 0.7)
        speed = LINEAR_SPEED_BASE * speed_scale
        if recovery["direction"] != "FORWARD":
            speed = -speed
        self._publish_geofence_recovery_active(True)
        # 电机对称安装：左右轮反向为直行。
        self._publish_motor_speed(-speed, speed)

    def update_boundary_parameter(self, params):
        """
        ROS2动态参数回调函数：监听参数修改, 实时更新对应成员变量
        运行中修改参数后, 立刻生效, 无需重启节点
        """
        updates = {}
        for param in params:
            if param.name == 'is_boundary_triggered':
                # 强制更新类成员变量
                self.is_boundary_triggered = param.value
                # 打印日志, 方便调试查看修改结果
                if self.is_boundary_triggered:
                    self.get_logger().warn(f"✅ [手动设置] 开启边界触发：self.is_boundary_triggered = {self.is_boundary_triggered}")
                else:
                    self.get_logger().info(f"✅ [手动设置] 关闭边界触发：self.is_boundary_triggered = {self.is_boundary_triggered} (强制屏蔽传感器矫正)")
            elif param.name == "enable_calib_position_correction":
                updates[param.name] = bool(param.value)
            elif param.name == "enable_calib_slip_compensation":
                updates[param.name] = bool(param.value)
            elif param.name in {
                "enable_geofence", "enable_io_timeout_protection",
                "enable_wtrtk_auto_restart",
                "enable_geofence_candidate_path_planning",
            }:
                updates[param.name] = bool(param.value)
            elif param.name == "calib_segment_turn_deg":
                value = float(param.value)
                if not math.isfinite(value) or not 5.0 <= value <= 90.0:
                    return SetParametersResult(
                        successful=False,
                        reason="calib_segment_turn_deg must be within [5, 90]",
                    )
                updates[param.name] = value
            elif param.name == "calib_position_correction_trigger_m":
                value = float(param.value)
                if not math.isfinite(value) or not 0.05 <= value <= 1.0:
                    return SetParametersResult(
                        successful=False,
                        reason=(
                            "calib_position_correction_trigger_m must be "
                            "within [0.05, 1.0]"
                        ),
                    )
                updates[param.name] = value
            elif param.name in {
                "geofence_recovery_clearance_m",
                "geofence_recovery_target_clearance_m",
                "initial_move_suppression_distance_m",
                "boundary_cycle_reset_distance_m",
                "boundary_clearance_distance_m",
                "stanley_k_path", "stanley_k_near_target",
                "rtk_correction_ratio", "rtk_max_correction",
                "wtrtk_auto_restart_drift_timeout_sec",
                "wtrtk_auto_restart_angle_limit_deg",
                "post_calib_lateral_recovery_trigger_m",
            }:
                value = float(param.value)
                if not math.isfinite(value) or value < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f"{param.name} must be finite and non-negative",
                    )
                updates[param.name] = value

        # 回调在构造函数早期注册，声明参数时会先于成员初始化触发，需容忍尚未赋值的成员。
        if "geofence_recovery_target_clearance_m" in updates:
            clearance = updates.get(
                "geofence_recovery_clearance_m",
                getattr(self, "geofence_recovery_clearance_m", 0.0),
            )
            if updates["geofence_recovery_target_clearance_m"] < clearance:
                return SetParametersResult(
                    successful=False,
                    reason="geofence recovery target clearance must be >= path clearance",
                )
        elif "geofence_recovery_clearance_m" in updates:
            target = getattr(self, "geofence_recovery_target_clearance_m", None)
            if target is not None and target < updates["geofence_recovery_clearance_m"]:
                return SetParametersResult(
                    successful=False,
                    reason="path clearance cannot exceed target clearance",
                )

        for name, value in updates.items():
            setattr(self, name, value)
            self.get_logger().info(f"[动态参数] {name}={value}")
        # 必须返回成功状态
        return SetParametersResult(successful=True)
    def get_boundary_correct_speed(self, triggering_sensors=None):
        """确认触发后有界直线脱离，回正前重新检查四路传感器。"""
        now = time.monotonic()
        if not self.boundary_correct_locked:
            if triggering_sensors:
                self._start_boundary_correction(now, triggering_sensors)
            return (0.0, 0.0)

        if now - self.boundary_correction_start_time > BOUNDARY_CORRECTION_TIMEOUT:
            self._reset_boundary_correction()
            self._pause_boundary_retreat_timeout(RetreatResult.P1_TIMEOUT, "边界矫正")
            return (0.0, 0.0)

        blocked = self._get_live_blocked_directions()
        if self.boundary_correct_state == BoundaryCorrectState.BACKING:
            direction = self.boundary_correct_direction
            if direction in blocked:
                self._reset_boundary_correction()
                self._pause_boundary_retreat_timeout(RetreatResult.P2_BACK_BLOCKED, "边界矫正")
                return (0.0, 0.0)
            waiting_to_move = (
                self.boundary_correct_start_time is None or self._boundary_stop_stamp_ns is not None
            )
            if waiting_to_move and not self._boundary_chassis_stopped():
                return (0.0, 0.0)
            if self.boundary_correct_start_time is None:
                self.boundary_correct_start_time = now
            if (not self.rtk_solution_ready or not self._position_sample_trusted
                    or self._fallback_age(now, self._position_trusted_time) > 0.5):
                self.boundary_correct_clear_since = None
                self.publish_stop_speed()
                return (0.0, 0.0)
            clearance = self._boundary_correction_clearance()
            if self._active_boundary_sensor_names():
                self.boundary_correct_clear_since = None
            elif self.boundary_correct_clear_since is None:
                self.boundary_correct_clear_since = now
            if (now - self.boundary_correct_start_time >= self.BOUNDARY_BACK_DURATION
                    and clearance >= self.boundary_clearance_distance_m):
                if (self.boundary_correct_clear_since is not None
                        and now - self.boundary_correct_clear_since >= 0.3):
                    self.boundary_correct_state = BoundaryCorrectState.RETURNING
                    self.get_logger().info(
                        f"[RTKNav] 边界脱困完成：方向={direction}，"
                        f"投影退距={clearance:.2f}m，耗时={now - self.boundary_correct_start_time:.1f}s"
                    )
                return (0.0, 0.0)
            if self.enable_geofence:
                try:
                    point = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
                    heading = math.radians(self.boundary_trigger_yaw)
                    sign = 1.0 if direction == "FORWARD" else -1.0
                    remaining = max(0.0, self.boundary_clearance_distance_m - clearance)
                    target = (point[0] + sign * math.sin(heading) * remaining,
                              point[1] + sign * math.cos(heading) * remaining)
                    permitted = self.geofence_payload is not None and segment_allowed_by_payload(
                        point, target, self.geofence_payload
                    )
                except (TypeError, ValueError, IndexError, OverflowError):
                    permitted = False
                if not permitted:
                    self.trip_geofence_stop("boundary_correction_outside_allowed_region")
                    return (0.0, 0.0)
            speed = self.correct_speed_scale * LINEAR_SPEED_BASE
            return (-speed, speed) if direction == "FORWARD" else (speed, -speed)

        heading_error = self.get_heading_error(self.boundary_trigger_yaw)
        if abs(heading_error) <= RTK_HEADING_TOLERANCE:
            if not self._boundary_chassis_stopped():
                return (0.0, 0.0)
            self.get_logger().info("[RTKNav] 边界矫正完成，恢复正常导航")
            cycle_exhausted = self._record_boundary_cycle()
            self._reset_boundary_correction()
            if cycle_exhausted:
                self._pause_boundary_cycle_exhausted("边界矫正")
            return (0.0, 0.0)
        if ("TURN" in blocked or (self._boundary_stop_stamp_ns is not None
                                  and not self._boundary_chassis_stopped())):
            return (0.0, 0.0)
        turn_speed = self.get_adaptive_turn_speed(abs(heading_error))
        correction = self.get_speed_correction(self.boundary_trigger_yaw)
        min_turn_speed = 3.342254  # 输出轴 r/min，克服静摩擦。
        if heading_error > 0.0:
            speed = -max(turn_speed - correction, min_turn_speed)
        else:
            speed = max(turn_speed + correction, min_turn_speed)
        return (speed, speed)

    def _boundary_correction_clearance(self) -> float:
        """沿已选安全方向计算相对触发位置的实际投影退距。"""
        origin = self.boundary_correct_start_position
        if origin is None or not self.current_gps:
            return 0.0
        try:
            start = self.latlon_to_utm(origin[1], origin[0])
            current = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
            if not all(math.isfinite(value) for value in (*start, *current, self.boundary_trigger_yaw)):
                return 0.0
            heading = math.radians(self.boundary_trigger_yaw)
            forward = math.sin(heading), math.cos(heading)
            if self.boundary_correct_direction == "BACKWARD":
                forward = -forward[0], -forward[1]
            return max(
                0.0,
                (current[0] - start[0]) * forward[0]
                + (current[1] - start[1]) * forward[1],
            )
        except (TypeError, ValueError, IndexError, OverflowError):
            return 0.0

    def _start_boundary_correction(self, now: float, triggering_sensors):
        """转向受触边限制时，优先向触发位置的反方向直线脱离。"""
        blocked = self._get_live_blocked_directions()
        front_triggered = self._boundary_sensors_for_motion("FORWARD", triggering_sensors)
        preferred = "BACKWARD" if front_triggered else "FORWARD"
        if preferred in blocked:
            self._pause_boundary_retreat_timeout(RetreatResult.P1_NO_SAFE_CANDIDATE, "边界矫正")
            return
        if (not self.rtk_solution_ready or not self._position_sample_trusted
                or self._fallback_age(now, self._position_trusted_time) > 0.5
                or not self.current_gps or not math.isfinite(self.imu_yaw)):
            self._pause_boundary_retreat_timeout(RetreatResult.P1_SENSOR_BLOCKED, "边界矫正定位无效")
            return

        sensor_signature = tuple(sorted(triggering_sensors))
        trigger_pos = tuple(self.current_gps[:2]) if self.current_gps else None
        if (sensor_signature != self.boundary_cycle_sensor_signature
                or self._boundary_cycle_moved_away(trigger_pos)):
            self.boundary_cycle_count = 0
            self.boundary_cycle_sensor_signature = sensor_signature
            self.boundary_cycle_anchor = trigger_pos
        elif getattr(self, "boundary_cycle_anchor", None) is None:
            self.boundary_cycle_anchor = trigger_pos

        self.boundary_trigger_yaw = self.imu_yaw
        self.boundary_correct_start_position = (
            tuple(self.current_gps[:2]) if self.current_gps else None
        )
        self.boundary_correct_clear_since = None
        self.boundary_correction_start_time = now
        self.boundary_correct_start_time = None
        self.boundary_correct_direction = preferred
        self.boundary_correct_state = BoundaryCorrectState.BACKING
        self.boundary_correct_locked = True
        self.nav_context["angle_abnormal_count"] = 0
        self.heading_abnormal_start_time = None
        self.heading_timed_out = False
        self.get_logger().info(f"[RTKNav] 边界矫正启动：{sensor_signature}，直线脱困方向={preferred}")
        self.publish_stop_speed()

    @staticmethod
    def _boundary_sensors_for_motion(motion, sensors):
        if motion == "FORWARD":
            return sensors & {"mid_left", "mid_right"}
        if motion == "BACKWARD":
            return sensors & {"back_left", "back_right"}
        return sensors if motion == "TURN" else set()

    def _raw_boundary_sensor_names(self):
        return {
            name for name in ("mid_left", "mid_right", "back_left", "back_right")
            if getattr(self, name)
        }

    def _active_boundary_sensor_names(self):
        """返回当前原始或确认触发的传感器集合。"""
        return self.confirmed_sensors | self._raw_boundary_sensor_names()

    def _record_boundary_cycle(self) -> bool:
        """记录完整的边界矫正周期，返回是否达到暂停上限。"""
        # Lock the trigger group at correction start; live IO may fluctuate while locked.
        sensor_signature = self.boundary_cycle_sensor_signature
        if not sensor_signature:
            active_sensors = self._active_boundary_sensor_names()
            sensor_signature = tuple(sorted(active_sensors))
            self.boundary_cycle_sensor_signature = sensor_signature
        if not sensor_signature:
            return False

        self.boundary_cycle_count += 1
        self.get_logger().warn(
            f"[RTKNav] 边界矫正周期完成：{list(sensor_signature) or '未知传感器'} "
            f"第{self.boundary_cycle_count}/{BOUNDARY_CYCLE_MAX}次"
        )
        return self.boundary_cycle_count >= BOUNDARY_CYCLE_MAX

    def _boundary_cycle_moved_away(self, trigger_pos) -> bool:
        """新触发点是否已远离本轮首次触发点（远离则视为新的边界位置）。"""
        anchor = getattr(self, "boundary_cycle_anchor", None)
        if anchor is None or trigger_pos is None:
            return False
        ax, ay = self.latlon_to_utm(anchor[1], anchor[0])
        tx, ty = self.latlon_to_utm(trigger_pos[1], trigger_pos[0])
        limit = getattr(self, "boundary_cycle_reset_distance_m", 1.0)
        return math.hypot(tx - ax, ty - ay) > limit

    def _reset_boundary_cycle_tracking(self):
        """在航点切换或人工处理后清空连续边界周期计数。"""
        self.boundary_cycle_count = 0
        self.boundary_cycle_sensor_signature = ()
        self.boundary_cycle_anchor = None

    def _pause_boundary_cycle_exhausted(self, label: str) -> None:
        """局部边界矫正连续无效时停车，等待人工处理。"""
        if (
            self.nav_context.get("nav_state") == NavState.PAUSE
            and self.nav_context.get("pause_reason") == "boundary_cycle_exhausted"
        ):
            return

        pre_pause_state = self.nav_context.get("nav_state", NavState.WAYPOINT_MOVE)
        self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.nav_context["calib_generator"] = None
        self.nav_context["calibration_active"] = False
        self.nav_context["calib_origin"] = None
        self.nav_context["retreat_enabled"] = False
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = pre_pause_state
        self.nav_context["pause_reason"] = "boundary_cycle_exhausted"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_running = False
        self._reset_boundary_correction()
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(
            f"[RTKNav] {label}边界矫正连续{BOUNDARY_CYCLE_MAX}个周期仍未脱困，"
            "已停车并进入PAUSE等待人工处理"
        )

    def _reset_boundary_correction(self):
        """清空所有边界矫正状态，回到 IDLE。"""
        self.boundary_correct_state = BoundaryCorrectState.IDLE
        self.boundary_correct_start_time = None
        self.boundary_correct_direction = None
        self.boundary_correct_locked = False
        self.boundary_trigger_yaw = 0.0
        self.boundary_correct_start_position = None
        self.boundary_correct_clear_since = None
        self.boundary_slow_since = None
        self.boundary_slow_sensor = None
        self.boundary_correction_start_time = None
        self.boundary_active_since = None
        self.boundary_clear_since = None
        self.boundary_active_signature = None
        # 不在此处清零周期计数：矫正结束时传感器通常已释放，清零会使上限失效。
        # 计数由航点到达/导航重置/远离首次触发点负责清零。

    def _blocked_boundary_actions(self, sensors):
        return {
            motion for motion in ("FORWARD", "BACKWARD", "TURN")
            if self._boundary_sensors_for_motion(motion, sensors)
        }

    def _update_blocked_directions(self):
        old = self.blocked_directions
        self.blocked_directions = self._blocked_boundary_actions(self.confirmed_sensors)
        if old != self.blocked_directions:
            self.get_logger().info(
                f"[RTKNav] 禁止动作更新：{sorted(old)} → {sorted(self.blocked_directions)}，"
                f"confirmed={sorted(self.confirmed_sensors)}")

    def _is_calibration_boundary_active(self) -> bool:
        """普通原地校准检查四路，沿用桥架屏蔽对新原始触发的例外。"""
        suppression_active = self._is_ultrasonic_suppression_allowed()
        return (
            self.boundary_correct_locked
            or bool(self.confirmed_sensors)
            or (not suppression_active and bool(self._raw_boundary_sensor_names()))
        )

    def _get_live_blocked_directions(self):
        """同时检查当前原始 IO 和仍处于释放去抖中的确认状态。"""
        return self._blocked_boundary_actions(self._active_boundary_sensor_names())

    def _is_retreat_turn_blocked(self, target_heading: float) -> bool:
        """需要原地转向时，任一路触发均禁止起转或继续转动。"""
        return (
            abs(self.get_heading_error(target_heading)) > RTK_HEADING_TOLERANCE
            and "TURN" in self._get_live_blocked_directions()
        )

    def _apply_travel_boundary(self, left_speed: float, right_speed: float):
        """首点和正常循迹的轮速在下发前按当前动作检查。"""
        if self.boundary_correct_locked:
            return self.get_boundary_correct_speed()

        motion = self._get_motion_direction_from_speed(left_speed, right_speed)
        confirmed = self._boundary_sensors_for_motion(motion, self.confirmed_sensors)
        suppression_active = self._is_ultrasonic_suppression_allowed()
        raw = self._boundary_sensors_for_motion(motion, self._raw_boundary_sensor_names())
        if confirmed & raw:
            return self.get_boundary_correct_speed(confirmed & raw)
        if confirmed or (raw and not suppression_active):
            self.publish_stop_speed()
            return (0.0, 0.0)
        return (left_speed, right_speed)

    def _get_motion_direction_from_speed(self, left_speed: float, right_speed: float) -> Optional[str]:
        """轻微差速沿平移方向保护，急弯也检查车身两端的扫掠区域。"""
        slow, fast = sorted((abs(left_speed), abs(right_speed)))
        if not fast:
            return None
        if slow <= fast * BOUNDARY_TIGHT_ARC_WHEEL_RATIO:
            return "TURN"
        if left_speed < 0 < right_speed:
            return "FORWARD"
        if right_speed < 0 < left_speed:
            return "BACKWARD"
        return "TURN"

    def _boundary_drive_feedback_status(self) -> Tuple[str, float, float, float]:
        """诊断停车确认失败原因：missing/stale/moving/stopped，附带样本时效与速度。

        仅用于日志区分"反馈断流"与"反馈正常但底盘仍在减速"，不参与安全判定。
        """
        stop_stamp = self._boundary_stop_stamp_ns
        sample_stamp = self._boundary_drive_stamp_ns
        linear, angular = self._boundary_drive_velocity
        if not sample_stamp:
            return ("missing", float("nan"), linear, angular)
        age = (self.get_clock().now().nanoseconds - sample_stamp) / 1e9
        if stop_stamp is None or sample_stamp <= stop_stamp:
            # 仍只有停车指令之前的样本：若样本本身也已过期，说明话题断流。
            status = "stale" if age > BOUNDARY_DRIVE_FEEDBACK_MAX_AGE else "pre_stop"
            return (status, age, linear, angular)
        if not 0.0 <= age <= BOUNDARY_DRIVE_FEEDBACK_MAX_AGE:
            return ("stale", age, linear, angular)
        if (abs(linear) > BOUNDARY_STOP_LINEAR_MPS
                or abs(angular) > BOUNDARY_STOP_ANGULAR_RAD_S):
            return ("moving", age, linear, angular)
        return ("stopped", age, linear, angular)

    def _boundary_chassis_stopped(self) -> bool:
        """用停车后且仍新鲜的实际轮速反馈确认线速度和角速度。

        静止时部分电机不再刷新反馈时间戳，若只比较采样时间戳会永远停在
        pre_stop。此时允许使用停车指令之后新收到的 /motor/drive_twist
        消息（接收时间新鲜且速度为零）确认停稳。
        """
        stop_stamp = self._boundary_stop_stamp_ns
        sample_stamp = self._boundary_drive_stamp_ns
        linear, angular = self._boundary_drive_velocity
        now_ns = self.get_clock().now().nanoseconds
        if stop_stamp is not None and sample_stamp > stop_stamp:
            age = (now_ns - sample_stamp) / 1e9
            return (
                0.0 <= age <= BOUNDARY_DRIVE_FEEDBACK_MAX_AGE
                and abs(linear) <= BOUNDARY_STOP_LINEAR_MPS
                and abs(angular) <= BOUNDARY_STOP_ANGULAR_RAD_S
            )
        stop_monotonic = getattr(self, "_boundary_stop_monotonic", None)
        received = getattr(self, "_boundary_drive_receive_monotonic", None)
        if (
            stop_monotonic is not None
            and received is not None
            and received >= stop_monotonic
        ):
            age = time.monotonic() - received
            return (
                0.0 <= age <= BOUNDARY_DRIVE_FEEDBACK_MAX_AGE
                and abs(linear) <= BOUNDARY_STOP_LINEAR_MPS
                and abs(angular) <= BOUNDARY_STOP_ANGULAR_RAD_S
            )
        return False

    def _boundary_io_timed_out(self, now: float) -> bool:
        """断流保护开启时，缺帧或过期均视为超时。"""
        return (
            self.enable_io_timeout_protection
            and self._fallback_age(now, self.last_io_time) > BOUNDARY_IO_MAX_AGE
        )

    def _boundary_motion_inhibited(self, now: float) -> bool:
        """断流或触发后尚未停稳时，阻止下一条非零指令。"""
        if self._boundary_io_timed_out(now):
            return True
        if self._boundary_stop_until is not None:
            if now < self._boundary_stop_until:
                return True
            if self._boundary_chassis_stopped():
                self._boundary_stop_until = None
                self._boundary_feedback_warn_time = 0.0
                return False
            self._handle_boundary_stop_feedback_missing(now)
            return True
        return False

    def _handle_boundary_stop_feedback_missing(self, now: float) -> None:
        """轮速反馈缺失时先限频告警，超过锁存上限后转入可诊断的PAUSE。"""
        if self._boundary_stop_until is None:
            return
        trigger_time = self._boundary_stop_until - BOUNDARY_STOP_MIN_SEC
        waited = max(0.0, now - trigger_time)
        status, age, linear, angular = self._boundary_drive_feedback_status()
        detail = (
            f"status={status}, age={age:.2f}s, "
            f"v={linear:+.3f}m/s, w={angular:+.3f}rad/s"
        )
        if waited < BOUNDARY_STOP_CONFIRM_TIMEOUT:
            # 底盘减速 + 20Hz轮速采样 + 10Hz发布约需0.3s，停车最短保持仅0.2s；
            # 反馈新鲜但尚未停稳/尚无停车后样本属于正常减速过程，不按断流告警。
            normal_decel = status in ("moving", "pre_stop") and (
                waited < BOUNDARY_STOP_SLOW_WARN_SEC
            )
            if (not normal_decel
                    and now - self._boundary_feedback_warn_time >= 5.0):
                self._boundary_feedback_warn_time = now
                reason = (
                    "/motor/drive_twist 缺失或过期"
                    if status in ("missing", "stale")
                    else "底盘轮速反馈正常但尚未停稳"
                )
                self.get_logger().warn(
                    f"[RTKNav] 边界停车等待底盘停稳确认，{reason}，"
                    f"已等待{waited:.1f}s（{detail}）"
                )
            return
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            self._boundary_stop_until = None
            self._boundary_feedback_warn_time = 0.0
            return
        if (self.nav_context.get("nav_state") == NavState.PAUSE
                and self.nav_context.get("pause_reason") == "boundary_feedback_missing"):
            return
        pre_pause_state = self.nav_context.get("nav_state", NavState.WAYPOINT_MOVE)
        if pre_pause_state == NavState.PAUSE:
            pre_pause_state = (
                self.nav_context.get("pre_pause_state") or NavState.WAYPOINT_MOVE
            )
        self.nav_context["pre_pause_state"] = pre_pause_state
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pause_reason"] = "boundary_feedback_missing"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_running = False
        self.multi_waypoint_generator = None
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(
            "[RTKNav] 边界停车后超过"
            f"{BOUNDARY_STOP_CONFIRM_TIMEOUT:.1f}s仍无法确认底盘停稳"
            f"（/motor/drive_twist {detail}），进入PAUSE等待人工处理"
        )

    def _stop_on_boundary_io_loss(self) -> None:
        """停车等待 IO 恢复，已启动的脱困转入人工处理。"""
        self.get_logger().warn(
            f"[边界IO] 未收到 /io_data 或已超过 {BOUNDARY_IO_MAX_AGE:.2f} 秒未更新，停车",
            throttle_duration_sec=5.0,
        )
        self._arrival_confirmation.reset()
        self._reset_boundary_debounce()
        if self.boundary_correct_locked or self.nav_context.get("retreat_active"):
            self._reset_boundary_correction()
            self._clear_retreat_context()
            self._pause_boundary_retreat_timeout(RetreatResult.P1_SENSOR_BLOCKED, "边界IO断流")
        else:
            self.publish_stop_speed()

    def _pause_for_boundary_io_timeout(self) -> None:
        """IO 断流时进入可自动恢复的 PAUSE，而不是静默停车。"""
        self._boundary_io_recovery_since = None
        self._log_io_timeout_diagnostics(time.monotonic())
        self._stop_on_boundary_io_loss()
        if self.boundary_correct_locked or self.nav_context.get("retreat_active"):
            return
        state = self.nav_context.get("nav_state")
        if state in (NavState.IDLE, NavState.COMPLETED):
            return
        if state == NavState.PAUSE:
            return
        if self.geofence_latched or self.geofence_recovery_active:
            # 围栏恢复流程自行处理IO断流，避免覆盖其暂停原因。
            return
        self.nav_context["pre_pause_state"] = state
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pause_reason"] = "boundary_io_timeout"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_running = False
        self.multi_waypoint_generator = None
        self.publish_nav_state(NavState.PAUSE)

    def _resume_from_boundary_io_timeout(self, now: float) -> bool:
        """IO 恢复后自动继续原导航；仍断流时保持 PAUSE。"""
        if (self.nav_context.get("nav_state") != NavState.PAUSE
                or self.nav_context.get("pause_reason") != "boundary_io_timeout"
                or self._boundary_io_timed_out(now)
                or self._io_timeout_pending):
            # 恢复窗口内再次出现断流时重新计时，避免用晚到样本提前恢复。
            self._boundary_io_recovery_since = None
            return False
        if self.geofence_latched or self.geofence_recovery_active:
            self._boundary_io_recovery_since = None
            return False
        if self._boundary_io_recovery_since is None:
            self._boundary_io_recovery_since = now
            self.publish_stop_speed()
            return False
        if now - self._boundary_io_recovery_since < BOUNDARY_IO_RECOVERY_STABLE_SEC:
            self.publish_stop_speed()
            return False
        decision = self._motion_resume_gate(now)
        if decision == "blocked":
            self._log_resume_gate_blocked(now, "IO恢复", decision)
            self.publish_stop_speed()
            return False
        self._boundary_io_recovery_since = None
        pre_pause_state = self.nav_context.get("pre_pause_state")
        self.nav_context["pause_reason"] = None
        self.nav_context["pre_pause_state"] = None
        self._reset_heading_abnormal_tracking()
        if pre_pause_state == NavState.INITIAL_MOVE:
            restored_state = NavState.INITIAL_MOVE
        elif pre_pause_state == NavState.WAYPOINT_CALIB or decision == "calibrate":
            # 保留未完成的航向校准；航向/横向门控未通过时先校准再运动。
            restored_state = NavState.WAYPOINT_CALIB
            self.nav_context["calib_generator"] = None
            self.nav_context["calibration_active"] = True
        else:
            restored_state = NavState.WAYPOINT_MOVE
        self.nav_context["nav_state"] = restored_state
        self.stanley_path_start = self.stanley_path_direction = None
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.publish_nav_state(self.nav_context["nav_state"])
        self.nav_context["io_resume_publish_until"] = now + 2.0
        self.get_logger().info(
            f"[边界IO] IO已恢复，自动继续导航（恢复到{restored_state}）"
        )
        return True

    def _reset_boundary_debounce(self) -> None:
        self.boundary_active_since = None
        self.boundary_active_signature = None
        self.boundary_slow_since = None
        self.boundary_slow_sensor = None
        self.boundary_clear_since = None

    def _boundary_blocks_motion(self, motion) -> bool:
        if self._boundary_sensors_for_motion(motion, self.confirmed_sensors):
            return True
        return (
            bool(self._boundary_sensors_for_motion(motion, self._raw_boundary_sensor_names()))
            and not self._is_ultrasonic_suppression_allowed()
        )

    def _clear_retreat_context(self) -> None:
        self.nav_context["retreat_active"] = False
        self.nav_context["retreat_phase"] = RetreatPhase.IDLE
        self.nav_context["retreat_anchor"] = None
        self.nav_context["retreat_drive_mode"] = None
        self.nav_context["retreat_target_heading"] = None
        self.nav_context["retreat_resume_pending"] = False
        self.nav_context["retreat_escape_start_time"] = None
        self.nav_context["retreat_escape_clear_since"] = None
        self.nav_context["retreat_escape_attempts"] = 0

    def _select_retreat_plan(self, anchor: Tuple[float, float]) -> bool:
        """选择到锚点的前进/倒车方案，并过滤当前边界禁止方向。"""
        if not self.current_gps:
            return False
        current_lon, current_lat = self.current_gps
        anchor_lon, anchor_lat = anchor
        bearing = self.calculate_bearing(current_lat, current_lon, anchor_lat, anchor_lon)
        candidates = []
        blocked_directions = self._get_live_blocked_directions()
        for drive_mode, target_heading, blocked_motion in (
                ("FORWARD", bearing, "FORWARD"),
                ("BACKWARD", self.normalize_angle(bearing + 180.0), "BACKWARD")):
            if blocked_motion in blocked_directions:
                continue
            turn_error = self.get_heading_error(target_heading)
            if abs(turn_error) > RTK_HEADING_TOLERANCE and "TURN" in blocked_directions:
                continue
            candidates.append((abs(turn_error), drive_mode, target_heading))
        if not candidates:
            return False
        _, drive_mode, target_heading = min(candidates, key=lambda item: item[0])
        self.nav_context["retreat_drive_mode"] = drive_mode
        self.nav_context["retreat_target_heading"] = target_heading
        self.nav_context["retreat_phase"] = RetreatPhase.P1_TURN
        self.get_logger().info(
            f"[RTKNav] 撤退规划：anchor=({anchor_lon:.6f},{anchor_lat:.6f}), "
            f"mode={drive_mode}, target={target_heading:.1f}°")
        return True

    def _select_escape_plan(self) -> bool:
        """Select a bounded linear escape when a rotation is blocked at the anchor."""
        blocked_directions = self._get_live_blocked_directions()
        active_sensors = self._active_boundary_sensor_names()

        if self._boundary_sensors_for_motion("FORWARD", active_sensors):
            preferred = "BACKWARD"
        elif self._boundary_sensors_for_motion("BACKWARD", active_sensors):
            preferred = "FORWARD"
        else:
            preferred = self.nav_context.get("retreat_drive_mode") or "BACKWARD"

        attempts = int(self.nav_context.get("retreat_escape_attempts") or 0)
        if attempts >= RETREAT_ESCAPE_MAX_ATTEMPTS:
            return False
        previous = self.nav_context.get("retreat_drive_mode")
        candidates = [preferred, "FORWARD" if preferred == "BACKWARD" else "BACKWARD"]
        for drive_mode in candidates:
            if drive_mode in blocked_directions:
                continue
            if attempts > 0 and drive_mode == previous:
                alternative = next(
                    (candidate for candidate in candidates
                     if candidate != previous and candidate not in blocked_directions),
                    None,
                )
                if alternative is not None:
                    drive_mode = alternative
            self.nav_context["retreat_drive_mode"] = drive_mode
            self.nav_context["retreat_escape_attempts"] = attempts + 1
            self.nav_context["retreat_escape_start_time"] = None
            self.nav_context["retreat_escape_clear_since"] = None
            self.nav_context["retreat_phase"] = RetreatPhase.P1_ESCAPE
            self.nav_context["calibration_active"] = False
            self.get_logger().warn(
                f"[RTKNav] 撤退P1进入有限脱困: mode={drive_mode}, "
                f"attempt={attempts + 1}/{RETREAT_ESCAPE_MAX_ATTEMPTS}, "
                f"blocked={sorted(blocked_directions)}"
            )
            return True
        return False

    def _retreat_to_waypoint(self, waypoint: Tuple[float, float, float],
                             retreat_speed: float = 13.369015,
                             distance_threshold: float = 0.2,
                             timeout: float = 30.0) -> Generator[Tuple[float, float], None, str]:
        """
        打滑撤退：背对航点反方向 → 后退归位。
        校准旋转中传感器触发时调用，通过GPS距离闭环回到航点。

        Args:
            waypoint: 目标航点 (lon, lat, heading)
            retreat_speed: 后退速度（轮子输出轴 r/min）
            distance_threshold: 距离阈值(米)，小于此值视为已归位
            timeout: 超时(秒)
        """
        anchor = self.nav_context.get("retreat_anchor")
        if not anchor:
            anchor = (waypoint[0], waypoint[1])
            self.nav_context["retreat_anchor"] = anchor
        anchor_waypoint = (anchor[0], anchor[1], 0.0)
        start_time = time.monotonic()
        self.nav_context["retreat_active"] = True
        self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
        self.nav_context["retreat_resume_pending"] = False

        # Phase 1: 以转向前锚点为目标，前进/倒车候选取最小安全转角。
        # Plan a safe return heading from the saved anchor.
        while True:
            if self.nav_context.get("nav_state") == NavState.PAUSE:
                self.nav_context["retreat_resume_pending"] = True
                yield (0.0, 0.0)
                continue
            if self.nav_context.get("retreat_resume_pending"):
                self.nav_context["retreat_resume_pending"] = False
                self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                self.nav_context["calibration_active"] = False

            if time.monotonic() - start_time > timeout:
                self.get_logger().error("[RTKNav] 撤退P1/P2超时")
                yield (0.0, 0.0)
                return RetreatResult.P1_TIMEOUT

            phase = self.nav_context.get("retreat_phase")
            if phase == RetreatPhase.P1_PLAN:
                if not self._boundary_chassis_stopped():
                    yield (0.0, 0.0)
                    continue
                if self.calc_distance_to_waypoint(anchor_waypoint) < distance_threshold:
                    # 到达锚点但边界仍在触发时不能伪造 SUCCESS：调用方若立即
                    # 重建校准生成器，会在下一帧再次进入撤退并形成零速死循环。
                    if self._is_calibration_boundary_active():
                        if self._select_escape_plan():
                            continue
                        self.nav_context["calibration_active"] = False
                        self.get_logger().error(
                            f"[RTKNav] 撤退P1锚点附近无安全脱困方向 "
                            f"(blocked={sorted(self._get_live_blocked_directions())})，停止撤退并暂停导航")
                        yield (0.0, 0.0)
                        return RetreatResult.P1_NO_SAFE_CANDIDATE
                    self._clear_retreat_context()
                    yield (0.0, 0.0)
                    return RetreatResult.SUCCESS
                if not self._select_retreat_plan(anchor):
                    if self._select_escape_plan():
                        yield (0.0, 0.0)
                        continue
                    self.nav_context["calibration_active"] = False
                    self.get_logger().error(
                        f"[RTKNav] 撤退P1无安全候选(blocked={sorted(self._get_live_blocked_directions())})，"
                        "停止撤退并暂停导航")
                    yield (0.0, 0.0)
                    return RetreatResult.P1_NO_SAFE_CANDIDATE

            if self.nav_context.get("retreat_phase") == RetreatPhase.P1_ESCAPE:
                escape_start = self.nav_context.get("retreat_escape_start_time")
                drive_mode = self.nav_context.get("retreat_drive_mode")
                blocked_directions = self._get_live_blocked_directions()
                now = time.monotonic()

                if not self._is_calibration_boundary_active():
                    if self.nav_context.get("retreat_escape_clear_since") is None:
                        self.nav_context["retreat_escape_clear_since"] = now
                        self.get_logger().info(
                            "[RTKNav] 撤退P1脱困后传感器释放，继续倒车完成安全退距"
                        )
                else:
                    self.nav_context["retreat_escape_clear_since"] = None

                if drive_mode in blocked_directions:
                    self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                    if not self._select_escape_plan():
                        self.nav_context["calibration_active"] = False
                        self.get_logger().error(
                            f"[RTKNav] 撤退P1脱困方向被实时传感器阻断，且无替代方向 "
                            f"(blocked={sorted(blocked_directions)})"
                        )
                        yield (0.0, 0.0)
                        return RetreatResult.P1_NO_SAFE_CANDIDATE
                    yield (0.0, 0.0)
                    continue

                if escape_start is not None and now - escape_start >= RETREAT_ESCAPE_DURATION:
                    if not self._is_calibration_boundary_active():
                        self.nav_context["retreat_escape_clear_since"] = None
                        self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                        yield (0.0, 0.0)
                        continue
                    attempts = int(self.nav_context.get("retreat_escape_attempts") or 0)
                    if attempts >= RETREAT_ESCAPE_MAX_ATTEMPTS:
                        self.nav_context["calibration_active"] = False
                        self.get_logger().error(
                            f"[RTKNav] 撤退P1有限脱困达到上限，传感器仍触发 "
                            f"(attempts={attempts}, blocked={sorted(blocked_directions)})"
                        )
                        yield (0.0, 0.0)
                        return RetreatResult.P1_ESCAPE_TIMEOUT
                    self.nav_context["retreat_escape_start_time"] = None
                    self.nav_context["retreat_escape_clear_since"] = None
                    if self._select_escape_plan():
                        yield (0.0, 0.0)
                        continue
                    self.nav_context["calibration_active"] = False
                    self.get_logger().error(
                        f"[RTKNav] 撤退P1脱困重试时无安全线性方向 "
                        f"(blocked={sorted(blocked_directions)})"
                    )
                    yield (0.0, 0.0)
                    return RetreatResult.P1_NO_SAFE_CANDIDATE

                speed = abs(retreat_speed)
                waiting_to_move = escape_start is None or self._boundary_stop_stamp_ns is not None
                if waiting_to_move and not self._boundary_chassis_stopped():
                    yield (0.0, 0.0)
                    continue
                if escape_start is None:
                    self.nav_context["retreat_escape_start_time"] = now
                if drive_mode == "FORWARD":
                    yield (-speed, speed)
                else:
                    yield (speed, -speed)
                continue

            if self.nav_context.get("retreat_phase") == RetreatPhase.P1_TURN:
                target_heading = self.nav_context["retreat_target_heading"]
                self.nav_context["calibration_active"] = True
                self.nav_context["calib_target_heading"] = target_heading
                self.get_logger().info(f"[RTKNav] 撤退P1: 转向锚点回退方向 {target_heading:.1f}°")
                calib_gen = self.calibrate_heading_at_waypoint(
                    target_heading, anchor_waypoint
                )
                while True:
                    if self.nav_context.get("nav_state") == NavState.PAUSE:
                        self.nav_context["retreat_resume_pending"] = True
                        self.nav_context["calibration_active"] = False
                        yield (0.0, 0.0)
                        continue
                    if self.nav_context.get("retreat_resume_pending"):
                        self.nav_context["calibration_active"] = False
                        self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                        break
                    if (self._is_calibration_boundary_active()
                            and self.calc_distance_to_waypoint(anchor_waypoint) < distance_threshold):
                        self.nav_context["calibration_active"] = False
                        self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                        break
                    if self._is_retreat_turn_blocked(target_heading):
                        break
                    try:
                        left_speed, right_speed = next(calib_gen)
                    except StopIteration as result:
                        if self._is_retreat_turn_blocked(target_heading):
                            break
                        if not result.value:
                            self.nav_context["calibration_active"] = False
                            yield (0.0, 0.0)
                            return RetreatResult.P1_TIMEOUT
                        self.nav_context["calibration_active"] = False
                        self.nav_context["retreat_phase"] = RetreatPhase.P2_DRIVE
                        self.get_logger().info(
                            f"[RTKNav] 撤退P1完成: mode={self.nav_context['retreat_drive_mode']}")
                        yield (0.0, 0.0)
                        break
                    if (left_speed or right_speed) and "TURN" in self._get_live_blocked_directions():
                        break
                    yield (left_speed, right_speed)
                if self.nav_context.get("retreat_phase") == RetreatPhase.P1_TURN:
                    self.nav_context["calibration_active"] = False
                    if not self._select_escape_plan():
                        yield (0.0, 0.0)
                        return RetreatResult.P1_SENSOR_BLOCKED
                    yield (0.0, 0.0)
                continue

            # Phase 2: GPS闭环回到转向前锚点。
            self.nav_context["retreat_phase"] = RetreatPhase.P2_DRIVE
            self.nav_context["calibration_active"] = False
            self.get_logger().info(f"[RTKNav] 撤退P2: 回到锚点 (目标<{distance_threshold}m)")
            break

        last_dist = float('inf')
        drive_started = False
        while True:
            if self.nav_context.get("nav_state") == NavState.PAUSE:
                self.nav_context["retreat_resume_pending"] = True
                yield (0.0, 0.0)
                continue
            if self.nav_context.get("retreat_resume_pending"):
                self.nav_context["retreat_resume_pending"] = False
                self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                self.nav_context["calibration_active"] = False
                return (yield from self._retreat_to_waypoint(anchor_waypoint, retreat_speed,
                                                              distance_threshold, timeout))

            dist = self.calc_distance_to_waypoint(anchor_waypoint)
            if time.monotonic() - start_time > timeout:
                self.get_logger().warn(f"[RTKNav] 撤退P2超时: dist={dist:.3f}m")
                yield (0.0, 0.0)
                return RetreatResult.P2_TIMEOUT
            if dist < distance_threshold:
                if not self._boundary_chassis_stopped():
                    yield (0.0, 0.0)
                    continue
                self.get_logger().info(f"[RTKNav] 撤退P2完成: dist={dist:.3f}m")
                self._clear_retreat_context()
                yield (0.0, 0.0)
                return RetreatResult.SUCCESS
            # 距离不收敛 → 可能打滑，降速
            if dist > last_dist + 0.05:
                self.get_logger().warn(f"[RTKNav] 撤退距离反向增长({last_dist:.3f}→{dist:.3f})，降速")
            last_dist = dist
            waiting_to_move = not drive_started or self._boundary_stop_stamp_ns is not None
            if waiting_to_move and not self._boundary_chassis_stopped():
                yield (0.0, 0.0)
                continue
            # 距离比例速度缩放（参考LOW_DISTANCE逻辑，避免打滑/过冲）
            if dist < LOW_DISTANCE:
                speed_scale = max(0.5, dist / LOW_DISTANCE)
            else:
                speed_scale = 1.0
            effective_speed = retreat_speed * speed_scale
            drive_mode = self.nav_context.get("retreat_drive_mode") or "BACKWARD"
            blocked_directions = self._get_live_blocked_directions()
            if drive_mode in blocked_directions:
                self.nav_context["retreat_phase"] = RetreatPhase.P1_PLAN
                yield (0.0, 0.0)
                remaining = timeout - (time.monotonic() - start_time)
                return (yield from self._retreat_to_waypoint(
                    anchor_waypoint, retreat_speed, distance_threshold, remaining
                ))
            current_lon, current_lat = self.current_gps
            anchor_lon, anchor_lat = anchor
            bearing = self.calculate_bearing(current_lat, current_lon, anchor_lat, anchor_lon)
            target_heading = bearing if drive_mode == "FORWARD" else self.normalize_angle(bearing + 180.0)
            hdg_err = self.get_heading_error(target_heading)
            correction_limit = 6.684508  # 撤退航向纠偏上限（r/min）。
            correction = max(
                -correction_limit,
                min(correction_limit, hdg_err * 0.334225),
            )
            if drive_mode == "FORWARD":
                left_speed = -effective_speed - correction
                right_speed = effective_speed - correction
            else:
                left_speed = effective_speed - correction
                right_speed = -effective_speed - correction
            # 防止换向
            if drive_mode == "FORWARD":
                min_drive_speed = 2.005352  # 撤退时的最小驱动轮速（r/min）。
                left_speed = min(-min_drive_speed, left_speed)
                right_speed = max(min_drive_speed, right_speed)
            else:
                min_drive_speed = 2.005352  # 撤退时的最小驱动轮速（r/min）。
                left_speed = max(min_drive_speed, left_speed)
                right_speed = min(-min_drive_speed, right_speed)
            if self._get_motion_direction_from_speed(left_speed, right_speed) in blocked_directions:
                yield (0.0, 0.0)
                return RetreatResult.P2_BACK_BLOCKED
            drive_started = True
            yield (left_speed, right_speed)
            self.get_logger().debug(f"[RTKNav] 撤退: dist={dist:.3f}m, speed={effective_speed:.1f}, blocked={sorted(blocked_directions)}")

    def _maybe_enable_geometric_retreat(self, target_waypoint) -> bool:
        """局部边界矫正重复失败后，升级当前校准为GPS几何回退。"""
        origin = self.nav_context.get("calib_origin")
        if self.nav_context.get("retreat_enabled"):
            return True
        if origin not in (CalibOrigin.HEADING_RECOVERY, CalibOrigin.FORCE_BEARING):
            return False
        if target_waypoint is None or not self.current_gps:
            return False
        if self.boundary_cycle_count < BOUNDARY_GEOMETRIC_ESCALATE_AFTER_CYCLES:
            return False

        self.nav_context["retreat_enabled"] = True
        if not self.nav_context.get("retreat_anchor"):
            self.nav_context["retreat_anchor"] = tuple(self.current_gps)
        self.get_logger().warn(
            f"[RTKNav] {origin}边界矫正已完成{self.boundary_cycle_count}个周期仍重复触发，"
            "升级为GPS几何回退"
        )
        return True

    def _service_calibration_boundary(self, target_waypoint, label: str):
        """在不推进航向校准生成器的前提下处理一次边界保护。"""
        if not self._is_calibration_boundary_active():
            return "clear"

        # 原始 IO 首帧只执行硬停车，不能因为一次抖动直接启动 P1。
        # 连续确认后再进入几何撤退，避免日志中的 "传感器([])" 误触发。
        triggering_sensors = self.confirmed_sensors & self._raw_boundary_sensor_names()
        if not self.boundary_correct_locked and not triggering_sensors:
            self.publish_stop_speed()
            yield (0.0, 0.0)
            return "wait"

        use_geometric_retreat = self._maybe_enable_geometric_retreat(target_waypoint)
        if use_geometric_retreat and target_waypoint is None:
            self._pause_boundary_retreat_timeout(RetreatResult.P1_TIMEOUT, label)
            yield (0.0, 0.0)
            return "pause"
        if use_geometric_retreat and target_waypoint is not None:
            if self.boundary_correct_locked:
                self.get_logger().warn(
                    f"[RTKNav] {label}中止已锁定的边界矫正，停车一帧后执行GPS撤退回航点"
                )
                yield (0.0, 0.0)
                self._reset_boundary_correction()

            self.get_logger().warn(
                f"[RTKNav] {label}触发传感器({sorted(self.blocked_directions)})，"
                "执行GPS撤退回航点"
            )
            retreat_gen = self._retreat_to_waypoint(target_waypoint)
            try:
                while True:
                    yield next(retreat_gen)
            except StopIteration as e:
                retreat_result = e.value
            if retreat_result != RetreatResult.SUCCESS:
                self._pause_boundary_retreat_timeout(retreat_result, label)
                yield (0.0, 0.0)
                return "pause"
            if self._is_calibration_boundary_active():
                self._pause_boundary_retreat_timeout(
                    RetreatResult.P1_SENSOR_BLOCKED, label
                )
                yield (0.0, 0.0)
                return "pause"
            self.get_logger().info(f"[RTKNav] {label}撤退完成，重新执行航向校准")
            return "restart"

        # 普通边界矫正拥有输出优先级，但不推进校准生成器。
        if self.boundary_correct_state == BoundaryCorrectState.IDLE:
            self.get_logger().warn(
                f"[RTKNav] {label}触发传感器({sorted(self.blocked_directions)})，"
                "启动普通边界矫正"
            )
        left_speed, right_speed = self.get_boundary_correct_speed(triggering_sensors)
        yield (left_speed, right_speed)
        if self.nav_context.get("nav_state") == NavState.PAUSE:
            return "pause"
        return "restart" if not self._is_calibration_boundary_active() else "wait"

    def _calibrate_with_boundary_retreat(
            self,
            target_heading: float,
            target_waypoint: Optional[Tuple[float, float, float]],
            label: str,
            calib_origin: str = CalibOrigin.HEADING_RECOVERY) -> Generator[Tuple[float, float], None, bool]:
        """
        统一的原地校准边界保护入口。

        ``nav_state`` 保持调用方的真实导航阶段；``calib_origin`` 和
        ``calibration_active`` 只描述当前原地转向，供传感器判断左右转向风险。
        INITIAL_ALIGN 与 WAYPOINT_FINAL 在触发边界时保存当前 GPS 锚点并进入
        ``_retreat_to_waypoint()``：P1 选择安全的前进/倒车回锚点方案，P2 闭环
        回到锚点。INITIAL_ALIGN、WAYPOINT_FINAL、HEADING_RECOVERY 和
        FORCE_BEARING 均允许几何撤退；未开放该能力的来源才使用普通边界矫正。

        几何撤退中不得以 ``get_boundary_correct_speed()`` 覆盖 P1/P2 的输出；
        P1 转向受阻时只允许有限直线脱困，无安全候选时由调用者进入 PAUSE。
        """
        # 保持调用点兼容：旧调用若带有 force_bearing 标签，也归入独立来源。
        if calib_origin == CalibOrigin.HEADING_RECOVERY and "force_bearing" in label:
            calib_origin = CalibOrigin.FORCE_BEARING
        saved_calib_target = self.nav_context.get("calib_target_heading")
        saved_calibration_active = self.nav_context.get("calibration_active", False)
        self.nav_context["calibration_active"] = True
        self.nav_context["calib_target_heading"] = target_heading
        self.nav_context["calib_resume_target_heading"] = target_heading
        self.nav_context["calib_origin"] = calib_origin
        self.nav_context["retreat_enabled"] = calib_origin in (
            CalibOrigin.INITIAL_ALIGN,
            CalibOrigin.WAYPOINT_FINAL,
            CalibOrigin.HEADING_RECOVERY,
            CalibOrigin.FORCE_BEARING,
            CalibOrigin.WAYPOINT_SLIP_RECOVERY,
        )
        if self.current_gps:
            self.nav_context["retreat_anchor"] = tuple(self.current_gps)

        try:
            calib_gen = None
            while rclpy.ok():
                if self._is_calibration_boundary_active():
                    boundary_result = yield from self._service_calibration_boundary(
                        target_waypoint, label
                    )
                    if boundary_result == "pause":
                        return False
                    if boundary_result in ("restart", "clear"):
                        calib_gen = None
                    continue

                if calib_gen is None:
                    calib_gen = self.calibrate_heading_at_waypoint(
                        target_heading, target_waypoint,
                        enable_position_correction=(
                            self._use_calibration_position_correction(calib_origin)
                        ),
                    )
                try:
                    left_speed, right_speed = next(calib_gen)
                except StopIteration as e:
                    if self._is_calibration_boundary_active():
                        calib_gen = None
                        yield (0.0, 0.0)
                        continue
                    return bool(e.value)

                # 传感器可能在next()期间到达；该帧校准速度不能覆盖边界保护。
                if self._is_calibration_boundary_active():
                    calib_gen = None
                    boundary_result = yield from self._service_calibration_boundary(
                        target_waypoint, label
                    )
                    if boundary_result == "pause":
                        return False
                    continue
                yield (left_speed, right_speed)
            return False
        finally:
            self.nav_context["calibration_active"] = saved_calibration_active
            # RTK/航向暂停会销毁生成器；保留本次校准目标供恢复时复用，
            # 正常结束时清除，避免污染下一次校准。
            if self.nav_context.get("nav_state") != NavState.PAUSE:
                self.nav_context["calib_resume_target_heading"] = None
            if not self.nav_context.get("retreat_active"):
                self.nav_context["calib_target_heading"] = saved_calib_target
                self.nav_context["retreat_enabled"] = False
                self.nav_context["calib_origin"] = None
                self._clear_retreat_context()

    def io_data_rtk_callback(self, msg: UInt8):
        """快速采集IO：只更新时间戳/原始状态并执行原始触发即时停车。

        完整去抖、确认和回退暂停由10Hz定时器调用 _process_boundary_io_sample；
        该订阅位于独立回调组，避免航向校准等长回调阻塞后产生假“断流”。
        """
        now = time.monotonic()
        if self.last_io_time is not None:
            gap_sec = now - self.last_io_time
            if gap_sec > BOUNDARY_IO_MAX_AGE:
                if self.enable_io_timeout_protection:
                    # 即使断流在本拍定时器前已恢复，也要在下一拍进入暂停。
                    self._io_timeout_pending = True
                    self._io_timeout_gap_sec = gap_sec
                else:
                    self._io_gap_reset_requested = True
        # 4路传感器低电平有效：mid_left, mid_right, back_left, back_right。
        self.last_io_time = now
        self.mid_left = (msg.data & 0x01) == 0x00
        self.mid_right = (msg.data & 0x02) == 0x00
        self.back_left = (msg.data & 0x04) == 0x00
        self.back_right = (msg.data & 0x08) == 0x00
        self.sensors_status = (
            int(self.mid_left)
            | (int(self.mid_right) << 1)
            | (int(self.back_left) << 2)
            | (int(self.back_right) << 3)
        )
        self._io_sample_pending = True
        motion = self._get_motion_direction_from_speed(self._last_motor_left, self._last_motor_right)
        if (self.current_control_mode == ControlMode.AUTO_CLEANING
                and motion and self._boundary_blocks_motion(motion)):
            self._boundary_stop_until = now + BOUNDARY_STOP_MIN_SEC
            self._boundary_feedback_warn_time = 0.0
            self._raw_boundary_stop_pending = True
            self.publish_stop_speed()
            self.get_logger().warn(
                "[RTKNav] 原始边界触发停车：sensors="
                f"{sorted(self._raw_boundary_sensor_names())}, motion={motion}",
                throttle_duration_sec=1.0,
            )

    def io_data_diagnostics_callback(self, msg):
        """记录发送端采样序号和时刻，区分发送端停顿与消费端调度延迟。"""
        data = msg.data
        if len(data) < 5:
            return
        try:
            seq = int(data[4])
            sample_monotonic = float(data[1])
        except (TypeError, ValueError, OverflowError):
            return
        if self._io_diag_seq_last is not None and seq > self._io_diag_seq_last + 1:
            self._io_diag_seq_missing += seq - self._io_diag_seq_last - 1
        self._io_diag_seq_last = seq
        self._io_diag_sample_monotonic = sample_monotonic
        self._io_diag_received_monotonic = time.monotonic()

    def _log_io_timeout_diagnostics(self, now: float) -> None:
        """断流时输出发送端与消费端证据，定位停顿发生在哪一侧。"""
        if self._io_diag_sample_monotonic is None:
            producer = "发送端诊断=缺失"
            verdict = "未知"
        else:
            producer_age = max(0.0, now - self._io_diag_sample_monotonic)
            producer = (
                f"发送端seq={self._io_diag_seq_last} "
                f"采样年龄={producer_age:.3f}s 丢帧={self._io_diag_seq_missing}"
            )
            verdict = (
                "消费端调度延迟"
                if producer_age < BOUNDARY_IO_MAX_AGE
                else "发送端采样停顿"
            )
        consumer = (
            "消费端间隔=缺失"
            if self.last_io_time is None
            else f"消费端间隔={now - self.last_io_time:.3f}s"
        )
        gap_sec = self._io_timeout_gap_sec
        self._io_timeout_gap_sec = None
        if gap_sec is not None:
            consumer += f" 本次断流={gap_sec:.3f}s"
        self.get_logger().warn(
            f"[边界IO] 断流诊断: {producer}, {consumer}, 判定={verdict}",
            throttle_duration_sec=5.0,
        )

    def _process_boundary_io_sample(self, now: float):
        """在主执行线程处理最新IO样本的去抖、确认与回退暂停。"""
        if self._io_gap_reset_requested:
            self._io_gap_reset_requested = False
            self._reset_boundary_debounce()
        if self._raw_boundary_stop_pending:
            self._raw_boundary_stop_pending = False
            self._arrival_confirmation.reset()
        if not self._io_sample_pending:
            return
        self._io_sample_pending = False
        episode = getattr(self, "_fallback_episode", None)
        if episode and episode.get("active") and (
            self.boundary_correct_locked
            or episode.get("direction") in self._get_live_blocked_directions()
        ):
            self._pause_imu_odom_fallback(
                "imu_odom_fallback_boundary_blocked", now, lockout=True
            )
        # 屏蔽不清除原始 IO 和 sensors_status；它抑制新的边界事件，
        # 即时校准保护也通过同一门控忽略屏蔽期间的新原始触发。
        # 已有 confirmed_sensors 不得被区域配置强制清除。
        if (self._is_ultrasonic_suppression_allowed()
                and not self.confirmed_sensors
                and not self.boundary_correct_locked):
            self.boundary_active_since = None
            self.boundary_slow_since = None
            self.boundary_clear_since = None
            self.boundary_active_signature = None
            self.boundary_slow_sensor = None
            return
        # 4传感器分层触发（mid/back × 左右）
        if self.current_control_mode == ControlMode.AUTO_CLEANING:
            same_row = (self.mid_left and self.mid_right) or (self.back_left and self.back_right)
            same_side = (self.mid_left and self.back_left) or (self.mid_right and self.back_right)
            active_set = self._raw_boundary_sensor_names()
            num_active = len(active_set)
            spatial_consensus = same_row or same_side or num_active >= 3

            changed = False
            # 已确认但当前帧不再触发的传感器也按时间去抖，避免高频采样下瞬时释放。
            stale = self.confirmed_sensors - active_set
            if stale:
                if self.boundary_clear_since is None:
                    self.boundary_clear_since = now
                if now - self.boundary_clear_since >= BOUNDARY_CLEAR_CONFIRM_SEC:
                    self.confirmed_sensors -= stale
                    changed = True
                    self.get_logger().info(f"[RTKNav] 边界传感器释放：{sorted(stale)}")
            else:
                self.boundary_clear_since = None

            if spatial_consensus:
                active_signature = tuple(sorted(active_set))
                if self.boundary_active_signature != active_signature:
                    self.boundary_active_since = now
                    self.boundary_active_signature = active_signature
                self.boundary_slow_since = None
                self.boundary_slow_sensor = None
                if now - self.boundary_active_since >= BOUNDARY_TRIGGER_CONFIRM_SEC:
                    if active_set != self.confirmed_sensors:
                        self.confirmed_sensors = set(active_set)
                        changed = True
                        self.get_logger().warn(
                            f"[RTKNav] 边界快触发：{sorted(active_set)}，"
                            f"mid=({self.mid_left},{self.mid_right}), back=({self.back_left},{self.back_right})")
            elif num_active == 1:
                sensor_name = next(iter(active_set))
                if self.boundary_slow_sensor != sensor_name:
                    self.boundary_slow_since = now
                    self.boundary_slow_sensor = sensor_name
                self.boundary_active_since = None
                self.boundary_active_signature = None
                if now - self.boundary_slow_since >= BOUNDARY_SLOW_PERSIST_SEC:
                    if sensor_name not in self.confirmed_sensors:
                        self.confirmed_sensors.add(sensor_name)
                        changed = True
                        self.get_logger().warn(
                            f"[RTKNav] 边界慢触发：{sensor_name} 持续"
                            f"{BOUNDARY_SLOW_PERSIST_SEC:.1f}s")
            else:
                self.boundary_active_since = None
                self.boundary_slow_since = None
                self.boundary_active_signature = None
                self.boundary_slow_sensor = None
                if self.boundary_clear_since is None:
                    self.boundary_clear_since = now
                if now - self.boundary_clear_since >= BOUNDARY_CLEAR_CONFIRM_SEC:
                    if self.confirmed_sensors:
                        self.confirmed_sensors.clear()
                        changed = True
                        self.get_logger().info("[RTKNav] 边界传感器全部释放，恢复导航")

            if changed:
                self._update_blocked_directions()
        else:
            self.boundary_active_since = None
            self.boundary_slow_since = None
            self.boundary_clear_since = None
            self.boundary_active_signature = None
            self.boundary_slow_sensor = None
            if not self.boundary_correct_locked:
                if self.confirmed_sensors:
                    self.confirmed_sensors.clear()
                    self._update_blocked_directions()
                    self._reset_boundary_cycle_tracking()

    def load_builtin_loading_gps(self) -> Optional[Tuple[float, float, float]]:
        loading_gps = self.get_parameter("loading_gps").value
        if not isinstance(loading_gps, (list, tuple)) or len(loading_gps) != 3:
            self.get_logger().error("[RTKNav] loading_gps参数格式错误，应为[lon, lat, heading]，将不追加固定进仓点")
            return None

        try:
            lon, lat, heading = (float(loading_gps[0]), float(loading_gps[1]), float(loading_gps[2]))
        except (TypeError, ValueError):
            self.get_logger().error("[RTKNav] loading_gps参数无法转换为浮点数，将不追加固定进仓点")
            return None

        if lon == 0.0 and lat == 0.0:
            self.get_logger().warn("[RTKNav] loading_gps尚未配置，导航结束后不会追加固定进仓点")
            return None

        heading = heading % 360.0
        self.get_logger().info(f"[RTKNav] 已加载固定进仓GPS: 经度={lon:.6f}, 纬度={lat:.6f}, 航向={heading:.2f}°")
        return (lon, lat, heading)

    def _load_loading_approach_distance(self) -> float:
        """读取清扫结束到真实进仓点的前置距离，单位为米。"""
        value = self.get_parameter("loading_approach_distance_m").value
        try:
            distance_m = float(value)
        except (TypeError, ValueError):
            distance_m = 0.0
        if not math.isfinite(distance_m) or distance_m < 0.0:
            self.get_logger().warning(
                "[RTKNav] loading_approach_distance_m无效，将使用0米"
            )
            return 0.0
        return distance_m

    def _build_loading_approach_waypoint(
        self,
    ) -> Optional[Tuple[float, float, float]]:
        """根据真实进仓点和航向生成清扫结束后的前置航点。"""
        if self.loading_waypoint is None:
            return None
        lon, lat, heading = self.loading_waypoint
        approach_lon, approach_lat = offset_latlon_by_heading(
            lon, lat, heading, self.loading_approach_distance_m
        )
        waypoint = (approach_lon, approach_lat, heading)
        self.get_logger().info(
            f"[RTKNav] 进仓前置点: 经度={approach_lon:.6f}, 纬度={approach_lat:.6f}, "
            f"距离={self.loading_approach_distance_m:.2f}m"
        )
        return waypoint

    def correct_waypoint_by_offset(self, raw_lon: float, raw_lat: float, raw_heading: float) -> Tuple[float, float, float]:
        """
        根据出仓点偏移量，修正航点的经纬度和航向角
        :param raw_lon: 原始航点经度（°）
        :param raw_lat: 原始航点纬度（°）
        :param raw_heading: 原始航点航向角（°）
        :return: 修正后的（lon, lat, heading）
        """
        # 未计算偏移量时，直接返回原始航点
        if not self.offset_calculated:
            return (raw_lon, raw_lat, raw_heading)
        
        lon_offset = self.waypoint_offset["lon_offset"]
        lat_offset = self.waypoint_offset["lat_offset"]
        heading_offset = self.waypoint_offset["heading_offset"]
        
        # 步骤1：修正航向角（直接叠加偏移，归一化）
        corrected_heading = raw_heading + heading_offset
        corrected_heading = math.fmod(corrected_heading + 180.0, 360.0) - 180.0
        
        # 步骤2：修正经纬度（考虑航向角对偏移的影响，参考天线→车体中心的计算逻辑）
        EARTH_RADIUS = 6378137.0  # 地球半径（米）
        # 将航点航向角转换为弧度（用于计算偏移方向）
        heading_rad = math.radians(raw_heading)
        
        # 2.1 将经纬度偏移（°）转换为米级偏移（基于地球半径）
        # 纬度1°≈111319.9米，经度1°≈111319.9×cos(lat) 米
        lat_rad = math.radians(raw_lat)
        lon_offset_m = lon_offset * 111319.9 * math.cos(lat_rad)  # 经度偏移→米
        lat_offset_m = lat_offset * 111319.9  # 纬度偏移→米
        
        # 2.2 基于航点航向角，计算米级偏移在北向（N）和东向（E）的分量
        # 逻辑：出仓点的偏移是相对于基准点的，需叠加到航点的北向和东向
        delta_n = lat_offset_m * math.cos(heading_rad) - lon_offset_m * math.sin(heading_rad)
        delta_e = lat_offset_m * math.sin(heading_rad) + lon_offset_m * math.cos(heading_rad)
        
        # 2.3 将米级偏移转换为经纬度偏移（弧度→角度）
        delta_lat_rad = delta_n / EARTH_RADIUS
        delta_lon_rad = delta_e / (EARTH_RADIUS * math.cos(lat_rad))
        delta_lat_deg = math.degrees(delta_lat_rad)
        delta_lon_deg = math.degrees(delta_lon_rad)
        
        # 2.4 计算修正后的经纬度
        corrected_lon = raw_lon + delta_lon_deg
        corrected_lat = raw_lat + delta_lat_deg
        
        self.get_logger().debug(
            f"[航点修正] 原始({raw_lon:.6f}, {raw_lat:.6f}, {raw_heading:.2f}°) → "
            f"修正后({corrected_lon:.6f}, {corrected_lat:.6f}, {corrected_heading:.2f}°)"
        )
        return (corrected_lon, corrected_lat, corrected_heading)
    def get_next_path_file(self) -> Optional[str]:
        """获取下一个路径文件（按文件名序号从小到大排序）"""
        try:
            # 1. 获取目录下所有符合命名规则的路径文件
            file_pattern = re.compile(r'^\d{3}[-_].*\.txt$')
            all_files = [f for f in os.listdir(self.path_dir) if file_pattern.match(f)]
            
            if not all_files:
                self.get_logger().warn("[RTKNav] 路径目录下未找到符合规则的路径文件")
                return None
            
            # 2. 按文件名最前面的3位数字序号排序（提取如002, 004等）
            def extract_sequence_number(filename: str) -> int:
                match = re.search(r'^(\d{3})[-_]', filename)
                return int(match.group(1)) if match else 0
            
            all_files.sort(key=extract_sequence_number)
            total_files = len(all_files)
            current_file = os.path.basename(self.rtk_path_file)
            
            # 3. 找到当前文件的索引
            try:
                current_idx = all_files.index(current_file)
            except ValueError:
                self.get_logger().warn(f"[RTKNav] 当前文件 {current_file} 不在路径目录中, 使用第一个文件")
                progress_num = 1
                progress_percent = round((progress_num / total_files) * 100, 1)
                self.get_logger().info(f"[RTKNav] 路径文件进度：{progress_num}/{total_files}, {progress_percent}%")
                return os.path.join(self.path_dir, all_files[0])
            
            # 4. 计算并输出进度（当前文件索引+1 为已执行/待执行的序号）
            current_progress = current_idx + 1
            progress_percent = round((current_progress / total_files) * 100, 1)
            self.process_percent = progress_percent
            self.get_logger().info(f"[RTKNav] 路径文件进度：{current_progress}/{total_files}, {progress_percent}%")
            
            # 5. 最后一个文件时循环回到第一个
            if current_idx >= total_files - 1:
                first_file = all_files[0]
                self.get_logger().info(f"[RTKNav] 已执行到最后一个路径文件（{current_file}）, 循环回到第一个: {first_file}")
                return os.path.join(self.path_dir, first_file)
            
            # 6. 获取下一个文件（非最后一个时）
            next_idx = current_idx + 1
            next_file = all_files[next_idx]
            next_seq = extract_sequence_number(next_file)
            self.get_logger().info(f"[RTKNav] 准备切换到下一个路径文件：{next_file} (序号: {next_seq:03d})")
            
            return os.path.join(self.path_dir, next_file)
            
        except Exception as e:
            self.get_logger().error(f"[RTKNav] 获取下一个路径文件失败: {e}")
            return None
    # def get_next_path_file(self) -> Optional[str]:
        # """获取下一个路径文件（按文件名时间戳排序）"""
        # try:
        #     # 1. 获取目录下所有符合命名规则的路径文件
        #     file_pattern = re.compile(r'.*_\d{8}_\d{6}\.txt')
        #     all_files = [f for f in os.listdir(self.path_dir) if file_pattern.match(f)]
            
        #     if not all_files:
        #         self.get_logger().warn("[RTKNav] 路径目录下未找到符合规则的路径文件")
        #         return None
            
        #     # 2. 按文件名中的时间戳排序（提取YYYYMMDD_HHMMSS部分）
        #     def extract_timestamp(filename: str) -> str:
        #         match = re.search(r'(\d{8}_\d{6})', filename)
        #         return match.group(1) if match else ''
            
        #     all_files.sort(key=extract_timestamp)
        #     total_files = len(all_files)  # 总文件数
        #     current_file = os.path.basename(self.rtk_path_file)
            
        #     # 3. 找到当前文件的索引
        #     try:
        #         current_idx = all_files.index(current_file)
        #     except ValueError:
        #         self.get_logger().warn(f"[RTKNav] 当前文件 {current_file} 不在路径目录中, 使用第一个文件")
        #         # 首次使用第一个文件, 进度 1/总数量
        #         progress_num = 1
        #         progress_percent = round((progress_num / total_files) * 100, 1)
        #         self.get_logger().info(f"[RTKNav] 路径文件进度：{progress_num}/{total_files}, {progress_percent}%")
        #         return os.path.join(self.path_dir, all_files[0])
            
        #     # 4. 计算并输出进度（当前文件索引+1 为已执行/待执行的序号）
        #     current_progress = current_idx + 1
        #     progress_percent = round((current_progress / total_files) * 100, 1)
        #     # 更新进度百分比
        #     self.process_percent = progress_percent
        #     self.get_logger().info(f"[RTKNav] 路径文件进度：{current_progress}/{total_files}, {progress_percent}%")
            
        #     # 5. 最后一个文件时结束循环（不再返回新文件）
        #     if current_idx >= total_files - 1:
        #         self.get_logger().info(f"[RTKNav] 已执行到最后一个路径文件（{current_file}）, 执行返回")
        #         return None
            
        #     # 6. 获取下一个文件（非最后一个时）
        #     next_idx = current_idx + 1
        #     next_file = all_files[next_idx]
        #     self.get_logger().info(f"[RTKNav] 准备切换到下一个路径文件：{next_file}")
            
        #     return os.path.join(self.path_dir, next_file)
            
        # except Exception as e:
        #     self.get_logger().error(f"[RTKNav] 获取下一个路径文件失败: {e}")
        #     return None
    

    # ================== 原有RTKNavigator方法 ==================
    def load_rtk_path(self) -> bool:
        if not os.path.exists(self.rtk_path_file):
            self.get_logger().error(f"RTK路径文件不存在：{self.rtk_path_file}")
            return False


        
        try:
            with open(self.rtk_path_file, 'r', encoding='utf-8') as f:
                lines = f.readlines()[1:]  # 跳过表头
                for line in lines:
                    line = line.strip()
                    if not line:
                        continue
                    
                    # 检查是否为注释行（包含#）
                    if line.startswith('#'):
                        comment = line[1:].strip().lower()
                        if 'start' in comment:
                            # 记录滚刷开启的下一个航点索引
                            start_idx = len(self.waypoints)
                            self.brush_start_indices.append(start_idx)
                            self.get_logger().info(f"[RTKNav] 检测到#start标记，滚刷将在航点{start_idx}开启")
                            if start_idx == 0:
                                self.brush_active = True
                        elif 'stop' in comment:
                            # 记录滚刷关闭的下一个航点索引
                            stop_idx = len(self.waypoints)
                            self.brush_stop_indices.append(stop_idx)
                            self.get_logger().info(f"[RTKNav] 检测到#stop标记，滚刷将在航点{stop_idx}关闭")
                        continue
                    
                    seq, lon, lat, heading_deg = line.split(',')
                    self.waypoints.append((float(lon), float(lat), float(heading_deg)))
                    # self.get_logger().info(f"成功加载RTK航点{len(self.waypoints)}个")
                    # return True
                    # seq, raw_lon, raw_lat, raw_heading = line.split(',')
                    # # 核心修复：转换为浮点数
                    # raw_lon = float(raw_lon.strip())
                    # raw_lat = float(raw_lat.strip())
                    # raw_heading = float(raw_heading.strip())
                    # # 添加航点偏移修正
                    # corrected_lon, corrected_lat, corrected_heading = self.correct_waypoint_by_offset(
                    #     raw_lon, raw_lat, raw_heading
                    # )
                    # self.waypoints.append((corrected_lon, corrected_lat, corrected_heading))
            # self.get_logger().info(f"成功加载RTK航点{len(self.waypoints)}个")
            if self.brush_start_indices:
                self.get_logger().info(f"[RTKNav] 滚刷开启航点索引: {self.brush_start_indices}")
            if self.brush_stop_indices:
                self.get_logger().info(f"[RTKNav] 滚刷关闭航点索引: {self.brush_stop_indices}")
            return True
        except Exception as e:
            self.get_logger().error(f"解析RTK文件失败：{str(e)}")
            return False
    def reset_base_loading_waypoint(self):
        """重置基准出仓点（用于更换任务场景）"""
        self.base_loading_waypoint = None
        self.offset_calculated = False
        self.get_logger().info("[RTKNav] 已重置基准出仓点，下次接收将重新缓存")

    def handle_rtk_data_timeout(self) -> bool:
        """处理错误码8对应的RTK/航向数据异常。

        触发条件：未收到 ``/wtrtk_data`` 超过10秒、angle_x/angle_y持续为0
        超过10秒，或运行中航向误差超过15度持续15秒。RTK断流分支等待数据
        恢复；航向异常分支的恢复判据是数据仍在刷新，不代表航向误差已稳定。
        """
        now = time.monotonic()
        zero_angle_elapsed = (
            now - self.zero_angle_start_time
            if self.zero_angle_start_time is not None
            else 0.0
        )
        zero_angle_timed_out = zero_angle_elapsed > RTK_ZERO_ANGLE_TIMEOUT

        # —— 航向角异常超时检测（独立于RTK数据超时） ——
        if not zero_angle_timed_out and self.heading_abnormal_start_time is not None:
            heading_abnormal_elapsed = now - self.heading_abnormal_start_time
            if heading_abnormal_elapsed > HEADING_ABNORMAL_TIMEOUT:
                if not self.heading_timed_out:
                    # 仅在主动导航状态（非空闲/暂停/完成/校准中）时触发heading_timeout暂停
                    # 校准中(WAYPOINT_CALIB)有自己的40s超时，不应被heading_timeout打断
                    if self.nav_context["nav_state"] not in [NavState.IDLE, NavState.PAUSE, NavState.COMPLETED, NavState.WAYPOINT_CALIB]:
                        self.nav_context["pre_pause_state"] = self.nav_context["nav_state"]
                        self.nav_context["pause_reason"] = "heading_timeout"
                        self.nav_context["brush_active"] = self.brush_active
                        self.nav_context["nav_state"] = NavState.PAUSE
                        self.publish_nav_state(NavState.PAUSE)
                        self.nav_running = False
                        self.heading_timed_out = True
                        self.publish_stop_speed()
                        self.get_logger().warn(
                            f"[航向异常超时] 航向角异常已持续{heading_abnormal_elapsed:.1f}s，已停车并暂停导航"
                        )
                        self.last_rtk_timeout_log_time = now
                        self._last_heading_recovery_check = now
                        self.set_rtk_error_bits(ERROR_RTK_TIMEOUT)
                        return True
                # 周期性恢复检查：检查航向是否已恢复正常
                if not self.heading_timed_out:
                    return False
                if now - self._last_heading_recovery_check >= HEADING_RECOVERY_CHECK_INTERVAL:
                    self._last_heading_recovery_check = now
                    if self._is_heading_normal():
                        self.heading_abnormal_start_time = None
                        self.heading_timed_out = False
                        self.clear_rtk_error_bits(ERROR_RTK_TIMEOUT)
                        if (
                            self.nav_context["nav_state"] == NavState.PAUSE
                            and self.nav_context.get("pause_reason") == "heading_timeout"
                        ):
                            self.nav_context["pause_reason"] = None
                            self.brush_active = self.nav_context.get("brush_active", False)
                            if self.brush_active:
                                self.publish_brush_speed(self.brush_speed_rpm)
                            else:
                                self.publish_brush_speed(0.0)
                            # 重新采集完整航向稳定窗口后再恢复运动，避免
                            # “数据恢复但航向仍漂移”立即再次触发8。
                            self._prepare_auto_cleaning_heading_gate(
                                "航向异常恢复", force=True
                            )
                            self.get_logger().info(
                                "[航向恢复] 航向数据恢复，进入AUTO航向门控后再继续导航"
                            )
                        return False
                    return True
                if now - self.last_rtk_timeout_log_time >= RTK_TIMEOUT_LOG_INTERVAL:
                    self.publish_stop_speed()
                    self.get_logger().warn(
                        f"[航向异常超时] 航向角仍异常，已持续{heading_abnormal_elapsed:.1f}s，保持停车"
                    )
                    self.last_rtk_timeout_log_time = now
                self.set_rtk_error_bits(ERROR_RTK_TIMEOUT)
                return True

        # —— RTK数据超时检测 ——
        if self.last_wtrtk_time is None and self.zero_angle_start_time is None:
            return False

        elapsed = now - self.last_wtrtk_time if self.last_wtrtk_time is not None else 0.0
        if elapsed <= RTK_DATA_TIMEOUT and not zero_angle_timed_out:
            return False

        timeout_elapsed = zero_angle_elapsed if zero_angle_timed_out else elapsed
        self._service_wtrtk_data_restart(now, timeout_elapsed)
        timeout_detail = (
            f"angle_x/angle_y持续为0 {timeout_elapsed:.2f}s"
            if zero_angle_timed_out
            else f"{elapsed:.2f}s未收到/wtrtk_data"
        )

        if not self.rtk_data_timed_out:
            self._reset_rtk_recovery_window()
            if self.nav_context["nav_state"] not in [NavState.IDLE, NavState.PAUSE, NavState.COMPLETED]:
                self.nav_context["pre_pause_state"] = self.nav_context["nav_state"]
                self.nav_context["pause_reason"] = "rtk_timeout"
                self.nav_context["brush_active"] = self.brush_active
                self.nav_context["nav_state"] = NavState.PAUSE
                self.publish_nav_state(NavState.PAUSE)
            self.nav_running = False
            self.rtk_data_timed_out = True
            self.publish_stop_speed()
            self.get_logger().warn(
                f"[RTK数据超时] {timeout_detail}，已停车并暂停导航"
            )
            self.last_rtk_timeout_log_time = now
        else:
            # 断流暂停期间持续下发零速保持，避免底盘因指令超过2s未更新切HOLD。
            self.publish_stop_speed()
            if now - self.last_rtk_timeout_log_time >= RTK_TIMEOUT_LOG_INTERVAL:
                self.get_logger().warn(
                    f"[RTK数据超时] {timeout_detail}，保持停车"
                )
                self.last_rtk_timeout_log_time = now

        self.set_rtk_error_bits(ERROR_RTK_TIMEOUT)
        return True

    def _reset_rtk_recovery_window(self) -> None:
        self._rtk_recovery_since = None
        self._rtk_recovery_sample_count = 0
        self._rtk_recovery_max_gap = 0.0
        self._rtk_recovery_last_frame_time = None

    def _resume_from_rtk_timeout(self, now: float) -> bool:
        """RTK 数据恢复并连续双 Fixed 后自动继续，避免瞬断要求人工 HOLD/AUTO。"""
        if (self.nav_context.get("nav_state") != NavState.PAUSE
                or self.nav_context.get("pause_reason") != "rtk_timeout"):
            self._reset_rtk_recovery_window()
            return False
        data_fresh = (
            self.last_wtrtk_time is not None
            and 0.0 <= now - self.last_wtrtk_time <= RTK_DATA_TIMEOUT
        )
        quality_ok = (
            data_fresh
            and not self.rtk_data_timed_out
            and self.last_gps_status == 4
            and self.last_orientation_status == 4
            and bool(self.position_data_valid)
            and math.isfinite(self.imu_yaw)
            and self.rtk_solution_ready
            and self._position_sample_trusted
        )
        if not quality_ok:
            self._reset_rtk_recovery_window()
            return False
        if (self._rtk_recovery_sample_count < RTK_RECOVERY_MIN_SAMPLES
                or self._rtk_recovery_max_gap > RTK_DATA_TIMEOUT):
            self.publish_stop_speed()
            return False
        if self._rtk_recovery_since is None:
            self._rtk_recovery_since = now
            self.publish_stop_speed()
            return False
        if now - self._rtk_recovery_since < RTK_RECOVERY_STABLE_SEC:
            self.publish_stop_speed()
            return False
        decision = self._motion_resume_gate(now)
        if decision == "blocked":
            self._log_resume_gate_blocked(now, "RTK恢复", decision)
            self.publish_stop_speed()
            return False
        pre_pause_state = self.nav_context.get("pre_pause_state")
        if pre_pause_state == NavState.INITIAL_MOVE:
            restored_state = NavState.INITIAL_MOVE
        elif pre_pause_state == NavState.WAYPOINT_CALIB or decision == "calibrate":
            # 保留未完成的航向校准；航向/横向门控未通过时先校准再运动。
            restored_state = NavState.WAYPOINT_CALIB
            self.nav_context["calib_generator"] = None
            self.nav_context["calibration_active"] = True
        else:
            restored_state = NavState.WAYPOINT_MOVE
        sample_count = self._rtk_recovery_sample_count
        max_gap = self._rtk_recovery_max_gap
        self.get_logger().info(
            "[RTK恢复] pause_reason=rtk_timeout\n"
            f"[RTK恢复] pre_pause_state={pre_pause_state}\n"
            f"[RTK恢复] 连续新鲜样本={sample_count}\n"
            f"[RTK恢复] 最大间隔={max_gap:.2f}s\n"
            "[RTK恢复] generator=recreated"
        )
        self.nav_context["pause_reason"] = None
        self.nav_context["pre_pause_state"] = None
        self.nav_context["nav_state"] = restored_state
        self.stanley_path_start = self.stanley_path_direction = None
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.clear_rtk_error_bits(ERROR_RTK_TIMEOUT)
        self._reset_rtk_recovery_window()
        self._prepare_auto_cleaning_heading_gate("RTK数据恢复", force=True)
        self.get_logger().info(
            f"[RTK恢复] 航向门控通过后恢复到{restored_state}"
        )
        return True

    def _is_heading_normal(self) -> bool:
        """检查航向异常暂停后的恢复条件。

        数据新鲜、定位/定向双 Fixed、位置有效，且当前航段航向误差不超过
        阈值时才允许恢复；仅“数据还在刷新”不能证明航向已收敛。
        """
        now = time.monotonic()
        if self.zero_angle_start_time is not None:
            if now - self.zero_angle_start_time > RTK_ZERO_ANGLE_TIMEOUT:
                return False
        if self.last_wtrtk_time is None:
            return False
        if now - self.last_wtrtk_time > RTK_DATA_TIMEOUT:
            return False
        if (getattr(self, "last_gps_status", 0) != 4
                or getattr(self, "last_orientation_status", 0) != 4
                or not getattr(self, "position_data_valid", False)
                or not getattr(self, "rtk_solution_ready", False)):
            return False
        target_heading = getattr(self, "stanley_path_direction", None)
        if target_heading is None:
            target_heading = (getattr(self, "nav_context", {}) or {}).get(
                "calib_target_heading"
            )
        if target_heading is not None:
            try:
                if (abs(self.get_heading_error(float(target_heading)))
                        > HEADING_ABNORMAL_THRESHOLD):
                    return False
            except (TypeError, ValueError):
                return False
        return True

    def _check_waypoint_attitude_change(self, msg: WTRTK, now: float) -> None:
        """Stop and restart the existing AUTO heading gate after an attitude jump."""
        tracking_active = (
            self.current_control_mode == ControlMode.AUTO_CLEANING
            and self.nav_context.get("nav_state") == NavState.WAYPOINT_MOVE
            and not self._auto_heading_gate_pending
        )
        if not tracking_active:
            self._waypoint_attitude_history.clear()
            self._waypoint_attitude_abnormal_count = 0
            return

        angle_x = float(msg.angle_x)
        angle_y = float(msg.angle_y)
        if not math.isfinite(angle_x) or not math.isfinite(angle_y):
            return

        self._waypoint_attitude_history.append((now, angle_x, angle_y))
        while (
            self._waypoint_attitude_history
            and now - self._waypoint_attitude_history[0][0] > WAYPOINT_ATTITUDE_WINDOW
        ):
            self._waypoint_attitude_history.popleft()
        if len(self._waypoint_attitude_history) < 3:
            return

        latest_x, latest_y = angle_x, angle_y
        change_x = max(
            abs(self.normalize_angle(latest_x - sample_x))
            for _, sample_x, _ in self._waypoint_attitude_history
        )
        change_y = max(
            abs(self.normalize_angle(latest_y - sample_y))
            for _, _, sample_y in self._waypoint_attitude_history
        )
        if max(change_x, change_y) <= WAYPOINT_ATTITUDE_CHANGE_THRESHOLD:
            self._waypoint_attitude_abnormal_count = 0
            return

        self._waypoint_attitude_abnormal_count += 1
        if self._waypoint_attitude_abnormal_count < WAYPOINT_ATTITUDE_CONFIRM_FRAMES:
            return

        self.publish_stop_speed()
        self.multi_waypoint_generator = None
        self.nav_running = False
        self._prepare_auto_cleaning_heading_gate(
            "WAYPOINT_MOVE姿态角突变", force=True
        )
        self.get_logger().warn(
            f"[姿态角突变] angle_x={angle_x:.2f}°, angle_y={angle_y:.2f}°, "
            f"{WAYPOINT_ATTITUDE_WINDOW:.1f}s波动x={change_x:.1f}°, "
            f"y={change_y:.1f}°，已停车并重新进行航向稳定性校验"
        )
        self._waypoint_attitude_history.clear()
        self._waypoint_attitude_abnormal_count = 0

    @staticmethod
    def _circular_heading_span(headings: List[float]) -> float:
        """返回一组0~360度航向在圆周上的最小覆盖范围。"""
        if len(headings) < 2:
            return 0.0

        ordered = sorted(heading % 360.0 for heading in headings)
        gaps = [ordered[index + 1] - ordered[index] for index in range(len(ordered) - 1)]
        gaps.append(ordered[0] + 360.0 - ordered[-1])
        return 360.0 - max(gaps)

    def _update_fallback_quality_state(self, now: float, position_ok: bool,
                                      dual_fixed: bool):
        if not self.enable_imu_odom_fallback:
            return
        episode = self._fallback_episode
        if not position_ok:
            if self._rtk_position_loss_since is None:
                self._rtk_position_loss_since = now
                if not (episode and episode.get("active")):
                    anchor = self._last_dual_fixed_position_xy
                    self._fallback_candidate = {
                        "anchor_xy": anchor, "east_m": 0.0, "north_m": 0.0,
                        "distance_m": 0.0, "last_odom_integration_time": now,
                        "estimator_valid": anchor is not None,
                    }
        else:
            self._rtk_position_loss_since = None
            if not (episode and episode.get("active")):
                self._fallback_candidate = None
        if episode:
            if dual_fixed:
                if episode.get("recovery_fixed_since") is None:
                    episode["recovery_fixed_since"] = now
            else:
                episode["recovery_fixed_since"] = None
                episode["fixed_since"] = None
                if episode.get("recovering"):
                    episode["recovering"] = False
                    self._fallback_position_blend = None
                    if episode.get("pause_reason") is None:
                        episode["active"] = True
                        episode["last_active_update"] = now
                        self._fallback_localization_mode = "IMU_ODOM_HOLD"

    def drive_twist_callback(self, msg: TwistStamped):
        """缓存带实际采集时间的底盘速度，供脱困前停稳确认。"""
        stamp = msg.header.stamp
        self._boundary_drive_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        self._boundary_drive_receive_monotonic = time.monotonic()
        self._boundary_drive_velocity = (msg.twist.linear.x, msg.twist.angular.z)

    def odom_callback(self, msg: Odometry):
        now = time.monotonic()
        try:
            velocity = float(msg.twist.twist.linear.x)
        except (TypeError, ValueError, AttributeError):
            velocity = float("nan")
        self.last_odom_time = now
        self.odom_linear_velocity_mps = velocity
        episode = self._fallback_episode
        estimate = (
            episode if episode and episode.get("integrating")
            else self._fallback_candidate
        )
        if estimate is None:
            return
        previous = estimate.get("last_odom_integration_time", now)
        estimate["last_odom_integration_time"] = now
        dt = now - previous
        if dt <= 0.0:
            return
        if (
            dt > RTK_FALLBACK_SENSOR_MAX_AGE
            or not math.isfinite(velocity)
            or not math.isfinite(self.imu_yaw)
            or self.last_wtrtk_time is None
            or now - self.last_wtrtk_time > RTK_FALLBACK_SENSOR_MAX_AGE
        ):
            estimate["estimator_valid"] = False
            return
        try:
            east, north, distance = integrate_local_enu_delta(
                estimate["east_m"], estimate["north_m"], velocity,
                self.imu_yaw, dt,
            )
        except (KeyError, TypeError, ValueError):
            estimate["estimator_valid"] = False
            return
        estimate["east_m"] = east
        estimate["north_m"] = north
        estimate["distance_m"] = estimate.get("distance_m", 0.0) + distance
        if estimate is episode:
            episode["fallback_distance_m"] += distance

    @staticmethod
    def _fallback_age(now: float, stamp: Optional[float]) -> float:
        return float("inf") if stamp is None else max(0.0, now - stamp)

    def _fallback_entry_block_reason(self, now: float) -> Optional[str]:
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            return "control_mode_not_auto"
        if self.last_state != ControlMode.AUTO_CLEANING:
            return "motor_state_not_auto_cleaning"
        if self.nav_context.get("nav_state") != NavState.WAYPOINT_MOVE:
            return "nav_state_not_waypoint_move"
        if (
            self.nav_context.get("calibration_active")
            or self.nav_context.get("retreat_active")
            or self.nav_context.get("force_bearing_mode")
            or self.boundary_correct_locked
            or self.waiting_for_next_unloading
        ):
            return "navigation_action_not_straight"
        direction_deg = getattr(self, "stanley_path_direction", None)
        if direction_deg is None or not math.isfinite(float(direction_deg)):
            return "path_direction_unavailable"
        waypoint = self.nav_context.get("target_waypoint")
        if (
            waypoint is None or len(waypoint) < 2
            or not all(math.isfinite(float(value)) for value in waypoint[:2])
        ):
            return "target_waypoint_unavailable"
        candidate = self._fallback_candidate
        if (
            candidate is None or candidate.get("anchor_xy") is None
            or not candidate.get("estimator_valid", False)
        ):
            return "last_fixed_position_or_odometry_unavailable"
        if (
            self._fallback_age(now, self.last_wtrtk_time) > RTK_FALLBACK_SENSOR_MAX_AGE
            or self._fallback_age(now, self.last_odom_time) > RTK_FALLBACK_SENSOR_MAX_AGE
            or self._fallback_age(now, self.last_io_time) > RTK_FALLBACK_SENSOR_MAX_AGE
            or not math.isfinite(self.imu_yaw)
            or not math.isfinite(self.odom_linear_velocity_mps)
        ):
            return "required_sensor_stale_or_invalid"
        left_speed, right_speed = self._last_motor_left, self._last_motor_right
        if max(abs(left_speed), abs(right_speed)) < 0.668451:
            return "current_motion_not_straight"
        direction = self._get_motion_direction_from_speed(left_speed, right_speed)
        if direction not in ("FORWARD", "BACKWARD"):
            return "current_motion_not_straight"
        if direction in self._get_live_blocked_directions():
            return "boundary_direction_blocked"
        base_rpm = min(
            LINEAR_SPEED_BASE,
            (abs(self._last_motor_left) + abs(self._last_motor_right)) / 2.0,
        )
        if not math.isfinite(base_rpm) or base_rpm <= 0.0:
            return "normal_base_speed_unavailable"
        return None

    def _fallback_segment_end_reached(self, estimate: dict, path_direction_deg: float,
                                      target_waypoint: tuple) -> bool:
        anchor_x, anchor_y = estimate["anchor_xy"]
        target_x, target_y = self.latlon_to_utm(
            float(target_waypoint[1]), float(target_waypoint[0])
        )
        heading_rad = math.radians(path_direction_deg)
        unit_east, unit_north = math.sin(heading_rad), math.cos(heading_rad)
        remaining = (target_x - anchor_x) * unit_east + (target_y - anchor_y) * unit_north
        progress = estimate["east_m"] * unit_east + estimate["north_m"] * unit_north
        return remaining <= RTK_WAYPOINT_TOLERANCE or progress >= remaining - RTK_WAYPOINT_TOLERANCE

    def _pause_imu_odom_fallback(self, reason: str, now: float,
                                 lockout: bool = False):
        episode = self._fallback_episode
        if episode:
            episode["active"] = False
            episode["pause_reason"] = reason
            episode["integrating"] = True
        if lockout:
            self._fallback_lockout_reason = reason
            self._fallback_localization_mode = "FALLBACK_PAUSED"
        else:
            self._fallback_localization_mode = "FALLBACK_RECOVERY_WAIT"
        if self.nav_context.get("nav_state") != NavState.PAUSE:
            self.nav_context["pre_pause_state"] = self.nav_context.get(
                "nav_state", NavState.WAYPOINT_MOVE
            )
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pause_reason"] = reason
        self.nav_context["brush_active"] = self.brush_active
        self._fallback_last_exit_reason = reason
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().warn(f"[RTK备用定位] 停车并暂停：{reason}")

    def _begin_imu_odom_fallback(self, now: float):
        candidate = self._fallback_candidate
        direction = self._get_motion_direction_from_speed(
            self._last_motor_left, self._last_motor_right
        )
        path_direction = float(self.stanley_path_direction) % 360.0
        heading_target = path_direction if direction == "FORWARD" else (path_direction + 180.0) % 360.0
        base_rpm = min(
            LINEAR_SPEED_BASE,
            (abs(self._last_motor_left) + abs(self._last_motor_right)) / 2.0,
        )
        episode = self._fallback_episode
        if episode is None:
            episode = {"fallback_distance_m": 0.0, "fallback_elapsed_sec": 0.0,
                       "fixed_since": None}
            self._fallback_episode = episode
        episode.update({
            "anchor_xy": candidate["anchor_xy"],
            "east_m": candidate["east_m"], "north_m": candidate["north_m"],
            "distance_m": candidate.get("distance_m", 0.0),
            "last_odom_integration_time": candidate.get("last_odom_integration_time", now),
            "estimator_valid": candidate.get("estimator_valid", False),
            "direction": direction, "path_direction_deg": path_direction,
            "heading_target_deg": heading_target, "base_rpm": base_rpm,
            "target_waypoint": tuple(self.nav_context["target_waypoint"]),
            "waypoint_idx": self.current_waypoint_idx, "active": True,
            "integrating": True, "last_active_update": now,
            "recovery_fixed_since": None, "recovering": False, "pause_reason": None,
        })
        self._fallback_candidate = None
        self._fallback_lockout_reason = None
        self._fallback_localization_mode = "IMU_ODOM_HOLD"
        self.get_logger().warn(
            f"[RTK备用定位] 进入短时直线保持：方向={direction}，目标航向="
            f"{heading_target:.2f}°，基础轮速={base_rpm:.2f} rpm，"
            f"已用额度={episode['fallback_distance_m']:.2f}m/"
            f"{episode['fallback_elapsed_sec']:.2f}s"
        )

    def _apply_fallback_position_blend(self, lon: float, lat: float, now: float):
        blend = self._fallback_position_blend
        if blend is None:
            return lon, lat
        elapsed = now - blend["start_time"]
        if elapsed >= RTK_FALLBACK_RECOVERY_BLEND_SEC:
            self._fallback_position_blend = None
            return lon, lat
        ratio = 1.0 - max(0.0, elapsed) / RTK_FALLBACK_RECOVERY_BLEND_SEC
        lat_rad = math.radians(lat)
        cos_lat = math.cos(lat_rad)
        if abs(cos_lat) < 1e-9:
            return lon, lat
        radius = 6378137.0
        return (
            lon + math.degrees(blend["east_m"] * ratio / (radius * cos_lat)),
            lat + math.degrees(blend["north_m"] * ratio / radius),
        )

    def _publish_imu_odom_fallback_speed(self, episode: dict):
        fallback_base_rpm = episode["base_rpm"] * RTK_FALLBACK_SPEED_SCALE
        left_speed, right_speed = calculate_heading_hold_wheel_speeds(
            episode["direction"], fallback_base_rpm,
            episode["heading_target_deg"], self.imu_yaw,
            kp=RTK_FALLBACK_HEADING_KP,
            max_correction_rpm=RTK_FALLBACK_MAX_CORRECTION_RPM,
            deadband_deg=RTK_FALLBACK_HEADING_DEADBAND_DEG,
        )
        left_speed = max(-RTK_OUTPUT_SPEED_LIMIT, min(RTK_OUTPUT_SPEED_LIMIT, left_speed))
        right_speed = max(-RTK_OUTPUT_SPEED_LIMIT, min(RTK_OUTPUT_SPEED_LIMIT, right_speed))
        self._fallback_last_heading_error = normalize_heading_error(
            episode["heading_target_deg"], self.imu_yaw
        )
        self._fallback_last_heading_correction_rpm = (left_speed + right_speed) / 2.0
        self._publish_motor_speed(left_speed, right_speed)
        velocity_msg = Float32()
        velocity_msg.data = fallback_base_rpm * WHEEL_RPM_TO_MPS
        self.velocity_pub.publish(velocity_msg)

    def _advance_imu_odom_recovery(self, now: float, episode: dict):
        dual_fixed = (
            self.position_data_valid and self.last_gps_status == 4
            and self.last_orientation_status == 4 and self.rtk_solution_ready
        )
        recovery_inputs_fresh = (
            self._fallback_age(now, self.last_wtrtk_time)
            <= RTK_FALLBACK_SENSOR_MAX_AGE
            and self._fallback_age(now, self.last_odom_time)
            <= RTK_FALLBACK_SENSOR_MAX_AGE
            and self._fallback_age(now, self.last_io_time)
            <= RTK_FALLBACK_SENSOR_MAX_AGE
            and math.isfinite(self.imu_yaw)
            and math.isfinite(self.odom_linear_velocity_mps)
        )
        if not dual_fixed or not recovery_inputs_fresh:
            episode["recovery_fixed_since"] = None
            episode["fixed_since"] = None
            if episode.get("recovering"):
                episode["recovering"] = False
                self._fallback_position_blend = None
                self._fallback_localization_mode = (
                    "IMU_ODOM_HOLD" if episode.get("active")
                    else "FALLBACK_RECOVERY_WAIT"
                )
            return False
        if episode.get("recovery_fixed_since") is None:
            episode["recovery_fixed_since"] = now
        fixed_elapsed = now - episode["recovery_fixed_since"]
        episode["fixed_since"] = episode["recovery_fixed_since"]
        if fixed_elapsed < RTK_FALLBACK_RECOVERY_FIXED_SEC:
            return False
        if not episode.get("estimator_valid") or self._last_dual_fixed_position_xy is None:
            self._pause_imu_odom_fallback("imu_odom_fallback_stale_data", now, lockout=True)
            return True
        predicted = (
            episode["anchor_xy"][0] + episode["east_m"],
            episode["anchor_xy"][1] + episode["north_m"],
        )
        measured = self._last_dual_fixed_position_xy
        residual = position_residual_m(predicted, measured)
        episode["recovery_residual_m"] = residual
        if residual > RTK_FALLBACK_RECOVERY_TOLERANCE_M:
            self._pause_imu_odom_fallback(
                "imu_odom_fallback_recovery_mismatch", now, lockout=True
            )
            self.get_logger().error(
                f"[RTK备用定位] 恢复位置不一致：残差={residual:.3f}m，"
                f"上限={RTK_FALLBACK_RECOVERY_TOLERANCE_M:.2f}m"
            )
            return True
        if not episode.get("recovering"):
            episode["recovering"] = True
            episode["recovery_blend_start"] = now
            self._fallback_position_blend = {
                "start_time": now,
                "east_m": predicted[0] - measured[0],
                "north_m": predicted[1] - measured[1],
            }
            self._fallback_localization_mode = "RTK_RECOVERY_BLEND"
            self.get_logger().info(
                f"[RTK备用定位] 双Fixed稳定{fixed_elapsed:.1f}s，"
                f"位置残差={residual:.3f}m，通过检查，开始平滑切回"
            )
        if now - episode["recovery_blend_start"] < RTK_FALLBACK_RECOVERY_BLEND_SEC:
            return False
        episode["active"] = False
        episode["integrating"] = False
        episode["recovering"] = False
        episode["pause_reason"] = None
        self._fallback_candidate = None
        self._fallback_localization_mode = "RTK_TRACKING"
        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pause_reason"] = None
        self.nav_context["pre_pause_state"] = None
        self.publish_nav_state(NavState.WAYPOINT_MOVE)
        self.get_logger().info(
            f"[RTK备用定位] 已平滑切回RTK，保持航点{self.current_waypoint_idx}"
        )
        return True

    def _process_imu_odom_fallback(self, now: float) -> bool:
        if not self.enable_imu_odom_fallback:
            return False
        if (self.nav_context.get("waypoint_recovery_active")
                or self.nav_context.get("waypoint_recovery_pending")) and not self.rtk_solution_ready:
            self.publish_stop_speed()
            return True
        if self._fallback_lockout_reason:
            self.publish_stop_speed()
            return True
        episode = self._fallback_episode
        if episode and episode.get("pause_reason") == "position_jump":
            self.publish_stop_speed()
            if not self._position_guard.blocked:
                self._advance_imu_odom_recovery(now, episode)
            return True
        if episode and episode.get("recovering"):
            if self._advance_imu_odom_recovery(now, episode):
                return True
        if episode and episode.get("active"):
            episode["fallback_elapsed_sec"] += max(
                0.0, now - episode.get("last_active_update", now)
            )
            episode["last_active_update"] = now
            if (
                self._fallback_age(now, self.last_wtrtk_time) > RTK_FALLBACK_SENSOR_MAX_AGE
                or self._fallback_age(now, self.last_odom_time) > RTK_FALLBACK_SENSOR_MAX_AGE
                or self._fallback_age(now, self.last_io_time) > RTK_FALLBACK_SENSOR_MAX_AGE
                or not math.isfinite(self.imu_yaw)
                or not math.isfinite(self.odom_linear_velocity_mps)
                or not episode.get("estimator_valid")
            ):
                self._pause_imu_odom_fallback("imu_odom_fallback_stale_data", now, lockout=True)
                return True
            direction = episode.get("direction")
            if (
                self.boundary_correct_locked
                or direction in self._get_live_blocked_directions()
            ):
                self._pause_imu_odom_fallback(
                    "imu_odom_fallback_boundary_blocked", now, lockout=True
                )
                return True
            if (
                self.current_control_mode != ControlMode.AUTO_CLEANING
                or self.last_state != ControlMode.AUTO_CLEANING
                or self.nav_context.get("nav_state") != NavState.WAYPOINT_MOVE
                or self.current_waypoint_idx != episode.get("waypoint_idx")
                or tuple(self.nav_context.get("target_waypoint") or ())
                != episode.get("target_waypoint")
                or self.nav_context.get("calibration_active")
                or self.nav_context.get("retreat_active")
                or self.nav_context.get("force_bearing_mode")
                or self.waiting_for_next_unloading
            ):
                self._pause_imu_odom_fallback("imu_odom_fallback_ineligible", now, lockout=True)
                return True
            if self.nav_context.get("pause_reason") == "imu_odom_fallback_limit_reached":
                self.publish_stop_speed()
                self._advance_imu_odom_recovery(now, episode)
                return True
            if self._fallback_segment_end_reached(
                episode, episode["path_direction_deg"], episode["target_waypoint"]
            ) or fallback_budget_exhausted(
                episode["fallback_distance_m"], episode["fallback_elapsed_sec"],
                RTK_FALLBACK_MAX_DISTANCE_M, RTK_FALLBACK_MAX_ACTIVE_SEC,
            ):
                self._pause_imu_odom_fallback(
                    "imu_odom_fallback_limit_reached", now, lockout=False
                )
                self._advance_imu_odom_recovery(now, episode)
                return True
            if not episode.get("recovering"):
                self._advance_imu_odom_recovery(now, episode)
            if episode.get("active"):
                self._publish_imu_odom_fallback_speed(episode)
            return True
        if episode and episode.get("pause_reason") == "imu_odom_fallback_limit_reached":
            self.publish_stop_speed()
            self._advance_imu_odom_recovery(now, episode)
            return True
        if episode and self.rtk_solution_ready:
            if episode.get("fixed_since") is None:
                episode["fixed_since"] = now
            elif now - episode["fixed_since"] >= RTK_FALLBACK_BUDGET_RESET_FIXED_SEC:
                self.get_logger().info("[RTK备用定位] 双Fixed连续稳定5s，重置备用额度")
                self._fallback_episode = None
                self._fallback_localization_mode = "RTK_TRACKING"
        elif episode:
            episode["fixed_since"] = None
        if (
            self._rtk_position_loss_since is not None
            and now - self._rtk_position_loss_since >= RTK_FALLBACK_QUALITY_LOSS_DELAY
        ):
            reason = self._fallback_entry_block_reason(now)
            if reason:
                self._pause_imu_odom_fallback(
                    "imu_odom_fallback_ineligible", now, lockout=True
                )
                self._fallback_last_exit_reason = reason
                self.get_logger().error(
                    f"[RTK备用定位] 位置质量丢失已持续"
                    f"{now - self._rtk_position_loss_since:.2f}s，"
                    f"当前状态不允许备用行驶：{reason}"
                )
                return True
            self._begin_imu_odom_fallback(now)
            episode = self._fallback_episode
            if self._fallback_segment_end_reached(
                episode, episode["path_direction_deg"], episode["target_waypoint"]
            ) or fallback_budget_exhausted(
                episode["fallback_distance_m"], episode["fallback_elapsed_sec"],
                RTK_FALLBACK_MAX_DISTANCE_M, RTK_FALLBACK_MAX_ACTIVE_SEC,
            ):
                self._pause_imu_odom_fallback(
                    "imu_odom_fallback_limit_reached", now, lockout=False
                )
                self._advance_imu_odom_recovery(now, episode)
                return True
            self._publish_imu_odom_fallback_speed(episode)
            return True
        return False

    def _fallback_diagnostics_active(self) -> bool:
        return bool(
            self._fallback_episode or self._fallback_lockout_reason
            or self._rtk_position_loss_since is not None
        )

    def _clear_imu_odom_fallback_session(self):
        self._fallback_candidate = None
        self._fallback_episode = None
        self._fallback_lockout_reason = None
        self._fallback_position_blend = None
        self._rtk_position_loss_since = None
        self._fallback_localization_mode = "RTK_TRACKING"
        self._fallback_last_exit_reason = None

    def _rtk_motion_stale(self, stamp_ns):
        age = (stamp_ns - self._motion_gga_ns) / 1e9
        return (self._wtrtk_restart_in_progress or not self._motion_gga_ns
                or not 0 <= age <= RTK_MOTION_MAX_GGA_AGE_SEC)

    def _hold_for_rtk_motion(self):
        """运动保护独立于故障码 8 的 10 秒断流上报。"""
        if self._rtk_motion_stale(self.get_clock().now().nanoseconds):
            if not self._rtk_motion_hold:
                self.get_logger().warn("[RTK断流] 定位帧过期，停车等待新定位")
            self._rtk_motion_hold = True
            self._heading_stability_history.clear()
            self._last_heading_stable = False
            self._position_trusted_time = None
            self._arrival_confirmation.reset()
            self.publish_stop_speed()
            if self.geofence_recovery_active:
                self._abort_geofence_recovery("rtk_data_stale")
            if self._fallback_episode or self._fallback_candidate:
                self._clear_imu_odom_fallback_session()
            self.handle_rtk_data_timeout()
            return True
        if not self._rtk_motion_hold:
            return False
        if (not self._position_sample_trusted or not self.rtk_solution_ready
                or self._position_guard.blocked or self.rtk_data_timed_out
                or self._position_trusted_time is None
                or time.monotonic() - self._position_trusted_time > RTK_MOTION_MAX_GGA_AGE_SEC):
            self.publish_stop_speed()
            return True
        if not self._last_heading_stable:
            self.publish_stop_speed()
            return True
        # 仅解除额外的输出闭锁，原暂停原因、围栏及 IO 检查继续由状态机处理。
        self._rtk_motion_hold = False
        return False

    def _request_wtrtk_restart(self) -> None:
        if self._wtrtk_restart_in_progress:
            return
        self._wtrtk_restart_in_progress = True
        self._rtk_motion_hold = True
        self._heading_stability_history.clear()
        self._last_heading_stable = False
        self._wtrtk_last_restart_time = time.monotonic()
        self.publish_stop_speed()
        self.get_logger().error(
            "[WTRTK] 姿态角持续异常超过阈值，停止导航并执行prepare-4ga/AT+CFG/AT+RESET"
        )

        if not self._wtrtk_restart_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("[WTRTK] 重启服务不可用，保持停车")
            self._wtrtk_restart_in_progress = False
            return
        future = self._wtrtk_restart_client.call_async(Trigger.Request())
        future.add_done_callback(self._finish_wtrtk_restart)

    def _finish_wtrtk_restart(self, future) -> None:
        self._motion_gga_ns = 0
        self._heading_stability_history.clear()
        self._last_heading_stable = False
        self._position_trusted_time = None
        try:
            result = future.result()
            if result.success:
                self.get_logger().warn(f"[WTRTK] {result.message}，等待串口数据恢复")
            else:
                self.get_logger().error(f"[WTRTK] 自动重启失败：{result.message}")
        except Exception as exc:
            self.get_logger().error(f"[WTRTK] 自动重启异常：{exc}")
        finally:
            self._wtrtk_restart_in_progress = False
            self._wtrtk_last_restart_time = time.monotonic()
            self._wtrtk_drift_since = None
            self._wtrtk_attitude_history.clear()

    def _service_wtrtk_data_restart(self, now: float, silence_sec: float) -> None:
        """长时间收不到有效 RTK 数据时调用 /wtrtk/restart 让模块重配输出。

        只在连续断流时动作，带冷却与次数上限；收到有效数据后由
        heading_callback 清零重试计数，避免一次真实的天线遮挡把上限吃光。
        """
        if self.wtrtk_data_restart_timeout_sec <= 0.0:
            return
        if not math.isfinite(silence_sec):
            return
        if silence_sec < self.wtrtk_data_restart_timeout_sec:
            return
        if self._wtrtk_restart_in_progress:
            return
        if self._wtrtk_data_restart_attempts >= WTRTK_DATA_RESTART_MAX_ATTEMPTS:
            if not self._wtrtk_data_restart_exhausted_logged:
                self._wtrtk_data_restart_exhausted_logged = True
                self.get_logger().error(
                    f"[RTK自愈] /wtrtk_data 已断流{silence_sec:.0f}s，"
                    f"自动重启已达{WTRTK_DATA_RESTART_MAX_ATTEMPTS}次上限，"
                    "停止自动重启，等待人工处理")
            return
        last = self._wtrtk_data_restart_last_time
        if last is not None and now - last < WTRTK_DATA_RESTART_COOLDOWN_SEC:
            return
        self._wtrtk_data_restart_attempts += 1
        self._wtrtk_data_restart_last_time = now
        self.get_logger().warn(
            f"[RTK自愈] /wtrtk_data 已断流{silence_sec:.0f}s，"
            f"第{self._wtrtk_data_restart_attempts}/"
            f"{WTRTK_DATA_RESTART_MAX_ATTEMPTS}次调用 /wtrtk/restart")
        self._request_wtrtk_restart()

    def _check_wtrtk_attitude_drift(self, msg: WTRTK, now: float) -> None:
        if not self.enable_wtrtk_auto_restart:
            return
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            self._wtrtk_drift_since = None
            return
        limit = self.wtrtk_auto_restart_angle_limit_deg
        ax = float(msg.angle_x)
        ay = float(msg.angle_y)
        heading = float(msg.ins_heading)
        if not all(math.isfinite(value) for value in (ax, ay, heading)):
            self._wtrtk_drift_since = None
            self._wtrtk_attitude_history.clear()
            return
        if (
            getattr(self, "_wtrtk_last_restart_time", None) is not None
            and now - self._wtrtk_last_restart_time < 60.0
        ):
            return
        self._wtrtk_attitude_history.append((now, ax, ay, heading))
        recent = [sample for sample in self._wtrtk_attitude_history
                  if now - sample[0] <= 5.0]
        severe = (
            math.isfinite(float(msg.angle_x))
            and math.isfinite(float(msg.angle_y))
            and (abs(ax) >= limit or abs(ay) >= limit)
            and len(recent) >= 10
        )
        if severe:
            ranges = [max(item[index] for item in recent) - min(item[index] for item in recent)
                      for index in (1, 2, 3)]
            severe = ranges[0] >= 2.0 or ranges[1] >= 2.0 or ranges[2] >= 5.0
        if not severe:
            self._wtrtk_drift_since = None
            return
        if self._wtrtk_drift_since is None:
            self._wtrtk_drift_since = now
            return
        if (
            now - self._wtrtk_drift_since >= self.wtrtk_auto_restart_drift_timeout_sec
            and not self._wtrtk_restart_in_progress
        ):
            self._request_wtrtk_restart()

    def heading_callback(self, msg: WTRTK) -> None:
        now = time.monotonic()
        last_receive = getattr(self, "_wtrtk_receive_monotonic", None)
        self._wtrtk_receive_monotonic = now
        if (last_receive is not None
                and now - last_receive > WTRTK_RECEIVE_GAP_WARN_SEC):
            last_warn = getattr(self, "_wtrtk_gap_warn_monotonic", None)
            if last_warn is None or now - last_warn >= 2.0:
                self._wtrtk_gap_warn_monotonic = now
                stamp = msg.header.stamp
                header_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                header_age = (
                    self.get_clock().now().nanoseconds - header_stamp_ns
                ) / 1e9
                self.get_logger().warn(
                    f"[WTRTK接收] 间隔{now - last_receive:.2f}s，"
                    f"header年龄{header_age:.2f}s，"
                    f"position_stamp_ns={msg.position_stamp_ns}，"
                    f"pos={msg.position_status} fix={msg.fix_status}"
                )
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns <= self._last_wtrtk_stamp_ns:
            return
        self._last_wtrtk_stamp_ns = stamp_ns
        if (not self._wtrtk_restart_in_progress
                and self._motion_gga_ns < msg.position_stamp_ns <= stamp_ns):
            self._motion_gga_ns = msg.position_stamp_ns
        self.last_wtrtk_time = now
        if self.nav_context.get("pause_reason") == "rtk_timeout":
            if self._rtk_recovery_last_frame_time is not None:
                gap = now - self._rtk_recovery_last_frame_time
                self._rtk_recovery_max_gap = max(
                    self._rtk_recovery_max_gap, gap
                )
                if gap > RTK_DATA_TIMEOUT:
                    self._rtk_recovery_since = None
                    self._rtk_recovery_sample_count = 0
                    self._rtk_recovery_max_gap = 0.0
            self._rtk_recovery_last_frame_time = now
            self._rtk_recovery_sample_count += 1
        self._check_wtrtk_attitude_drift(msg, now)
        zero_angle_data = msg.angle_x == 0.0 and msg.angle_y == 0.0
        if zero_angle_data:
            if self.zero_angle_start_time is None:
                self.zero_angle_start_time = now
        else:
            self.zero_angle_start_time = None
        if self.rtk_data_timed_out and not zero_angle_data:
            self.get_logger().info("[RTK数据恢复] 已重新收到/wtrtk_data")
            self.rtk_data_timed_out = False
            if self._wtrtk_data_restart_attempts:
                self.get_logger().info(
                    "[RTK自愈] RTK 数据已恢复，重置自动重启计数"
                )
            self._wtrtk_data_restart_attempts = 0
            self._wtrtk_data_restart_exhausted_logged = False

        # 必须先解析本帧RTK质量，再决定该航向能否进入AUTO门控稳定窗口。
        position_status = msg.position_status
        orientation_status = msg.fix_status
        position_data_valid = msg.position_data_valid
        current_sample_fixed = (
            position_data_valid
            and position_status == 4
            and orientation_status == 4
        )
        position_quality_ok = position_data_valid and position_status == 4
        self._update_fallback_quality_state(
            now, position_quality_ok, current_sample_fixed
        )

        ins_heading_deg = msg.ins_heading
        self.raw_ins_heading = float(ins_heading_deg)
        self.imu_yaw = ins_heading_deg  + self.rtk_install_offset # + x degree
        self.imu_yaw = math.fmod(self.imu_yaw + 180.0, 360.0) - 180.0
        self.imu_initialized = True
        if now - self.last_heading_diagnostic_log_time >= 1.0:
            self.get_logger().debug(
                f"[航向诊断] raw={self.raw_ins_heading:.2f}, "
                f"offset={self.rtk_install_offset:.2f}, "
                f"yaw={self.imu_yaw:.2f}, "
                f"pos={msg.position_status}, "
                f"fix={msg.fix_status}, "
                f"ins={msg.ins_flag}"
            )
            self.last_heading_diagnostic_log_time = now
        self._check_waypoint_attitude_change(msg, now)
        imu_msg= Float32()
        imu_msg.data = self.imu_yaw
        self.imu_heading_pub.publish(imu_msg)

        active_nav_state = (
            self.nav_context.get("nav_state")
            if hasattr(self, "nav_context")
            else NavState.IDLE
        )
        active_nav = (
            self.current_control_mode == ControlMode.AUTO_CLEANING
            and active_nav_state not in (
                NavState.IDLE, NavState.PAUSE, NavState.COMPLETED
            )
        )
        orientation_float_sample = (
            active_nav
            and active_nav_state == NavState.WAYPOINT_MOVE
            and position_data_valid
            and position_status == 4
            and orientation_status == 5
            and math.isfinite(self.imu_yaw)
            and not self.boundary_correct_locked
            and not self.nav_context.get("calibration_active")
            and not self.nav_context.get("retreat_active")
            and not self.nav_context.get("force_bearing_mode")
        )
        if current_sample_fixed:
            self._last_dual_fixed_heading_deg = self.imu_yaw
            self._orientation_float_since = None
            self._orientation_float_heading_history.clear()
            if self.rtk_orientation_degraded:
                self.get_logger().info(
                    "[RTK定向降级] Ori 4恢复，退出低速降级运行"
                )
            self.rtk_orientation_degraded = False
        elif orientation_float_sample:
            if self._orientation_float_since is None:
                self._orientation_float_since = now
            self._orientation_float_heading_history.append((now, self.imu_yaw))
            while (
                self._orientation_float_heading_history
                and now - self._orientation_float_heading_history[0][0]
                > ORIENTATION_FLOAT_STABILITY_WINDOW
            ):
                self._orientation_float_heading_history.popleft()
            self.rtk_orientation_degraded = is_orientation_float_heading_safe(
                now,
                self.imu_yaw,
                self._last_dual_fixed_heading_deg,
                self._orientation_float_since,
                list(self._orientation_float_heading_history),
            )
            if (
                self.rtk_orientation_degraded
                and now - self._last_orientation_float_log_time >= 5.0
            ):
                heading_deviation = abs(
                    self.normalize_angle(
                        self.imu_yaw - self._last_dual_fixed_heading_deg
                    )
                )
                self.get_logger().warn(
                    f"[RTK定向降级] 定位Fixed/定向Float，IMU航向稳定"
                    f"（相对双Fixed基准偏差={heading_deviation:.1f}°），"
                    f"允许以{ORIENTATION_FLOAT_SPEED_SCALE:.0%}速度继续WAYPOINT_MOVE"
                )
                self._last_orientation_float_log_time = now
        else:
            self._orientation_float_since = None
            self._orientation_float_heading_history.clear()
            self.rtk_orientation_degraded = False
        if current_sample_fixed:
            self._rtk_quality_loss_since = None
        elif self._rtk_quality_loss_since is None:
            self._rtk_quality_loss_since = now
            if (
                active_nav
                and not self._auto_heading_gate_pending
                and now - self._last_rtk_quality_loss_log_time >= 5.0
            ):
                self.get_logger().warn(
                    f"[RTK质量去抖] 定位/定向离开Fixed，连续"
                    f"{RTK_QUALITY_LOSS_DEBOUNCE:.1f}s后暂停导航"
                )
                self._last_rtk_quality_loss_log_time = now

        quality_loss_exceeded = has_rtk_quality_loss_exceeded(
            now, self._rtk_quality_loss_since
        )
        orientation_quality_lost = (
            active_nav
            and position_data_valid
            and position_status == 4
            and orientation_status != 4
        )
        # 定向非 Fixed 也必须服从统一的质量去抖；否则单帧 Float 会绕过
        # RTK_QUALITY_LOSS_DEBOUNCE，造成导航立即进入航向门控。
        if (
            quality_loss_exceeded
            and active_nav
            and not self._auto_heading_gate_pending
        ):
            self._prepare_auto_cleaning_heading_gate(
                "RTK定向非Fixed" if orientation_quality_lost else "RTK质量丢失",
                force=True,
                preserve_heading_history=True,
            )

        # AUTO门控期间机器人保持停车，只在此阶段采集稳定性样本。
        tracking_active = self._auto_heading_gate_pending or self._rtk_motion_hold

        if tracking_active:
            # 非 Fixed 帧不能进入稳定窗口。短时 Float 只桥接已有 Fixed 历史，
            # 超过质量桥接窗口的失锁会在上方清空历史，恢复后从新 Fixed 帧重新采集。
            can_track_heading = current_sample_fixed
            short_range = float("inf")
            settle_range = float("inf")
            short_ready = False
            settle_ready = False
            short_history = []
            settle_history = []
            is_stable = False
            if self._auto_heading_gate_pending:
                if not current_sample_fixed:
                    if self._auto_heading_gate_quality_lost_since is None:
                        self._auto_heading_gate_quality_lost_since = now
                    gap_elapsed = now - self._auto_heading_gate_quality_lost_since
                    window_invalidated = (
                        gap_elapsed > HEADING_QUALITY_GAP_MAX
                        and not self._auto_heading_gate_quality_gap_invalidated
                    )
                    if window_invalidated:
                        self._heading_stability_history.clear()
                        self._last_heading_stable = False
                        self._auto_heading_gate_start_time = None
                        self.get_logger().warn(
                            f"[AUTO航向门控] RTK质量失锁{gap_elapsed:.1f}s，"
                            f"超过{HEADING_QUALITY_GAP_MAX:.1f}s桥接窗口，"
                            "清空航向稳定窗口；恢复双Fixed后需重新连续采样"
                        )
                        self._auto_heading_gate_quality_gap_invalidated = True
                    self._auto_heading_gate_quality_fixed = False
                    self._auto_heading_gate_fixed_since = None
                elif not self._auto_heading_gate_quality_fixed:
                    gap_elapsed = (
                        now - self._auto_heading_gate_quality_lost_since
                        if self._auto_heading_gate_quality_lost_since is not None
                        else float("inf")
                    )
                    # 首次 Fixed 或质量桥接窗口超时后，必须开始一轮新的收敛采样。
                    # 短时 Float 保留历史，仅增加连续 Fixed 确认。
                    if (
                        not self._auto_heading_gate_seen_fixed
                        or gap_elapsed > HEADING_QUALITY_GAP_MAX
                    ):
                        self._heading_stability_history.clear()
                        self._last_heading_stable = False
                        self._auto_heading_gate_start_time = now
                    elif self._auto_heading_gate_start_time is None:
                        self._auto_heading_gate_start_time = now
                    self._auto_heading_gate_seen_fixed = True
                    self._auto_heading_gate_quality_fixed = True
                    self._auto_heading_gate_fixed_since = now
                    self._auto_heading_gate_quality_lost_since = None
                    self._auto_heading_gate_quality_gap_invalidated = False
                    self.get_logger().info(
                        "[AUTO航向门控] 定位与定向均为Fixed，"
                        + (
                            f"保留{gap_elapsed:.1f}s短时Float前的航向窗口，"
                            f"确认{HEADING_FIXED_CONFIRM_WINDOW:.1f}s后复核"
                            if gap_elapsed <= HEADING_QUALITY_GAP_MAX
                            and self._auto_heading_gate_seen_fixed
                            and bool(self._heading_stability_history)
                            else f"开始采集{HEADING_STABILITY_WINDOW:.0f}s短窗和"
                            f"{HEADING_STABILITY_SETTLE_WINDOW:.0f}s收敛窗"
                        )
                    )

            if can_track_heading:
                vehicle_heading_360 = (self.imu_yaw + 360) % 360
                self._heading_stability_history.append((now, vehicle_heading_360))
                while (self._heading_stability_history
                       and now - self._heading_stability_history[0][0]
                       > HEADING_STABILITY_HISTORY_RETENTION):
                    self._heading_stability_history.popleft()

                short_history = [sample for sample in self._heading_stability_history
                                 if now - sample[0] <= HEADING_STABILITY_WINDOW]
                settle_history = [sample for sample in self._heading_stability_history
                                  if now - sample[0] <= HEADING_STABILITY_SETTLE_WINDOW]
                short_window_dur = now - short_history[0][0] if short_history else 0.0
                settle_window_dur = (now - self._heading_stability_history[0][0]
                                     if self._heading_stability_history else 0.0)
                short_ready = (
                    len(short_history) >= 20
                    and short_window_dur >= HEADING_STABILITY_WINDOW - 0.5
                )
                settle_ready = (
                    len(settle_history) >= 20
                    and settle_window_dur >= HEADING_STABILITY_SETTLE_WINDOW
                )
                if short_ready:
                    short_range = self._circular_heading_span([h for _, h in short_history])
                if settle_ready:
                    settle_range = self._circular_heading_span([h for _, h in settle_history])
                is_stable = (
                    short_range <= HEADING_STABILITY_RANGE
                    and settle_range <= HEADING_STABILITY_SETTLE_RANGE
                )

                # 首次出仓清扫不能仅凭“稳定”放行；152°这类稳定但反向的
                # 航向会让初始移动沿错误方向行驶。清空窗口后重新采集，
                # 直到稳定航向落入现场标定的作业方向范围。
                initial_direction_valid = (
                    not self._auto_heading_gate_initial_direction_required
                    or INITIAL_HEADING_MIN <= self.imu_yaw <= INITIAL_HEADING_MAX
                )
                if is_stable and not initial_direction_valid:
                    is_stable = False
                    self._heading_stability_history.clear()
                    self._auto_heading_gate_start_time = now
                    self.get_logger().warn(
                        f"[AUTO航向门控] 航向稳定但方向错误：IMU={self.imu_yaw:.1f}°，"
                        f"要求{INITIAL_HEADING_MIN:.0f}°~{INITIAL_HEADING_MAX:.0f}°，"
                        "清空稳定窗口并重新等待"
                    )

            self._heading_short_range = short_range
            self._heading_settle_range = settle_range
            self._heading_short_ready = short_ready
            self._heading_settle_ready = settle_ready
            self._heading_quality_gap_elapsed = (
                now - self._auto_heading_gate_quality_lost_since
                if self._auto_heading_gate_quality_lost_since is not None
                else 0.0
            )

            if is_stable != self._last_heading_stable:
                if is_stable:
                    self.get_logger().info(
                        f"[航向稳定] {HEADING_STABILITY_WINDOW:.0f}s波动="
                        f"{short_range:.2f}°，"
                        f"{HEADING_STABILITY_SETTLE_WINDOW:.0f}s收敛波动="
                        f"{settle_range:.2f}°，通过AUTO门控"
                    )
                else:
                    self.get_logger().warn(
                        f"[航向不稳定] {HEADING_STABILITY_WINDOW:.0f}s波动="
                        f"{short_range:.2f}°，"
                        f"{HEADING_STABILITY_SETTLE_WINDOW:.0f}s收敛波动="
                        f"{settle_range:.2f}°"
                    )
            self._last_heading_stable = is_stable

        stable_msg = Bool()
        stable_msg.data = self._last_heading_stable
        self.heading_stable_pub.publish(stable_msg)

        if position_status < 0:
            self.get_logger().warn("GPS信号无效")
            self.last_gps_status = -1

        status_map = {0: "未定位", 1: "单点", 2: "差分", 5: "RTK Float", 4: "RTK Fixed"}
        if position_status != self.last_gps_status:
            # self.get_logger().info(f"GPS状态：{status_map[position_status]}")
            self.last_gps_status = position_status
        self.last_orientation_status = orientation_status
        self.position_data_valid = position_data_valid
        self.rtk_solution_ready = current_sample_fixed
        if not self.rtk_solution_ready:
            # RTK 一旦离开双 Fixed，立即结束区域屏蔽；后续 IO 帧恢复正常边界判定。
            self._exit_ultrasonic_suppression("rtk_not_fixed")

        if (not self.rtk_data_timed_out and not self.heading_timed_out
                and self.nav_context.get("pause_reason") != "rtk_timeout"):
            self.clear_rtk_error_bits(ERROR_RTK_TIMEOUT)

        quality_loss_debouncing = (
            active_nav
            and not self._auto_heading_gate_pending
            and not quality_loss_exceeded
        )
        if not self.rtk_solution_ready:
            self.set_rtk_error_bits(ERROR_RTK_NOT_FIXED)
            if (
                not quality_loss_debouncing
                and hasattr(self, 'nav_context')
                and self.nav_context["nav_state"] not in [
                    NavState.IDLE, NavState.PAUSE, NavState.COMPLETED
                ]
            ):
                self.nav_context["pre_pause_state"] = self.nav_context["nav_state"]
                self.nav_context["pause_reason"] = "rtk_not_fixed"
                self.nav_context["brush_active"] = self.brush_active
                if now - self._last_rtk_pause_log_time >= 5.0:
                    self.get_logger().warn(
                        f"[RTK状态] 定位={status_map.get(position_status, '未知')}，"
                        f"定向={status_map.get(orientation_status, '未知')}，"
                        f"GGA有效={position_data_valid}，暂停导航"
                        f"（保存状态：{self.nav_context['pre_pause_state']}）"
                    )
                    self._last_rtk_pause_log_time = now
                self.nav_context["nav_state"] = NavState.PAUSE
                self.nav_running = False
                stop_speed = Vector3()
                self.publish_nav_state(NavState.PAUSE)
                self.publish_stop_speed()
            elif (
                not quality_loss_debouncing
                and
                hasattr(self, 'nav_context')
                and self.nav_context["nav_state"] == NavState.PAUSE
                and self.nav_context.get("pause_reason") == "rtk_timeout"
            ):
                # 数据恢复但定位仍非固定解：由超时暂停转为非固定解暂停，继续停车。
                self.nav_context["pause_reason"] = "rtk_not_fixed"
                self.nav_running = False
                self.publish_nav_state(NavState.PAUSE)
                self.publish_stop_speed()
                if now - self._last_rtk_pause_log_time >= 5.0:
                    self.get_logger().warn(
                        f"[RTK状态] 数据已恢复但定位={status_map.get(position_status, '未知')}，"
                        f"定向={status_map.get(orientation_status, '未知')}，"
                        f"GGA有效={position_data_valid}，"
                        "暂停原因切换为rtk_not_fixed"
                    )
                    self._last_rtk_pause_log_time = now
        else:
            if hasattr(self, 'nav_context') and self.nav_context["nav_state"] == NavState.PAUSE and self.heading_timed_out:
                return  # 航向异常导致的暂停，不清理错误码也不恢复导航
            self.clear_rtk_error_bits(ERROR_RTK_NOT_FIXED)
            if (
                hasattr(self, 'nav_context')
                and self.nav_context["nav_state"] == NavState.PAUSE
                and self.nav_context.get("pause_reason") == "rtk_not_fixed"
            ):
                if self.nav_context.get("calibration_quality_resume_pending"):
                    if self._calibration_quality_fixed_since is None:
                        self._calibration_quality_fixed_since = now
                    fixed_elapsed = now - self._calibration_quality_fixed_since
                    if fixed_elapsed < CALIBRATION_QUALITY_RECOVERY_SEC:
                        return
                    resume_state = self.nav_context.get("pre_pause_state") or NavState.WAYPOINT_CALIB
                    self.nav_context["calibration_quality_resume_pending"] = False
                    self.nav_context["calibration_active"] = True
                    self.nav_context["calib_generator"] = None
                    self.nav_context["nav_state"] = resume_state
                    self.nav_context["pause_reason"] = None
                    self.nav_context["pre_pause_state"] = None
                    self._calibration_quality_fixed_since = None
                    self.multi_waypoint_generator = None
                    self.nav_running = False
                    self.publish_nav_state(resume_state)
                    self.get_logger().info(
                        f"[RTK状态] 双Fixed稳定{fixed_elapsed:.1f}s，"
                        f"恢复原航向校准目标，继续{resume_state}"
                    )
                    return
                if now - self._last_rtk_recovery_log_time >= 5.0:
                    self.get_logger().info(
                        "[RTK状态] 定位与定向均恢复固定解，进入航向稳定门控，保持PAUSE"
                    )
                    self._last_rtk_recovery_log_time = now
                if self.current_control_mode == ControlMode.AUTO_CLEANING:
                    # heading_callback 会从恢复后的双 Fixed 样本重新采集收敛窗口；
                    # 此处只确保门控处于等待态。
                    self._prepare_auto_cleaning_heading_gate("RTK双Fixed恢复")
                else:
                    self.nav_context["nav_state"] = self.nav_context["pre_pause_state"]
                    self.nav_context["pause_reason"] = None
                    self.publish_nav_state(self.nav_context["nav_state"])
                    self.brush_active = self.nav_context.get("brush_active", False)
                    if self.brush_active:
                        self.publish_brush_speed(self.brush_speed_rpm)
                    else:
                        self.publish_brush_speed(0.0)
                # RTK Float期间定时器可能已清空生成器；保持未运行状态，
                # 由10Hz主循环统一按恢复后的nav_state重建并推进生成器。
                self.multi_waypoint_generator = None
                self.nav_running = False

        self._update_navigation_position(
            msg, now, position_quality_ok, current_sample_fixed
        )

    def _update_navigation_position(
        self, msg: WTRTK, now: float, position_quality_ok: bool, current_sample_fixed: bool
    ) -> None:
        """校验新车体中心定位后才更新导航、发布坐标和备用定位锚点。"""
        stamp_ns = msg.position_stamp_ns
        if not position_quality_ok or (
            self._position_guard.blocked and not current_sample_fixed
        ):
            self._position_guard.discard(stamp_ns)
            self._position_sample_trusted = False
            self._position_relocate_candidates.clear()
            self._arrival_confirmation.reset()
            if self._position_guard.blocked:
                self.publish_stop_speed()
            return
        raw_lon, raw_lat = msg.ins_longitude, msg.ins_latitude
        position = None
        car_lon, car_lat = raw_lon, raw_lat
        if (
            math.isfinite(raw_lon) and math.isfinite(raw_lat)
            and -180.0 <= raw_lon <= 180.0 and -90.0 < raw_lat < 90.0
            and (raw_lon != 0.0 or raw_lat != 0.0)
            and math.isfinite(self.imu_yaw)
        ):
            radius = 6378137.0
            heading_rad = math.radians(self.imu_yaw)
            delta_n = (
                self.antenna_offset_front * math.cos(heading_rad)
                - self.antenna_offset_left * math.sin(heading_rad)
            )
            delta_e = (
                self.antenna_offset_front * math.sin(heading_rad)
                + self.antenna_offset_left * math.cos(heading_rad)
            )
            car_lat = raw_lat - math.degrees(delta_n / radius)
            car_lon = raw_lon - math.degrees(
                delta_e / (radius * math.cos(math.radians(raw_lat)))
            )
            if -180.0 <= car_lon <= 180.0 and -90.0 < car_lat < 90.0:
                position = self.latlon_to_utm(car_lat, car_lon)
        was_blocked = self._position_guard.blocked
        episode = getattr(self, "_fallback_episode", None)
        reference = None
        odom_time = self.last_odom_time
        odom_is_fresh = (
            odom_time is not None
            and 0.0 <= now - odom_time <= RTK_FALLBACK_SENSOR_MAX_AGE
        )
        if (
            self.enable_imu_odom_fallback and episode
            and episode.get("integrating") and episode.get("estimator_valid")
            and odom_is_fresh
        ):
            reference = (
                episode["anchor_xy"][0] + episode["east_m"],
                episode["anchor_xy"][1] + episode["north_m"],
            )
        relocate = self._position_relocation_ready(
            position, stamp_ns, now, current_sample_fixed, odom_is_fresh
        )
        relocate_candidates = len(self._position_relocate_candidates)
        if not self._position_guard.update(
            position, stamp_ns,
            active=self.current_control_mode == ControlMode.AUTO_CLEANING,
            reference=reference, reference_tolerance=RTK_FALLBACK_RECOVERY_TOLERANCE_M,
            linear_velocity_mps=self.odom_linear_velocity_mps if odom_is_fresh else 0.0,
            relocate=relocate,
        ):
            if self._position_guard.blocked:
                self._position_sample_trusted = False
                self._arrival_confirmation.reset()
                if not was_blocked:
                    self.get_logger().warn(
                        f"[定位跳变] 位移{self._position_guard.last_distance:.3f}m，"
                        f"允许{self._position_guard.allowed_distance:.3f}m，"
                        "拒绝本帧并停车，等待可信位置恢复"
                    )
                    if episode and episode.get("integrating"):
                        episode["recovering"] = False
                        episode["recovery_fixed_since"] = None
                        episode["fixed_since"] = None
                        self._fallback_position_blend = None
                        self._pause_imu_odom_fallback("position_jump", now)
                    self._prepare_auto_cleaning_heading_gate("定位跳变", force=True)
                self.publish_stop_speed()
            elif not current_sample_fixed or position is None:
                self._position_sample_trusted = False
                self._arrival_confirmation.reset()
            return
        self._position_relocate_candidates.clear()
        if was_blocked:
            if relocate:
                self.get_logger().warn(
                    f"[定位跳变] 新位置持续偏移"
                    f"{self._position_guard.last_distance:.2f}m，"
                    f"连续{relocate_candidates}个双Fixed样本稳定，"
                    "自动重设可信位置并继续导航（无需人工切AUTO）"
                )
            else:
                self.get_logger().info(
                    "[定位跳变] 连续3个新样本恢复可信位置，解除位置阻塞"
                )
        car_gps_msg = NavSatFix()
        car_gps_msg.header = msg.header
        car_gps_msg.status.status = msg.position_status
        car_gps_msg.status.service = NavSatStatus.SERVICE_GPS
        car_gps_msg.latitude = car_lat
        car_gps_msg.longitude = car_lon
        car_gps_msg.altitude = msg.ins_altitude
        self.car_center_gps_pub.publish(car_gps_msg)

        if current_sample_fixed:
            self._last_dual_fixed_position_xy = position
            self._last_dual_fixed_position_lonlat = (car_lon, car_lat)
        nav_lon, nav_lat = car_lon, car_lat
        if current_sample_fixed:
            nav_lon, nav_lat = self._apply_fallback_position_blend(
                car_lon, car_lat, now
            )
        self.current_lat = nav_lat
        self.current_lon = nav_lon
        self.current_gps = (nav_lon, nav_lat)
        self.gps_update_sequence += 1
        self._position_sample_trusted = (
            current_sample_fixed
            and getattr(self, "_fallback_position_blend", None) is None
            and not (episode and episode.get("integrating"))
        )
        if not self._position_sample_trusted:
            self._arrival_confirmation.reset()
        if self._position_sample_trusted:
            self._position_trusted_time = now
            if (getattr(self, "enable_geofence", False)
                    and self.current_control_mode == ControlMode.AUTO_CLEANING):
                inside = self.check_geofence_position()
                recovery = self.geofence_recovery if self.geofence_recovery_active else None
                if inside and recovery:
                    recovery["entered_fence"] = True
                elif not inside and (not recovery or recovery.get("entered_fence")):
                    # 锁存由定时器处理，停车不能等到下一次控制周期。
                    if recovery:
                        recovery["boundary_violation"] = True
                    self.publish_stop_speed()

    def _position_relocation_ready(
        self,
        position,
        stamp_ns: int,
        now: float,
        current_sample_fixed: bool,
        odom_is_fresh: bool,
    ) -> bool:
        """判断跳变后的持续偏移能否自动重建可信位置。

        持续偏移不再要求人工切出 AUTO：车辆静止、双 Fixed 且新位置连续稳定，
        偏移量和围栏范围仍受限；任一条件不满足时保持原有停车等待。
        """
        candidates = self._position_relocate_candidates
        guard = self._position_guard
        if (
            not guard.blocked
            or position is None
            or not current_sample_fixed
            or self.current_control_mode != ControlMode.AUTO_CLEANING
            or not odom_is_fresh
            or not math.isfinite(self.odom_linear_velocity_mps)
            or abs(self.odom_linear_velocity_mps) > POSITION_RELOCATE_MAX_SPEED_MPS
        ):
            candidates.clear()
            return False
        anchor = guard.blocked_anchor
        if (
            anchor is None
            or math.dist(position, anchor) > POSITION_RELOCATE_MAX_OFFSET_M
        ):
            candidates.clear()
            return False
        if candidates and stamp_ns <= candidates[-1][0]:
            return False
        candidates.append((stamp_ns, position, now))
        while candidates and now - candidates[0][2] > POSITION_RELOCATE_WINDOW_SEC:
            candidates.pop(0)
        if len(candidates) < POSITION_RELOCATE_MIN_SAMPLES:
            return False
        span = (stamp_ns - candidates[0][0]) / 1e9
        if span < POSITION_RELOCATE_MIN_SPAN_SEC:
            return False
        center_x = sum(item[1][0] for item in candidates) / len(candidates)
        center_y = sum(item[1][1] for item in candidates) / len(candidates)
        if any(
            math.dist(item[1], (center_x, center_y)) > POSITION_RELOCATE_RADIUS_M
            for item in candidates
        ):
            candidates.clear()
            return False
        if getattr(self, "geofence_latched", False):
            return False
        if (
            getattr(self, "enable_geofence", False)
            and getattr(self, "geofence_payload", None) is not None
        ):
            allowed = point_allowed_by_payload(position, self.geofence_payload)
            if (
                not allowed
                and getattr(self, "geofence_entry_pending", False)
                and getattr(self, "geofence_entry_payload", None)
            ):
                allowed = point_allowed_by_payload(
                    position, self.geofence_entry_payload
                )
            if not allowed:
                return False
        return True

    def _confirm_waypoint_arrival(
        self, target_waypoint, tolerance: float = RTK_WAYPOINT_TOLERANCE
    ) -> bool:
        """消费新双 Fixed 定位；普通点三帧、首点五帧确认后才允许最终校准。"""
        nav_state = self.nav_context.get("nav_state")
        if (
            target_waypoint is None
            or self.current_control_mode != ControlMode.AUTO_CLEANING
            or nav_state not in (NavState.INITIAL_MOVE, NavState.WAYPOINT_MOVE)
            or not self._position_sample_trusted
            or self._position_guard.blocked
        ):
            self._arrival_confirmation.reset()
            return False
        self._arrival_confirmation.required_samples = (
            5 if nav_state == NavState.INITIAL_MOVE else 3
        )
        if (
            getattr(self, "enable_calib_slip_compensation", False)
            and self.nav_context.get("calib_slip_compensation_active")
        ):
            target_waypoint = (
                self.nav_context.get("calib_prebias_waypoint") or target_waypoint
            )
        return self._arrival_confirmation.update(
            (nav_state, self.current_waypoint_idx, tuple(target_waypoint)),
            self.gps_update_sequence,
            self.calc_distance_to_waypoint(target_waypoint),
            tolerance=tolerance,
        )

    def get_target_waypoint(self, current_waypoint_idx: int = None) -> Optional[Tuple[float, float, float]]:
        """获取当前目标航点（含航向角）。当前任务结束后只记录下一个路径，等待下一次任务启动。"""
        idx = current_waypoint_idx if current_waypoint_idx is not None else self.current_waypoint_idx
        finish_to_loading = getattr(
            self, "auto_cleaning_finish_to_loading", True
        )
        
        # 检查是否到达最后一个航点
        if idx >= len(self.waypoints):
            if finish_to_loading:
                self.get_logger().info(
                    "[RTKNav] 已到达当前路径文件的最后一个航点，本轮任务准备返回进仓点"
                )
            else:
                self.get_logger().info(
                    "[RTKNav] 已到达当前路径文件的最后一个航点，清扫结束后保持当前位置HOLD"
                )

            if self.pending_next_path_file is None:
                self.pending_next_path_file = self.get_next_path_file()
                if self.pending_next_path_file:
                    self.get_logger().info(f"[RTKNav] 已记录下一任务路径，待本轮COMPLETED后切换: {self.pending_next_path_file}")
                else:
                    self.get_logger().info("[RTKNav] 没有更多路径文件，本轮返仓后结束全部路径")

            if not finish_to_loading:
                return None

            approach_waypoint = getattr(
                self, "loading_approach_waypoint", None
            ) or self.loading_waypoint
            if approach_waypoint is not None and not self.return_to_loading_added:
                self.get_logger().info(
                    f"[RTKNav] 开始执行返回进仓前置点：{approach_waypoint}"
                )
                self.waypoints.append(approach_waypoint)
                self.waypoint_areas.append("")
                self.current_waypoint_idx = idx
                self.return_to_loading_added = True
                self._publish_motor_speed(0.0, 0.0, publish_legacy=False)
                self.get_logger().info(
                    f"[RTKNav] 进仓前置点追加成功，当前航点索引："
                    f"{self.current_waypoint_idx}，总航点数：{len(self.waypoints)}"
                )
                return approach_waypoint

            return None
        
        # 返回当前目标航点
        return self.waypoints[idx]

    # def calc_distance_to_waypoint(self, waypoint: Tuple[float, float, float]) -> float:
    #     if not self.current_gps:
    #         return float('inf')

    #     R = 6371000.0  # 地球半径（米）
    #     lon1, lat1 = self.current_gps
    #     lon2, lat2, _ = waypoint

    #     # 转换为弧度
    #     lon1_rad = math.radians(lon1)
    #     lat1_rad = math.radians(lat1)
    #     lon2_rad = math.radians(lon2)
    #     lat2_rad = math.radians(lat2)

    #     # Haversine公式计算距离
    #     delta_lon = lon2_rad - lon1_rad
    #     delta_lat = lat2_rad - lat1_rad

    #     a = math.sin(delta_lat / 2)**2 + math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(delta_lon / 2)** 2
    #     c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    #     return R * c
    def latlon_to_utm(self, lat: float, lon: float) -> Tuple[float, float]:
        """
        经纬度转UTM平面坐标（米）
        :param lat: 纬度
        :param lon: 经度
        :return: (utm_x, utm_y) 平面坐标，单位米
        """
        # WGS84椭球参数
        a = 6378137.0  # 长半轴
        f = 1 / 298.257223563  # 扁率
        e_sq = 2 * f - f ** 2  # 第一偏心率平方

        # 计算UTM投影带号（6度带）
        zone = int((lon + 180) / 6) + 1
        # 中央子午线经度
        lon0 = (zone - 1) * 6 - 180 + 3

        # 转换为弧度
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        lon0_rad = math.radians(lon0)

        # 子午线收敛角计算
        n = a / math.sqrt(1 - e_sq * math.sin(lat_rad) ** 2)
        t = math.tan(lat_rad) ** 2
        c = e_sq * math.cos(lat_rad) ** 2 / (1 - e_sq)
        a1 = math.cos(lat_rad) * (lon_rad - lon0_rad)

        # 计算UTM x坐标（东向）
        x = n * (a1 + (1 - t + c) * a1 ** 3 / 6 + (5 - 18 * t + t ** 2 + 72 * c - 58 * e_sq) * a1 ** 5 / 120)
        # 计算UTM y坐标（北向）
        m = a * ((1 - e_sq / 4 - 3 * e_sq ** 2 / 64 - 5 * e_sq ** 3 / 256) * lat_rad -
                (3 * e_sq / 8 + 3 * e_sq ** 2 / 32 + 45 * e_sq ** 3 / 1024) * math.sin(2 * lat_rad) +
                (15 * e_sq ** 2 / 256 + 45 * e_sq ** 3 / 1024) * math.sin(4 * lat_rad) -
                (35 * e_sq ** 3 / 3072) * math.sin(6 * lat_rad))
        y = m + n * math.tan(lat_rad) * (a1 ** 2 / 2 + (5 - t + 9 * c + 4 * c ** 2) * a1 ** 4 / 24 +
                                        (61 - 58 * t + t ** 2 + 600 * c - 330 * e_sq) * a1 ** 6 / 720)

        # 东向偏移500km，避免负数
        x = x * 0.9996 + 500000.0
        y *= 0.9996
        # 南半球偏移10000km（本方案默认北半球，若需支持南半球可添加判断）
        if lat < 0:
            y += 10000000.0

        return x, y
    def calc_distance_to_waypoint(self, waypoint: Tuple[float, float, float]) -> float:
        if not self.current_gps:
            return float('inf')
        
        # 获取当前位置和目标航点的经纬度
        lon1, lat1 = self.current_gps
        lon2, lat2, _ = waypoint

        # 转换为UTM平面坐标
        x1, y1 = self.latlon_to_utm(lat1, lon1)
        x2, y2 = self.latlon_to_utm(lat2, lon2)
        raw_distance = math.hypot(x2 - x1, y2 - y1)

        # 计算平面直线距离（米）
        distance = math.hypot(x2 - x1, y2 - y1)
        return distance

        # ========== 新增：距离过滤逻辑 ==========
        # 1. 突变检测：与历史距离差值超过阈值则视为异常
        # smooth_distance = raw_distance
        # if self.distance_cache:
        #     last_distance = self.distance_cache[-1]
        #     distance_diff = abs(raw_distance - last_distance)
        #     if distance_diff > DISTANCE_CHANGE_THRESHOLD:
        #         self.get_logger().warn(f"[距离过滤] 距离突变（当前{raw_distance:.2f}m，上一帧{last_distance:.2f}m，差值{distance_diff:.2f}m），使用历史平滑值")
        #         # 异常时使用历史平滑值
        #         smooth_distance = last_distance
        #     else:
        #         # 正常时加入缓存做滑动平均
        #         self.distance_cache.append(raw_distance)
        #         if len(self.distance_cache) > GPS_SMOOTH_WINDOW:
        #             self.distance_cache.pop(0)
        #         # 滑动平均平滑
        #         smooth_distance = sum(self.distance_cache) / len(self.distance_cache)
        # else:
        #     # 首次缓存初始化
        #     self.distance_cache.append(raw_distance)
        
        # return smooth_distance
    def smooth_angle(self, raw_angle: float, cache: list, window_size: int, change_threshold: float) -> float:
        """
        角度平滑与突变过滤通用函数（支持航向角）
        :param raw_angle: 原始角度（°），已归一化到[-180°, 180°]
        :param cache: 角度缓存列表
        :param window_size: 滑动窗口大小
        :param change_threshold: 突变阈值（°）
        :return: 过滤后的平滑角度
        """
        # 1. 突变检测：与上一个平滑角度差值超过阈值则视为异常
        smooth_angle = raw_angle
        if cache:
            last_smooth = cache[-1]
            # 计算角度差值（处理-180°和180°的连续问题）
            angle_diff = abs(raw_angle - last_smooth)
            angle_diff = min(angle_diff, 360 - angle_diff)  # 取最小角度差
            if angle_diff > change_threshold:
                self.get_logger().warn(f"[角度过滤] 角度突变（原始{raw_angle:.2f}°，上一帧{last_smooth:.2f}°，差值{angle_diff:.2f}°），使用历史值")
                smooth_angle = last_smooth
            else:
                # 正常时加入缓存做滑动平均
                cache.append(raw_angle)
                if len(cache) > window_size:
                    cache.pop(0)
                # 滑动平均平滑
                smooth_angle = sum(cache) / len(cache)
        else:
            # 首次缓存初始化
            cache.append(raw_angle)
        
        # 确保平滑后角度仍归一化到[-180°, 180°]
        smooth_angle = math.fmod(smooth_angle + 180.0, 360.0) - 180.0
        return smooth_angle
    def get_path_heading(self, waypoint: Tuple[float, float, float]) -> float:
        """获取目标航点的路径航向角（转换为rad并归一化, 与IMU基准一致）"""
        # 修正：航点航向角是绝对角度, 需叠加IMU校准偏移（让路径航向与IMU基准对齐）
        heading_deg = waypoint[2] + self.imu_calibration_offset
        heading_rad = math.radians(heading_deg)
        # return math.fmod(heading_rad + math.pi, 2 * math.pi) - math.pi
        return math.fmod(heading_deg + 180.0, 360.0) - 180.0

    # def get_heading_error(self, target_heading: float) -> float:
    #     """计算当前航向与目标航向的误差（归一化到[-180°, 180°]，单位：度）"""
    #     imu_yaw_normalized = ((self.imu_yaw + 180.0) % 360.0) - 180.0
    #     target_heading_normalized = ((target_heading + 180.0) % 360.0) - 180.0
    #     heading_error = target_heading_normalized - imu_yaw_normalized
    #     heading_error = ((heading_error + 180.0) % 360.0) - 180.0
    #     return heading_error
    def get_heading_error(self, target_heading: float) -> float:
        """计算当前航向与目标航向的误差（归一化到[-180°, 180°]，单位：度）"""
        # 将两个角度都归一化到 [-180°, 180°) 范围处理环形最短路径
        imu_normalized = self.imu_yaw % 360.0
        if imu_normalized >= 180.0:
            imu_normalized -= 360.0
        
        target_normalized = target_heading % 360.0
        if target_normalized >= 180.0:
            target_normalized -= 360.0
        
        # 计算误差
        heading_error = target_normalized - imu_normalized
        
        # 归一化到 [-180°, 180°]，确保不会超出范围
        while heading_error > 180.0:
            heading_error -= 360.0
        while heading_error <= -180.0:
            heading_error += 360.0
        
        return heading_error
    def get_ring_angle_diff(self, angle1: float, angle2: float) -> float:
        """
        计算两个归一化到[-180°,180°]角度的物理最短路径差值（绝对值）
        解决-180°和180°连续问题，如-170°和170°的差值为20°而非340°
        :param angle1: 角度1（°），已归一化[-180,180]
        :param angle2: 角度2（°），已归一化[-180,180]
        :return: 物理最短路径角度差（°），范围[0,180]
        """
        diff = abs(angle1 - angle2)
        # 取环形最短路径：差值>180°则取360°-差值
        return min(diff, 360.0 - diff)


    def normalize_angle(self, angle: float) -> float:
        """
        角度归一化到[-180°, 180°]
        """
        return ((angle + 180.0) % 360.0) - 180.0

    def calculate_path_bearing(self, start_lon: float, start_lat: float,
                              end_lon: float, end_lat: float) -> float:
        """
        计算路径段的方向角（从起点到终点的方位角）
        """
        x1, y1 = self.latlon_to_utm(start_lat, start_lon)
        x2, y2 = self.latlon_to_utm(end_lat, end_lon)
        dx = x2 - x1
        dy = y2 - y1
        bearing = math.degrees(math.atan2(dx, dy))
        return self.normalize_angle(bearing)

    def calculate_lateral_error(self, current_pos: Tuple[float, float],
                               path_start: Tuple[float, float],
                               path_end: Tuple[float, float]) -> float:
        """
        计算横向误差（cross-track error）
        """
        cx, cy = self.latlon_to_utm(current_pos[1], current_pos[0])
        ax, ay = self.latlon_to_utm(path_start[1], path_start[0])
        bx, by = self.latlon_to_utm(path_end[1], path_end[0])
        dx = bx - ax
        dy = by - ay
        len_sq = dx * dx + dy * dy
        if len_sq < 0.0001:
            return math.hypot(cx - ax, cy - ay)
        ap_dx = cx - ax
        ap_dy = cy - ay
        t = max(0.0, min(1.0, (ap_dx * dx + ap_dy * dy) / len_sq))
        cross = ap_dx * dy - ap_dy * dx
        lateral_error = cross / math.sqrt(len_sq)
        return lateral_error

    def _speed_for_lateral_error_growth(self, base_speed: float,
                                        lateral_error: float) -> float:
        """横向误差连续增大时降速，给 Stanley 留出收敛时间。"""
        if not math.isfinite(lateral_error):
            return base_speed
        abs_error = abs(lateral_error)
        previous = self.nav_context.get("lateral_error_abs", abs_error)
        if abs_error > previous + 0.03:
            count = self.nav_context.get("lateral_error_growth_count", 0) + 1
        else:
            count = 0
        self.nav_context["lateral_error_abs"] = abs_error
        self.nav_context["lateral_error_growth_count"] = count
        if count < 3:
            return base_speed
        return min(base_speed, LINEAR_SPEED_BASE * 0.5)

    def _should_recover_slip_by_target_bearing(self, lateral_offset, distance):
        """仅在远离到点减速区、横向偏移可信时提前切换目标方位接近。"""
        return (
            math.isfinite(lateral_offset)
            and abs(lateral_offset) >= SLOPE_RECOVERY_LATERAL_OFFSET
            and distance > LOW_DISTANCE
        )

    def _reset_heading_abnormal_tracking(self) -> None:
        """进入非航向类暂停或恢复运动前，清除跨暂停累计的航向异常计时。"""
        self.nav_context["angle_abnormal_count"] = 0
        self.heading_abnormal_start_time = None
        self.heading_timed_out = False

    def _slip_recovery_motion_evidence(self, now: float) -> bool:
        """本航段确有位移或最近窗口内有轮速反馈，才算“确实有过运动”。"""
        if self.stanley_path_start is not None and self.current_gps:
            drift = self._calibration_position_drift(self.stanley_path_start)
            if drift is not None and drift >= WAYPOINT_SLIP_RECOVERY_MIN_MOTION_M:
                return True
        stamp_ns = getattr(self, "_boundary_drive_stamp_ns", None)
        if stamp_ns is not None:
            age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if 0.0 <= age <= WAYPOINT_SLIP_RECOVERY_MOTION_WINDOW_SEC:
                linear, angular = getattr(
                    self, "_boundary_drive_velocity", (float("nan"), float("nan"))
                )
                if (
                    (math.isfinite(linear) and abs(linear) >= 0.03)
                    or (math.isfinite(angular)
                        and abs(angular) >= BOUNDARY_STOP_ANGULAR_RAD_S)
                ):
                    return True
        if self._fallback_age(now, getattr(self, "last_odom_time", None)) <= (
            WAYPOINT_SLIP_RECOVERY_MOTION_WINDOW_SEC
        ):
            velocity = getattr(self, "odom_linear_velocity_mps", float("nan"))
            return math.isfinite(velocity) and abs(velocity) >= 0.03
        return False

    def _slip_recovery_envelope_allowed(self, current_lat, current_lon) -> bool:
        """只检查原地转向和短距离回位包络，不要求整条接近路径在围栏内。"""
        if not getattr(self, "enable_geofence", False):
            return True
        payload = getattr(self, "geofence_payload", None)
        if payload is None:
            return False
        try:
            start = self.latlon_to_utm(current_lat, current_lon)
            if not point_allowed_with_clearance(start, payload, 0.0):
                return False
            heading = self.imu_yaw if math.isfinite(self.imu_yaw) else 0.0
            for sign in (1.0, -1.0):
                dest_lon, dest_lat = offset_latlon_by_heading(
                    current_lon,
                    current_lat,
                    heading,
                    sign * WAYPOINT_SLIP_RECOVERY_ENVELOPE_M,
                )
                end = self.latlon_to_utm(dest_lat, dest_lon)
                if not segment_allowed_with_clearance(
                    start, end, payload, 0.0
                ):
                    return False
            return True
        except (TypeError, ValueError, OverflowError):
            return False

    def _should_start_waypoint_slip_recovery(
        self, lateral_error, distance, drive_direction,
        current_lat, current_lon, target_lat, target_lon,
    ) -> bool:
        """连续航向异常且横向偏差明显时，优先进入途中打滑专项校准。"""
        now = time.monotonic()
        trigger_m = float(getattr(
            self,
            "waypoint_slip_recovery_lateral_trigger_m",
            WAYPOINT_SLIP_RECOVERY_LATERAL_TRIGGER_M,
        ))
        if (
            drive_direction != "FORWARD"
            or self.nav_context.get("waypoint_slip_recovery_active")
            or self.nav_context.get("waypoint_recovery_active")
            or self._is_bridge_entry_waypoint()
            or self._is_bridge_approach_waypoint()
        ):
            return False
        if (
            lateral_error is None
            or not math.isfinite(lateral_error)
            or abs(lateral_error) < trigger_m
            or distance <= LOW_DISTANCE
        ):
            return False
        if (
            not self._position_sample_trusted
            or not self.rtk_solution_ready
            or self.last_gps_status != 4
            or self.last_orientation_status != 4
            or self._fallback_age(now, self._position_trusted_time) > 0.5
            or self._boundary_io_timed_out(now)
        ):
            return False
        if not self._slip_recovery_motion_evidence(now):
            return False
        if not self._slip_recovery_envelope_allowed(current_lat, current_lon):
            return False
        return True

    def _resume_feedback_still_moving(self, now: float) -> bool:
        """仅当轮速反馈新鲜且明确仍在运动时才判定未停稳。

        静止后部分电机不再刷新反馈时间戳，`/motor/drive_twist` 可能停发或
        长期保留最后一条低速采样；这两种情况都不能作为"车辆还在动"的
        依据（2026-12-11 现场：底盘 HOLD、rpm=0/0/0，恢复门控仍持续
        blocked，人工只能重启服务）。因此缺失或过期的反馈一律不阻塞，
        只保留"0.5s 内收到且线速度/角速度明显非零"这一条硬判据。
        """
        received = getattr(self, "_boundary_drive_receive_monotonic", None)
        if received is None:
            return False
        receive_age = now - received
        if not (0.0 <= receive_age <= RESUME_DRIVE_FEEDBACK_MAX_AGE):
            return False
        linear, angular = getattr(
            self, "_boundary_drive_velocity", (float("nan"), float("nan"))
        )
        moving = (
            math.isfinite(linear) and abs(linear) > RESUME_DRIVE_STILL_LINEAR_MPS
        ) or (
            math.isfinite(angular) and abs(angular) > RESUME_DRIVE_STILL_ANGULAR_RAD_S
        )
        return moving

    def _log_resume_feedback_stale_allowed(self, now: float) -> None:
        """记录恢复门控未等到"新鲜且仍在运动"反馈就放行的依据（3s 节流）。"""
        last = getattr(self, "_resume_feedback_stale_log_time", 0.0)
        if now - last < 3.0:
            return
        self._resume_feedback_stale_log_time = now
        received = getattr(self, "_boundary_drive_receive_monotonic", None)
        age_text = (
            f"{max(0.0, now - received):.2f}s" if received is not None else "无反馈"
        )
        linear, angular = getattr(
            self, "_boundary_drive_velocity", (float("nan"), float("nan"))
        )
        self.get_logger().warn(
            f"[恢复门控] 无新鲜运动反馈（年龄={age_text}），"
            f"按底盘{self.last_state}已停车放行："
            f"v={linear:+.3f}m/s w={angular:+.3f}rad/s"
        )

    def _motion_resume_gate(self, now: float) -> str:
        """暂停恢复前确认定位、航向、横向偏差和轮速反馈。

        返回 ok/calibrate/blocked：calibrate 表示应先原地校准再恢复运动。
        """
        target = self.nav_context.get("target_waypoint")
        if (
            not self.current_gps
            or not self._position_sample_trusted
            or not self.rtk_solution_ready
            or target is None
        ):
            return "blocked"
        if self._resume_feedback_still_moving(now):
            # 只有"新鲜反馈且明确仍在运动"才等待停稳；反馈停发、从未收到
            # 或低速残留（<0.05m/s、<0.2rad/s）均按 HOLD 已停车放行。
            return "blocked"
        self._log_resume_feedback_stale_allowed(now)
        if (self.nav_context.get("waypoint_recovery_active")
                or self.nav_context.get("waypoint_recovery_pending")
                or self.nav_context.get("manual_recovery_overshoot")):
            # 定位和停稳检查仍生效。暂停后由恢复段重新瞄准，不能先转回清扫线方向。
            return "ok"
        direction = self.stanley_path_direction
        if direction is None or not math.isfinite(float(direction)):
            direction = self.calculate_bearing(
                self.current_gps[1], self.current_gps[0],
                target[1], target[0],
            )
        # 桥架入口倒车时，路径方位与车体朝向相差180°，不能直接比较 IMU。
        drive_direction = self._ensure_bridge_entry_direction(float(direction))
        control_heading = self._body_heading_for_drive_direction(
            float(direction), drive_direction
        )
        heading_error = abs(self.normalize_angle(
            control_heading - self.imu_yaw
        ))
        lateral_error = None
        if self.stanley_path_start is not None:
            lateral_error = self.calculate_lateral_error(
                (self.current_gps[0], self.current_gps[1]),
                self.stanley_path_start,
                (target[0], target[1]),
            )
        if (
            heading_error > HEADING_ABNORMAL_THRESHOLD
            or (
                lateral_error is not None
                and math.isfinite(lateral_error)
                and abs(lateral_error) > POST_CALIB_RELEASE_LATERAL_M
            )
        ):
            return "calibrate"
        return "ok"

    def _log_resume_gate_blocked(self, now: float, label: str, decision: str) -> None:
        last = getattr(self, "_resume_gate_log_time", 0.0)
        if now - last < 3.0:
            return
        self._resume_gate_log_time = now
        target = self.nav_context.get("target_waypoint")
        received = getattr(self, "_boundary_drive_receive_monotonic", None)
        feedback_age = (now - received) if received is not None else float("nan")
        linear, angular = getattr(
            self, "_boundary_drive_velocity", (float("nan"), float("nan"))
        )
        self.get_logger().warn(
            f"[恢复门控] {label}未通过（{decision}），保持暂停："
            f"gps={'有' if self.current_gps else '无'} "
            f"trusted={bool(getattr(self, '_position_sample_trusted', False))} "
            f"rtk_ready={bool(getattr(self, 'rtk_solution_ready', False))} "
            f"target={'有' if target is not None else '无'} "
            f"fb_age={feedback_age:.2f}s v={linear:+.3f} w={angular:+.3f} "
            f"chassis={self.last_state}"
        )

    def _gate_resume_or_start_calibration(self, now: float, label: str) -> bool:
        """恢复前门控：ok 返回 False；需要校准时启动原地校准并返回 True。"""
        decision = self._motion_resume_gate(now)
        if decision == "ok":
            return False
        if decision == "calibrate" and self.current_gps:
            target = self.nav_context.get("target_waypoint")
            direction = self.stanley_path_direction
            if direction is None or not math.isfinite(float(direction)):
                if target is None:
                    self._log_resume_gate_blocked(now, label, decision)
                    self.publish_stop_speed()
                    return True
                direction = self.calculate_bearing(
                    self.current_gps[1], self.current_gps[0],
                    target[1], target[0],
                )
            self._reset_heading_abnormal_tracking()
            drive_direction = self._ensure_bridge_entry_direction(float(direction))
            target_heading = self._body_heading_for_drive_direction(
                float(direction), drive_direction
            )
            self.start_heading_recalibration(
                target_heading,
                self.normalize_angle(target_heading - self.imu_yaw),
                f"{label}前航向/横向门控",
            )
            self.nav_context["nav_state"] = NavState.WAYPOINT_CALIB
            self.nav_context["pause_reason"] = None
            self.nav_context["pre_pause_state"] = None
            self.multi_waypoint_generator = None
            self.nav_running = False
            self.publish_nav_state(NavState.WAYPOINT_CALIB)
            self.get_logger().warn(
                f"[恢复门控] {label}航向/横向未收敛，先执行原地校准"
            )
            return True
        self._log_resume_gate_blocked(now, label, decision)
        self.publish_stop_speed()
        return True

    def _update_traction_watchdog(self, left_speed, right_speed) -> bool:
        """有速度指令但轮速反馈持续为零时停车，避免把坡面滑移当作行驶。"""
        if not getattr(self, "enable_traction_protection", True):
            self.nav_context["traction_loss_since"] = None
            return False
        now = time.monotonic()
        if max(abs(left_speed), abs(right_speed)) < TRACTION_LOSS_CMD_MIN_RPM:
            self.nav_context["traction_loss_since"] = None
            return False
        stamp_ns = getattr(self, "_boundary_drive_stamp_ns", None)
        if stamp_ns is None:
            self.nav_context["traction_loss_since"] = None
            return False
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if not (0.0 <= age <= BOUNDARY_DRIVE_FEEDBACK_MAX_AGE):
            self.nav_context["traction_loss_since"] = None
            return False
        linear, angular = getattr(
            self, "_boundary_drive_velocity", (float("nan"), float("nan"))
        )
        # 现场左右电机对称安装，异号轮速表示车体前进/后退，同号表示原地转向。
        if left_speed * right_speed < 0.0:
            moving = math.isfinite(linear) and abs(linear) >= TRACTION_LOSS_LINEAR_MPS
        else:
            moving = math.isfinite(angular) and abs(angular) >= TRACTION_LOSS_ANGULAR_RAD_S
        if moving:
            self.nav_context["traction_loss_since"] = None
            return False
        since = self.nav_context.get("traction_loss_since")
        if since is None:
            self.nav_context["traction_loss_since"] = now
            return False
        if now - float(since) < TRACTION_LOSS_CONFIRM_SEC:
            return False
        self.nav_context["traction_loss_since"] = None
        self._reset_heading_abnormal_tracking()
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pause_reason"] = TRACTION_LOSS_PAUSE_REASON
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = getattr(self, "brush_active", False)
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(
            f"[牵引保护] 指令({left_speed:+.1f},{right_speed:+.1f})r/min 但轮速反馈"
            f"v={linear:+.3f}m/s w={angular:+.3f}rad/s 持续"
            f"{TRACTION_LOSS_CONFIRM_SEC:.1f}s，停车暂停等待人工处理"
        )
        return True

    def _record_waypoint_slip_failure(self, reason: str) -> None:
        if self.nav_context.get("waypoint_slip_recovery_active"):
            self.nav_context["waypoint_slip_failure_reason"] = reason

    def _pause_waypoint_slip_recovery(self, detail: str) -> None:
        """专项预算耗尽或出现不可恢复条件时停车等待人工处理。"""
        reason = (
            self.nav_context.get("waypoint_slip_failure_reason")
            or "waypoint_slip_correction_timeout"
        )
        self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.nav_context["waypoint_slip_recovery_active"] = False
        self.nav_context["calib_generator"] = None
        self.nav_context["calibration_active"] = False
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pause_reason"] = reason
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = getattr(self, "brush_active", False)
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(
            f"[途中打滑] {detail}，暂停等待人工处理（{reason}）"
        )

    def _mark_waypoint_slip_io_pause(self) -> None:
        """专项校准期间 IO 边界事件升级为暂停时，保留专项失败原因。"""
        if not self.nav_context.get("waypoint_slip_recovery_active"):
            return
        self.nav_context["waypoint_slip_failure_reason"] = "waypoint_slip_io_blocked"
        self.nav_context["waypoint_slip_recovery_active"] = False
        self.nav_context["pause_reason"] = "waypoint_slip_io_blocked"
        self.publish_nav_state(NavState.PAUSE)

    def _start_waypoint_slip_recovery(
        self, target_heading, lateral_error, distance,
        current_lat, current_lon,
    ) -> bool:
        """进入航点途中打滑专项校准；返回是否已切换状态。"""
        now = time.monotonic()
        context = self.nav_context
        max_retries = int(getattr(
            self,
            "waypoint_slip_recovery_max_retries",
            WAYPOINT_SLIP_RECOVERY_MAX_RETRIES,
        ))
        timeout_sec = float(getattr(
            self,
            "waypoint_slip_recovery_timeout_sec",
            WAYPOINT_SLIP_RECOVERY_TIMEOUT_SEC,
        ))
        retry_count = int(context.get("waypoint_slip_recovery_retry_count", 0))
        if retry_count >= max_retries:
            context["waypoint_slip_failure_reason"] = "waypoint_slip_diverged"
            self._pause_waypoint_slip_recovery(
                f"同航点专项校准已达{retry_count}次"
            )
            return False
        deadline = context.get("waypoint_slip_recovery_deadline")
        if deadline is not None and now > float(deadline):
            context["waypoint_slip_failure_reason"] = (
                "waypoint_slip_correction_timeout"
            )
            self._pause_waypoint_slip_recovery("专项校准总时限已耗尽")
            return False
        if deadline is None:
            context["waypoint_slip_recovery_deadline"] = (
                now + timeout_sec
            )
        context["waypoint_slip_recovery_active"] = True
        context["waypoint_slip_recovery_retry_count"] = retry_count + 1
        context["waypoint_slip_recovery_trigger_gps"] = (current_lon, current_lat)
        context["waypoint_slip_recovery_segment_start"] = self.stanley_path_start
        context["waypoint_slip_recovery_segment_direction"] = (
            self.stanley_path_direction
        )
        context["waypoint_slip_recovery_max_displacement"] = 0.0
        context["waypoint_slip_recovery_motion_observed"] = False
        context["waypoint_slip_feedback_missing_count"] = 0
        context["waypoint_slip_failure_reason"] = None
        context["is_angle_recalib"] = False
        context["calib_origin"] = CalibOrigin.WAYPOINT_SLIP_RECOVERY
        context["calibration_active"] = True
        context["calib_target_heading"] = target_heading
        context["calib_generator"] = self._create_calibration_generator(
            target_heading, context.get("target_waypoint")
        )
        context["nav_state"] = NavState.WAYPOINT_CALIB
        self._reset_boundary_cycle_tracking()
        self.publish_stop_speed()
        self.get_logger().warn(
            f"[途中打滑] 航点{self.current_waypoint_idx}横向偏差"
            f"{lateral_error:+.2f}m（阈值"
            f"{getattr(self, 'waypoint_slip_recovery_lateral_trigger_m', WAYPOINT_SLIP_RECOVERY_LATERAL_TRIGGER_M):.2f}m），"
            f"距目标{distance:.2f}m，进入第{retry_count + 1}/"
            f"{max_retries}次分段校准"
        )
        return True

    def _update_waypoint_slip_displacement(self, start_gps) -> None:
        if not self.nav_context.get("waypoint_slip_recovery_active"):
            return
        if not self._position_sample_trusted:
            return
        drift = self._calibration_position_drift(start_gps)
        if drift is None:
            return
        previous = float(self.nav_context.get(
            "waypoint_slip_recovery_max_displacement", 0.0
        ) or 0.0)
        if drift > previous:
            self.nav_context["waypoint_slip_recovery_max_displacement"] = drift

    def _slip_recovery_feedback_mismatch(self, left_speed, right_speed) -> bool:
        """平移回位时校验轮速反馈方向；持续无反馈也判定失败。"""
        if left_speed == 0.0 and right_speed == 0.0:
            self.nav_context["waypoint_slip_feedback_missing_count"] = 0
            return False
        # 本车左轮符号与右轮相反时才是平移；同号为原地转向，线速度接近 0。
        if left_speed * right_speed >= 0.0:
            self.nav_context["waypoint_slip_feedback_missing_count"] = 0
            return False
        stamp_ns = getattr(self, "_boundary_drive_stamp_ns", None)
        fresh = False
        linear = float("nan")
        angular = float("nan")
        if stamp_ns is not None:
            age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
            fresh = 0.0 <= age <= BOUNDARY_DRIVE_FEEDBACK_MAX_AGE
            if fresh:
                linear, angular = getattr(
                    self, "_boundary_drive_velocity", (float("nan"), float("nan"))
                )
        if fresh:
            if (
                (math.isfinite(linear) and abs(linear) >= 0.03)
                or (math.isfinite(angular) and abs(angular) >= 0.05)
            ):
                self.nav_context["waypoint_slip_recovery_motion_observed"] = True
            if math.isfinite(linear):
                self.nav_context["waypoint_slip_feedback_missing_count"] = 0
                expected = 1.0 if left_speed < 0.0 < right_speed else -1.0
                return linear * expected < -0.03
        missing = int(self.nav_context.get(
            "waypoint_slip_feedback_missing_count", 0
        )) + 1
        self.nav_context["waypoint_slip_feedback_missing_count"] = missing
        return missing >= WAYPOINT_SLIP_RECOVERY_MAX_FEEDBACK_GAP_FRAMES

    def _calibrate_slip_with_motion_checks(self, target_heading, target_waypoint):
        """包装分段校准：转向/回位必须有实际位移或有效轮速反馈。"""
        generator = self.calibrate_heading_at_waypoint(
            target_heading, target_waypoint, enable_position_correction=True
        )
        start_gps = self.nav_context.get("waypoint_slip_recovery_trigger_gps")
        while True:
            try:
                left_speed, right_speed = next(generator)
            except StopIteration as finished:
                if not bool(finished.value):
                    return False
                self._update_waypoint_slip_displacement(start_gps)
                moved = float(self.nav_context.get(
                    "waypoint_slip_recovery_max_displacement", 0.0
                ) or 0.0)
                motion_observed = bool(self.nav_context.get(
                    "waypoint_slip_recovery_motion_observed", False
                ))
                min_motion = float(getattr(
                    self,
                    "waypoint_slip_recovery_min_motion_m",
                    WAYPOINT_SLIP_RECOVERY_MIN_MOTION_M,
                ))
                if moved < min_motion and not motion_observed:
                    self._record_waypoint_slip_failure("waypoint_slip_no_motion")
                    self.get_logger().error(
                        f"[途中打滑] 校准结束但实际位移仅{moved:.2f}m且无有效轮速反馈，"
                        f"低于{min_motion:.2f}m，不判定成功"
                    )
                    yield (0.0, 0.0)
                    return False
                return True
            self._update_waypoint_slip_displacement(start_gps)
            if self._slip_recovery_feedback_mismatch(left_speed, right_speed):
                self._record_waypoint_slip_failure("waypoint_slip_no_motion")
                self.get_logger().error(
                    "[途中打滑] 回位轮速反馈缺失或与指令方向不一致，停止回位"
                )
                yield (0.0, 0.0)
                return False
            yield (left_speed, right_speed)

    def _create_calibration_generator(self, target_heading, target_waypoint):
        """按当前校准来源创建生成器，暂停恢复时保持专项运动校验。"""
        if (
            self.nav_context.get("calib_origin")
            == CalibOrigin.WAYPOINT_SLIP_RECOVERY
            or self.nav_context.get("waypoint_slip_recovery_active")
        ):
            return self._calibrate_slip_with_motion_checks(
                target_heading, target_waypoint
            )
        return self.calibrate_heading_at_waypoint(
            target_heading, target_waypoint,
            enable_position_correction=(
                self._use_calibration_position_correction(
                    self.nav_context.get("calib_origin")
                )
            ),
        )

    def _target_bearing_for_alignment(
        self, current_lat, current_lon, target_lat, target_lon,
        distance=None, segment_direction=None,
    ) -> float:
        """force_bearing 原地对准用的目标方位，近距离时避开短基线方位。

        距离小于 FORCE_BEARING_MIN_BASE_M 时，"当前位置→航点"的方位由横向
        偏移和 RTK 噪声主导（0.4m 基线上 0.1m 横向偏差就有 14°），会让车在
        目标附近来回原地转，直到 force_bearing_limit_cycle（2026-12-10
        14:35 现场：-125.2/-104.0/-78.1 连续三次）。此时改用当前航段方向；
        没有航段方向（例如刚切点已被清空）时退回目标航点的航向字段。
        """
        if distance is not None:
            try:
                near = float(distance) < FORCE_BEARING_MIN_BASE_M
            except (TypeError, ValueError):
                near = False
            if near and math.isfinite(float(distance)):
                direction = segment_direction
                if direction is None:
                    direction = self.stanley_path_direction
                if direction is not None and math.isfinite(float(direction)):
                    return float(direction)
                target = self.nav_context.get("target_waypoint")
                if target is not None:
                    heading = self.get_path_heading(target)
                    if heading is not None and math.isfinite(float(heading)):
                        return float(heading)
        return self.calculate_bearing(
            current_lat, current_lon, target_lat, target_lon
        )

    def _body_heading_for_drive_direction(
        self, path_heading: float, drive_direction: str
    ) -> float:
        """把路径方位换算为车体目标航向；倒车时车头朝路径反方向。"""
        if drive_direction == "BACKWARD":
            return self.normalize_angle(float(path_heading) + 180.0)
        return float(path_heading)

    def _start_slope_heading_recovery(
        self, lateral_offset, distance, current_lat, current_lon,
        target_lat, target_lon, drive_direction, reason,
    ):
        """横向滑移明显时，首轮航向恢复直接对准目标点方位。"""
        if (
            drive_direction != "FORWARD"
            or self.nav_context.get("waypoint_recovery_active")
            or self.nav_context.get("waypoint_recalib_count", 0) != 0
            or not self._should_recover_slip_by_target_bearing(
                lateral_offset, distance
            )
        ):
            return False

        if self.enable_geofence and (
            self.geofence_payload is None or not segment_allowed_with_clearance(
                self.latlon_to_utm(current_lat, current_lon),
                self.latlon_to_utm(target_lat, target_lon),
                self.geofence_payload,
                self.geofence_recovery_clearance_m,
            )
        ):
            self.nav_context["waypoint_recovery_pending"] = True
            self._pause_geofence_recovery_path_blocked(
                "slope_recovery_outside_allowed_region"
            )
            return "blocked"

        # 坡度恢复必须对准目标点才能收敛横向滑移，不做短基线替换。
        fixed_bearing = self.calculate_bearing(
            current_lat, current_lon, target_lat, target_lon
        )
        self.nav_context["waypoint_recalib_count"] = 1
        self.nav_context["force_bearing_mode"] = True
        self.nav_context["slope_recovery_active"] = True
        self.nav_context["force_bearing_min_distance"] = distance
        self.nav_context["force_bearing_progress_distance"] = distance
        self.nav_context["force_bearing_recalib_count"] = 0
        self.nav_context["force_bearing_align_last_time"] = None
        self.nav_context["force_bearing_align_last_distance"] = None
        self.nav_context["distance_increase_count"] = 0
        self.nav_context["force_bearing_target"] = fixed_bearing
        self.start_heading_recalibration(
            fixed_bearing,
            self.normalize_angle(fixed_bearing - self.imu_yaw),
            reason,
        )
        self.nav_context["nav_state"] = NavState.WAYPOINT_CALIB
        return "started"

    def _post_calib_recovery_heartbeat_text(self) -> str:
        """校准后起步保护/回线状态，仅在起步保护期间附加到导航心跳。"""
        context = getattr(self, "nav_context", {}) or {}
        if not context.get("post_calib_bearing_hold_active"):
            return ""
        lateral_error = context.get("post_calib_lateral_recovery_lateral_error")
        lat_text = (
            f"{lateral_error:+.3f}m"
            if isinstance(lateral_error, (int, float)) and math.isfinite(lateral_error)
            else "na"
        )
        target = context.get("post_calib_bearing_hold_target")
        target_text = f"{target:+.1f}°" if isinstance(target, (int, float)) else "na"
        left = float(getattr(self, "_last_motor_left", 0.0) or 0.0)
        right = float(getattr(self, "_last_motor_right", 0.0) or 0.0)
        linear, angular = getattr(
            self, "_boundary_drive_velocity", (0.0, 0.0)
        )
        return (
            f" post_calib=hold"
            f" recover={int(bool(context.get('post_calib_lateral_recovery_active')))}"
            f" recover_lat={lat_text}"
            f" recover_moved="
            f"{float(context.get('post_calib_lateral_recovery_moved_m') or 0.0):.3f}m"
            f" recover_odom="
            f"{float(context.get('post_calib_lateral_recovery_odom_m') or 0.0):.3f}m"
            f" recover_corr="
            f"{float(context.get('post_calib_lateral_recovery_correction_deg') or 0.0):+.1f}°"
            f" recover_cmd=({left:+.1f},{right:+.1f})"
            f" recover_fb=v{linear:+.3f}/w{angular:+.3f}"
            f" recover_phase={context.get('post_calib_recovery_phase', 'IDLE')}"
            f" recover_retry={int(context.get('post_calib_recovery_retry_count', 0) or 0)}"
            f" recover_terminal={int(bool(context.get('post_calib_recovery_terminal', False)))}"
            f" hold_target={target_text}"
        )

    def _log_post_calib_recovery_truncated(self, distance: float, now: float) -> None:
        """起步保护强制结束时若回线仍在进行，补一条回线结束日志。"""
        if not self.nav_context.get("post_calib_lateral_recovery_active"):
            return
        lateral_error = self.nav_context.get("post_calib_lateral_recovery_lateral_error")
        lat_text = (
            f"{lateral_error:+.3f}m"
            if isinstance(lateral_error, (int, float)) and math.isfinite(lateral_error)
            else "未知"
        )
        start_time = self.nav_context.get("post_calib_lateral_recovery_start_time")
        start_distance = self.nav_context.get("post_calib_lateral_recovery_start_distance")
        travelled = (start_distance - distance) if start_distance is not None else 0.0
        self.get_logger().info(
            f"[Stanley] 校准后横向回线结束（近点减速/起步保护结束）：lat_err={lat_text}，"
            f"回线{travelled:.2f}m，耗时{now - (start_time or now):.1f}s"
        )

    def _clear_post_calib_lateral_recovery(self):
        self.nav_context["post_calib_lateral_recovery_active"] = False
        self.nav_context["post_calib_lateral_recovery_tier"] = None
        self.nav_context["post_calib_lateral_recovery_start_time"] = None
        self.nav_context["post_calib_lateral_recovery_start_distance"] = None
        self.nav_context["post_calib_lateral_recovery_initial_error"] = None
        self.nav_context["post_calib_lateral_recovery_samples"] = 0
        self.nav_context["post_calib_lateral_recovery_sample_seq"] = None
        self.nav_context["post_calib_recovery_trigger_sample_seq"] = None
        self.nav_context["post_calib_recovery_trigger_samples"] = 0
        post_plan = self.nav_context.get("geofence_post_calib_plan_state")
        if post_plan is not None:
            future = post_plan.get("future")
            if future is not None:
                future.cancel()
        self.nav_context["post_calib_lateral_recovery_correction_deg"] = 0.0
        self.nav_context["post_calib_lateral_recovery_limited_active"] = False
        self.nav_context["post_calib_lateral_recovery_stall_since"] = None
        self.nav_context["post_calib_lateral_recovery_moved_m"] = 0.0
        self.nav_context["post_calib_lateral_recovery_odom_m"] = 0.0
        self.nav_context["post_calib_lateral_recovery_odom_time"] = None
        self.nav_context["post_calib_lateral_recovery_motion_start_time"] = None
        self.nav_context["geofence_post_calib_plan_state"] = None
        self.nav_context["geofence_post_calib_plan_failure_key"] = None
        self.nav_context["geofence_post_calib_plan_result"] = None
        self.nav_context["post_calib_lateral_recovery_max_heading_deg"] = (
            POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG
        )

    def _clear_post_calib_bearing_hold(self):
        self.nav_context["post_calib_bearing_hold_active"] = False
        self.nav_context["post_calib_bearing_hold_waypoint"] = None
        self.nav_context["post_calib_bearing_hold_start_time"] = None
        self.nav_context["post_calib_bearing_hold_start_distance"] = None
        self.nav_context["post_calib_bearing_hold_target"] = None
        self.nav_context["post_calib_lateral_recovery_lateral_error"] = None
        self._clear_post_calib_lateral_recovery()

    def _clear_post_calib_bearing_startup_state(self):
        """Clear only startup protection, preserving an independent recovery."""
        self.nav_context["post_calib_bearing_hold_pending"] = False
        self.nav_context["post_calib_bearing_hold_active"] = False
        self.nav_context["post_calib_bearing_hold_waypoint"] = None
        self.nav_context["post_calib_bearing_hold_start_time"] = None
        self.nav_context["post_calib_bearing_hold_start_distance"] = None
        self.nav_context["post_calib_bearing_hold_target"] = None

    def _activate_post_calib_bearing_hold(self):
        self.nav_context["post_calib_bearing_hold_pending"] = False
        if not self.enable_post_calib_bearing_hold:
            self._clear_post_calib_bearing_startup_state()
            return
        if (
            self.nav_context.get("post_calib_bearing_hold_active")
            and self.nav_context.get("post_calib_bearing_hold_waypoint")
            == self.current_waypoint_idx
        ):
            # 同一航点的重复激活不再清空正在执行的横向回线，避免
            # “激活-清空-重新触发”造成日志刷屏和一小段一停。
            return
        self.nav_context["post_calib_bearing_hold_active"] = True
        self.nav_context["post_calib_bearing_hold_waypoint"] = (
            self.current_waypoint_idx
        )
        self.nav_context["post_calib_recovery_blocked_straight_active"] = False
        self.nav_context["post_calib_recovery_blocked_straight_waypoint"] = None
        self.nav_context["post_calib_bearing_hold_start_time"] = None
        self.nav_context["post_calib_bearing_hold_start_distance"] = None
        self.nav_context["post_calib_bearing_hold_target"] = None
        self.nav_context["post_calib_lateral_recovery_limited_active"] = False
        self.nav_context["post_calib_lateral_recovery_lateral_error"] = None
        self.nav_context["post_calib_lateral_recovery_failed"] = False
        self._clear_post_calib_lateral_recovery()
        self.get_logger().info(
            "[Stanley] 航点校准后启用 bearing-only 起步保护"
        )

    def _post_calib_recovery_handoff_allowed(
        self, lateral_error, initial_error, near_point=False
    ) -> bool:
        """回线未精确收敛时允许交给 Stanley 的两条通道。

        1) 已进入放行门限（|err| ≤ POST_CALIB_RELEASE_LATERAL_M）且优于初始误差；
        2) 或改善量 ≥ POST_CALIB_HANDOFF_MIN_IMPROVE_M 且 |err| 不超过
           POST_CALIB_HANDOFF_MAX_LATERAL_M。

        通道 2 是为现场 6~9s 预算内够不到 0.50m 的大滑移准备的：原来只认
        放行门限，导致从 0.60m 起步的回线即使改善到 0.55m 也要判失败，
        再叠加重试耗尽就转成 HOLD + 128（2026-12-09 15:39 现场）。
        """
        if lateral_error is None or not math.isfinite(lateral_error):
            return False
        error = abs(float(lateral_error))
        # 进入放行门限本身已经证明 Stanley 可安全接管。不要再要求相对
        # 初始误差继续改善，否则 0.35~0.50m 的可恢复回线会被锁存失败。
        if near_point and error <= POST_CALIB_HANDOFF_MAX_LATERAL_M:
            # 近点剩余距离不足以完成一整段回线。沿用 0.60m 交接上限，
            # 避免用 0.55m 的独立失败门限把可由 Stanley 收敛的残差锁存。
            return True
        if (
            error <= POST_CALIB_RELEASE_LATERAL_M
            and (
                initial_error is None
                or not math.isfinite(initial_error)
                or abs(float(initial_error)) >= POST_CALIB_RELEASE_LATERAL_M
            )
        ):
            return True
        if initial_error is None or not math.isfinite(initial_error):
            return error <= POST_CALIB_RELEASE_LATERAL_M
        gain = abs(float(initial_error)) - error
        if gain <= 0.0:
            return False
        return (
            error <= POST_CALIB_HANDOFF_MAX_LATERAL_M
            and gain >= POST_CALIB_HANDOFF_MIN_IMPROVE_M
        )

    def _handoff_post_calib_recovery(
        self, lateral_error, travelled, elapsed, reason
    ) -> bool:
        """超时/走满距离但横向误差已可放行：结束回线交给 Stanley。"""
        was_retry = int(self.nav_context.get(
            "post_calib_recovery_retry_count", 0
        ) or 0) >= 1
        self._clear_post_calib_bearing_hold()
        self.nav_context["post_calib_recovery_phase"] = (
            POST_CALIB_RECOVERY_PHASE_SUCCESS
        )
        self.nav_context["post_calib_recovery_retry_count"] = 0
        self.nav_context["post_calib_recovery_terminal"] = False
        self.nav_context["post_calib_recovery_retry_due"] = 0.0
        self.nav_context["post_calib_brush_hold_off"] = True
        self.nav_context["post_calib_brush_resume_pending"] = True
        self.nav_context["post_calib_brush_resume_position"] = (
            tuple(self.current_gps) if self.current_gps else None
        )
        if was_retry:
            self.get_logger().info("[校准后回线] 第1次重试交接成功")
        # 交接放行时的残差可能仍在触发阈值之上（release 0.50 > trigger 0.30），
        # 记下航点与误差，供 _post_calib_retrigger_allowed 加滞回，避免同一段
        # 里"交接→立刻再触发→再交接"的启停循环（2026-12-10 现场）。
        if lateral_error is not None and math.isfinite(lateral_error):
            self.nav_context["post_calib_handoff_waypoint_idx"] = int(
                getattr(self, "current_waypoint_idx", -1)
            )
            self.nav_context["post_calib_handoff_lateral_abs"] = abs(
                float(lateral_error)
            )
        self.get_logger().info(
            f"[校准后回线] {reason}，横向误差已进入放行门限，"
            f"交给 Stanley：lat_err={lateral_error:+.3f}m，"
            f"回线{travelled:.2f}m，耗时{elapsed:.1f}s"
        )
        return False

    def _post_calib_retrigger_allowed(self, lateral_error) -> bool:
        """交接放行后同一航段内，横向误差未明显恶化时不再重复触发回线。

        交接门限 (POST_CALIB_RELEASE_LATERAL_M) 高于按区域配置的触发阈值时，
        放行后的残差仍落在触发带内，会形成"回线→交接→立刻回线"的自激。
        这里要求误差必须比交接时再恶化 POST_CALIB_RECOVERY_RETRIGGER_MARGIN_M
        以上，或者换了航点，才允许重新启动回线。
        """
        if lateral_error is None or not math.isfinite(lateral_error):
            return True
        handoff_idx = self.nav_context.get("post_calib_handoff_waypoint_idx")
        handoff_abs = self.nav_context.get("post_calib_handoff_lateral_abs")
        if handoff_idx is None or handoff_abs is None:
            return True
        if handoff_idx != int(getattr(self, "current_waypoint_idx", -1)):
            return True
        return abs(float(lateral_error)) > (
            float(handoff_abs) + POST_CALIB_RECOVERY_RETRIGGER_MARGIN_M
        )

    def _post_calib_trigger_confirmed(self, lateral_error, trigger_threshold) -> bool:
        """确认同一航点的横向偏差连续超过触发值。"""
        context = self.nav_context
        # 兼容只构造旧导航上下文的离线桩，真实节点始终在上下文中初始化这些字段。
        if "post_calib_recovery_trigger_samples" not in context:
            return True
        waypoint_idx = int(getattr(self, "current_waypoint_idx", -1))
        if (
            lateral_error is None
            or not math.isfinite(lateral_error)
            or abs(float(lateral_error)) <= trigger_threshold
        ):
            context["post_calib_recovery_trigger_waypoint_idx"] = waypoint_idx
            context["post_calib_recovery_trigger_sample_seq"] = None
            context["post_calib_recovery_trigger_samples"] = 0
            return False

        if context.get("post_calib_recovery_trigger_waypoint_idx") != waypoint_idx:
            context["post_calib_recovery_trigger_waypoint_idx"] = waypoint_idx
            context["post_calib_recovery_trigger_sample_seq"] = None
            context["post_calib_recovery_trigger_samples"] = 0

        sequence = getattr(self, "gps_update_sequence", None)
        if sequence is None:
            return False
        if sequence == context.get("post_calib_recovery_trigger_sample_seq"):
            return (
                int(context.get("post_calib_recovery_trigger_samples", 0) or 0)
                >= POST_CALIB_RECOVERY_TRIGGER_CONFIRM_SAMPLES
            )

        context["post_calib_recovery_trigger_sample_seq"] = sequence
        context["post_calib_recovery_trigger_samples"] = int(
            context.get("post_calib_recovery_trigger_samples", 0) or 0
        ) + 1
        return (
            context["post_calib_recovery_trigger_samples"]
            >= POST_CALIB_RECOVERY_TRIGGER_CONFIRM_SAMPLES
        )

    def _classify_post_calib_lateral_recovery(self, lateral_error):
        """根据横向误差选择 Stanley、受控回线或安全暂停。"""
        try:
            error = abs(float(lateral_error))
        except (TypeError, ValueError):
            return "PAUSE"
        if not math.isfinite(error):
            return "PAUSE"
        if error <= POST_CALIB_SMALL_SLIP_MAX_M:
            return "STANLEY"
        if error <= POST_CALIB_LARGE_SLIP_MIN_M:
            return "RECOVERY"
        return "LARGE_RECOVERY"

    def _start_post_calib_large_slip_calibration(self, target_waypoint) -> bool:
        """Stop and run one segmented calibration before large-slip recovery."""
        context = self.nav_context
        if context.get("post_calib_large_slip_recalibration_done"):
            return False
        if target_waypoint is None:
            return self._pause_post_calib_invalid_lateral_error()
        target_heading = self._get_waypoint_calibration_heading(target_waypoint)
        if target_heading is None or not math.isfinite(float(target_heading)):
            return self._pause_post_calib_invalid_lateral_error()
        self._clear_post_calib_bearing_hold()
        context["post_calib_large_slip_recalibration_done"] = True
        context["post_calib_large_slip_recalibration_waypoint"] = (
            self.current_waypoint_idx
        )
        context["is_angle_recalib"] = True
        context["calib_origin"] = CalibOrigin.WAYPOINT_FINAL
        context["calibration_active"] = True
        context["calib_target_heading"] = float(target_heading)
        context["calib_generator"] = self._create_calibration_generator(
            float(target_heading), target_waypoint
        )
        context["nav_state"] = NavState.WAYPOINT_CALIB
        self.publish_stop_speed()
        self.publish_nav_state(NavState.WAYPOINT_CALIB)
        self.get_logger().warn(
            f"[校准后回线] 横向偏差超过{POST_CALIB_LARGE_SLIP_MIN_M:.2f}m，"
            "先停车执行一次分段航向校准和位置回正，再重新评估回线"
        )
        return True

    def _pause_post_calib_invalid_lateral_error(self) -> bool:
        """Stop before recovery or Stanley when lateral geometry is invalid."""
        self._clear_post_calib_bearing_hold()
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pause_reason"] = "post_calib_invalid_lateral_error"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(
            "[校准后回线] 横向误差无效，禁止回线和Stanley输出，停车暂停"
        )
        return False

    def _update_post_calib_bearing_hold(self, current_lat, current_lon,
                                        target_lat, target_lon, distance,
                                        bridge_direction, _allow_disabled=False):
        """校准后短期按目标方位行驶，必要时优先回到下一条清扫线。"""
        if not self.enable_post_calib_bearing_hold and not _allow_disabled:
            self._clear_post_calib_bearing_startup_state()
            return self._update_post_calib_lateral_recovery(
                current_lat, current_lon, target_lat, target_lon, distance,
                bridge_direction,
            )
        if (
            not self.nav_context.get("post_calib_bearing_hold_active")
            and not (
                _allow_disabled
                and self.nav_context.get("post_calib_lateral_recovery_active")
            )
        ):
            return False
        if (self.nav_context.get("force_bearing_mode")
                or self.nav_context.get("waypoint_recovery_active")):
            self._clear_post_calib_bearing_hold()
            return False
        # 桥架接入及倒车航段不做回线补偿，后面的触发分支也必须遵守该限制。
        recovery_allowed = not (
            bridge_direction != "FORWARD"
            or self._is_bridge_entry_waypoint()
            or self._is_bridge_approach_waypoint()
        )
        if not recovery_allowed:
            self._clear_post_calib_lateral_recovery()
        now = time.monotonic()
        elapsed = 0.0
        start_time = self.nav_context.get("post_calib_bearing_hold_start_time")
        if start_time is None:
            start_time = now
            self.nav_context["post_calib_bearing_hold_start_time"] = now
        start_distance = self.nav_context.get(
            "post_calib_bearing_hold_start_distance"
        )
        if start_distance is None:
            start_distance = distance
            self.nav_context["post_calib_bearing_hold_start_distance"] = distance
        travelled = start_distance - distance
        hold_limit_reached = (
            now - start_time >= POST_CALIB_BEARING_HOLD_TIMEOUT
            or travelled >= POST_CALIB_BEARING_HOLD_DISTANCE
        )
        recovery_active = bool(
            self.nav_context.get("post_calib_lateral_recovery_active")
        )
        # 回线进行中时起步保护的时间/距离上限不截断回线，由回线自身的
        # 收敛/距离/超时条件决定何时结束；近点减速范围仍需单独检查是否收敛。
        recovery_extends_hold = hold_limit_reached and recovery_active
        path_start = self.stanley_path_start
        path_end = (target_lon, target_lat)
        lateral_error = None
        if path_start is not None:
            lateral_error = self.calculate_lateral_error(
                (current_lon, current_lat), path_start, path_end
            )
        recovery_tier = self._classify_post_calib_lateral_recovery(
            lateral_error
        )
        if recovery_tier == "PAUSE":
            return self._pause_post_calib_invalid_lateral_error()
        recovery_start_time = self.nav_context.get(
            "post_calib_lateral_recovery_start_time"
        )
        recovery_start_distance = self.nav_context.get(
            "post_calib_lateral_recovery_start_distance"
        )
        recovery_travelled = (
            (recovery_start_distance - distance)
            if recovery_start_distance is not None else 0.0
        )
        self.nav_context["post_calib_lateral_recovery_moved_m"] = recovery_travelled
        if recovery_active:
            self.nav_context["post_calib_recovery_last_position"] = (
                current_lon, current_lat
            )
            self._accumulate_post_calib_recovery_odom(now)
        if (
            recovery_active
            and max(
                abs(float(getattr(self, "_last_motor_left", 0.0) or 0.0)),
                abs(float(getattr(self, "_last_motor_right", 0.0) or 0.0)),
            ) >= POST_CALIB_LATERAL_RECOVERY_COMMAND_MIN_RPM
            and not self._post_calib_feedback_fresh(now)
        ):
            self._pause_post_calib_feedback_wait(now)
            return False
        if (
            recovery_active
            and self._post_calib_recovery_motion_stalled(now, recovery_travelled)
        ):
            self._fail_post_calib_lateral_recovery(
                lateral_error,
                recovery_travelled,
                now - (recovery_start_time or now),
                "回线指令非零但轮速反馈无有效运动",
                no_motion=True,
            )
            return False
        converged = False
        if recovery_active:
            if self._position_sample_trusted:
                sequence = getattr(self, "gps_update_sequence", None)
                if (
                    sequence is not None
                    and sequence != self.nav_context.get(
                        "post_calib_lateral_recovery_sample_seq"
                    )
                ):
                    self.nav_context["post_calib_lateral_recovery_sample_seq"] = sequence
                    self.nav_context["post_calib_lateral_recovery_samples"] = (
                        int(self.nav_context.get(
                            "post_calib_lateral_recovery_samples", 0
                        ) or 0) + 1
                    )
            converged = (
                lateral_error is not None
                and math.isfinite(lateral_error)
                and abs(lateral_error) <= POST_CALIB_LATERAL_RECOVERY_EXIT_M
                and int(self.nav_context.get(
                    "post_calib_lateral_recovery_samples", 0
                ) or 0) >= POST_CALIB_LATERAL_RECOVERY_MIN_SAMPLES
            )
        initial_error = self.nav_context.get(
            "post_calib_lateral_recovery_initial_error"
        )
        if distance <= LOW_DISTANCE or (hold_limit_reached and not recovery_extends_hold):
            if recovery_active and not converged:
                if (
                    lateral_error is not None
                    and math.isfinite(lateral_error)
                    and self._post_calib_recovery_handoff_allowed(
                        lateral_error, initial_error, near_point=True
                    )
                ):
                    return self._handoff_post_calib_recovery(
                        lateral_error,
                        recovery_travelled,
                        now - (recovery_start_time or now),
                        "近点结束起步保护时横向误差在0.60m交接门限内",
                    )
                self._fail_post_calib_lateral_recovery(
                    lateral_error,
                    recovery_travelled,
                    now - (recovery_start_time or now),
                    "近点结束起步保护时横向误差超过0.60m交接门限",
                )
                return False
            self._log_post_calib_recovery_truncated(distance, now)
            if recovery_active:
                # 近点交接必须二选一：要么判失败，要么彻底结束回线交给
                # Stanley；不能只结束 bearing-only 而保留半激活回线。
                self._clear_post_calib_lateral_recovery()
                self.get_logger().info(
                    "[Stanley] 近点回线交接：横向偏差在容差内，"
                    "结束回线并交给 Stanley"
                )
            self.get_logger().info(
                f"[Stanley] 航点校准后 bearing-only 起步保护结束，"
                f"已行驶{travelled:.2f}m，耗时{now - start_time:.1f}s"
            )
            self._clear_post_calib_bearing_hold()
            return False
        if recovery_active:
            motion_start_time = self.nav_context.get(
                "post_calib_lateral_recovery_motion_start_time"
            )
            if motion_start_time is None:
                planning_elapsed = now - (recovery_start_time or now)
                if planning_elapsed >= POST_CALIB_LATERAL_RECOVERY_PLAN_TIMEOUT:
                    self._fail_post_calib_lateral_recovery(
                        lateral_error,
                        recovery_travelled,
                        planning_elapsed,
                        f"回线规划{planning_elapsed:.1f}s未返回",
                    )
                    return False
                elapsed = 0.0
            else:
                elapsed = now - motion_start_time
            if converged:
                was_retry = int(self.nav_context.get(
                    "post_calib_recovery_retry_count", 0
                ) or 0) >= 1
                self._clear_post_calib_lateral_recovery()
                # 精确收敛后解除交接滞回，后续真实漂移仍可正常触发回线。
                self.nav_context["post_calib_handoff_waypoint_idx"] = None
                self.nav_context["post_calib_handoff_lateral_abs"] = None
                self.nav_context["post_calib_recovery_phase"] = (
                    POST_CALIB_RECOVERY_PHASE_SUCCESS
                )
                self.nav_context["post_calib_recovery_retry_count"] = 0
                self.nav_context["post_calib_recovery_terminal"] = False
                self.nav_context["post_calib_recovery_retry_due"] = 0.0
                # 回线收敛后仍保持滚刷关闭，等 WAYPOINT_MOVE 产生实际前进位移后恢复。
                self.nav_context["post_calib_brush_hold_off"] = True
                self.nav_context["post_calib_brush_resume_pending"] = True
                self.nav_context["post_calib_brush_resume_position"] = (
                    current_lon, current_lat
                )
                if was_retry:
                    self.get_logger().info(
                        "[校准后回线] 第1次重试成功"
                    )
                self.get_logger().info(
                    "[校准后回线] 横向误差收敛，恢复WAYPOINT_MOVE"
                )
                self.get_logger().info(
                    f"[Stanley] 校准后横向回线完成：lat_err={lateral_error:+.3f}m，"
                    f"回线{recovery_travelled:.2f}m，耗时{elapsed:.1f}s，"
                    f"连续{POST_CALIB_LATERAL_RECOVERY_MIN_SAMPLES}个可信定位样本确认"
                )
                if recovery_extends_hold:
                    # 起步保护已超限，仅为回线延长；回线结束即一并结束保护。
                    self.get_logger().info(
                        f"[Stanley] 航点校准后 bearing-only 起步保护结束（回线延长后），"
                        f"已行驶{travelled:.2f}m，耗时{now - start_time:.1f}s"
                    )
                    self._clear_post_calib_bearing_hold()
                    return False
            elif lateral_error is None or not math.isfinite(lateral_error):
                self._fail_post_calib_lateral_recovery(
                    None, recovery_travelled, elapsed, "回线期间横向误差不可用"
                )
                return False
            elif (
                initial_error is not None
                and abs(lateral_error) > abs(initial_error) + POST_CALIB_LATERAL_RECOVERY_WORSEN_M
            ):
                self._fail_post_calib_lateral_recovery(
                    lateral_error, recovery_travelled, elapsed, "回线期间横向误差持续恶化"
                )
                return False
            elif elapsed >= POST_CALIB_LATERAL_RECOVERY_TIMEOUT:
                if self._post_calib_recovery_handoff_allowed(
                    lateral_error, initial_error
                ):
                    return self._handoff_post_calib_recovery(
                        lateral_error, recovery_travelled, elapsed,
                        f"回线超时{elapsed:.1f}s未精确收敛",
                    )
                self._fail_post_calib_lateral_recovery(
                    lateral_error,
                    recovery_travelled,
                    elapsed,
                    f"回线超时{elapsed:.1f}s未收敛",
                )
                return False
            elif recovery_travelled >= POST_CALIB_LATERAL_RECOVERY_DISTANCE:
                if self._post_calib_recovery_handoff_allowed(
                    lateral_error, initial_error
                ):
                    return self._handoff_post_calib_recovery(
                        lateral_error, recovery_travelled, elapsed,
                        f"回线{recovery_travelled:.2f}m后未精确收敛",
                    )
                self._fail_post_calib_lateral_recovery(
                    lateral_error,
                    recovery_travelled,
                    elapsed,
                    f"回线{recovery_travelled:.2f}m后仍未收敛",
                )
                return False
        # 分层边界给出可进入受控回线的区间，区域/参数阈值在此之上继续
        # 抬高门槛：窄廊和坡面把 0.35~0.5m 的校准残差留给 Stanley 收敛。
        trigger_threshold = self._post_calib_lateral_recovery_effective_trigger()
        if (
            recovery_tier == "LARGE_RECOVERY"
            and (
                not self.nav_context.get(
                    "post_calib_large_slip_recalibration_done", False
                )
                or self.nav_context.get(
                    "post_calib_large_slip_recalibration_waypoint"
                ) != self.current_waypoint_idx
            )
        ):
            return self._start_post_calib_large_slip_calibration(
                self.nav_context.get("target_waypoint")
            )
        suppressed = bool(self.nav_context.get(
            "post_calib_recovery_blocked_straight_active", False
        ))
        trigger_confirmed = self._post_calib_trigger_confirmed(
            lateral_error, trigger_threshold
        )
        if suppressed:
            blocked_idx = self.nav_context.get(
                "post_calib_recovery_blocked_straight_waypoint"
            )
            if (
                blocked_idx != self.current_waypoint_idx
                or (
                    lateral_error is not None
                    and math.isfinite(lateral_error)
                    and abs(lateral_error) <= POST_CALIB_RELEASE_LATERAL_M
                )
            ):
                # 已换航点或横向误差回到放行门限内，解除受限直行抑制。
                self.nav_context[
                    "post_calib_recovery_blocked_straight_active"
                ] = False
                self.nav_context[
                    "post_calib_recovery_blocked_straight_waypoint"
                ] = None
                suppressed = False
        elif (
            recovery_allowed
            and not suppressed
            and not recovery_active
            and lateral_error is not None
            and math.isfinite(lateral_error)
            and recovery_tier in {"RECOVERY", "LARGE_RECOVERY"}
            and abs(lateral_error) > trigger_threshold
            and trigger_confirmed
            and self._post_calib_retrigger_allowed(lateral_error)
        ):
            self.nav_context["post_calib_lateral_recovery_active"] = True
            self.nav_context["post_calib_lateral_recovery_start_time"] = now
            self.nav_context["post_calib_lateral_recovery_start_distance"] = distance
            self.nav_context["post_calib_lateral_recovery_initial_error"] = lateral_error
            self.nav_context["post_calib_lateral_recovery_tier"] = recovery_tier
            self.nav_context["post_calib_lateral_recovery_samples"] = 0
            self.nav_context["post_calib_lateral_recovery_sample_seq"] = getattr(
                self, "gps_update_sequence", None
            )
            self.nav_context["post_calib_lateral_recovery_stall_since"] = None
            self.nav_context["post_calib_lateral_recovery_odom_m"] = 0.0
            self.nav_context["post_calib_lateral_recovery_odom_time"] = None
            self.nav_context["post_calib_recovery_phase"] = (
                POST_CALIB_RECOVERY_PHASE_RUNNING
            )
            self.nav_context["post_calib_recovery_attempt_id"] = int(
                self.nav_context.get("post_calib_recovery_attempt_id", 0) or 0
            ) + 1
            self.nav_context["post_calib_recovery_start_position"] = (
                current_lon, current_lat
            )
            self.nav_context["post_calib_recovery_last_position"] = (
                current_lon, current_lat
            )
            # 异步围栏规划返回前不计入6s运动超时；无异步规划时立即开始计时。
            async_planner = bool(
                getattr(self, "enable_geofence", False)
                and getattr(
                    self, "enable_geofence_candidate_path_planning", True
                )
            )
            self.nav_context[
                "post_calib_lateral_recovery_motion_start_time"
            ] = None if async_planner else now
            # 回线收敛前保持滚刷关闭，避免 AUTO/HOLD 往返造成滚刷反复启停。
            self.brush_active = False
            self.nav_context["brush_active"] = False
            self.nav_context["post_calib_brush_hold_off"] = True
            self.get_logger().info(
                f"[Stanley] 校准后横向偏差{lateral_error:.2f}m，"
                f"超过触发阈值{trigger_threshold:.2f}m，"
                "反向补偿回清扫线"
            )
        bearing = self.calculate_bearing(
            current_lat, current_lon, target_lat, target_lon
        )
        if bridge_direction == "BACKWARD":
            bearing = self.normalize_angle(bearing + 180.0)
        self.nav_context["post_calib_lateral_recovery_correction_deg"] = 0.0
        if self.nav_context.get("post_calib_lateral_recovery_active"):
            if lateral_error is None or not math.isfinite(lateral_error):
                self._fail_post_calib_lateral_recovery(
                    None,
                    recovery_travelled,
                    elapsed,
                    "缺少横向误差，无法确认回线",
                )
                return False
            # 横向误差为正时车在路径右侧，向左（逆时针）补偿回线。
            correction_limit = float(self.nav_context.get(
                "post_calib_lateral_recovery_max_heading_deg",
                POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG,
            ))
            correction_deg = min(
                correction_limit,
                math.degrees(math.atan2(
                    abs(lateral_error),
                    (
                        POST_CALIB_LATERAL_RECOVERY_INITIAL_LOOKAHEAD_M
                        if recovery_travelled
                        < POST_CALIB_LATERAL_RECOVERY_INITIAL_DISTANCE_M
                        else POST_CALIB_LATERAL_RECOVERY_LOOKAHEAD_M
                    ),
                )),
            )
            signed_correction = -math.copysign(correction_deg, lateral_error)
            bearing = self.normalize_angle(bearing + signed_correction)
            self.nav_context[
                "post_calib_lateral_recovery_correction_deg"
            ] = signed_correction
        self.nav_context["post_calib_lateral_recovery_lateral_error"] = lateral_error
        self.nav_context["post_calib_bearing_hold_target"] = bearing
        return True

    def _update_post_calib_lateral_recovery(
        self, current_lat, current_lon, target_lat, target_lon, distance,
        bridge_direction,
    ):
        """Run layered lateral recovery independently of startup bearing hold."""
        if self.nav_context.get("post_calib_lateral_recovery_active"):
            return self._update_post_calib_bearing_hold(
                current_lat, current_lon, target_lat, target_lon, distance,
                bridge_direction, _allow_disabled=True,
            )
        if bridge_direction != "FORWARD" or self._is_bridge_entry_waypoint() \
                or self._is_bridge_approach_waypoint():
            return False
        path_start = self.stanley_path_start
        if path_start is None:
            return False
        lateral_error = self.calculate_lateral_error(
            (current_lon, current_lat), path_start, (target_lon, target_lat)
        )
        recovery_tier = self._classify_post_calib_lateral_recovery(lateral_error)
        if recovery_tier == "PAUSE":
            return self._pause_post_calib_invalid_lateral_error()
        if recovery_tier == "LARGE_RECOVERY" and (
            not self.nav_context.get("post_calib_large_slip_recalibration_done", False)
            or self.nav_context.get("post_calib_large_slip_recalibration_waypoint")
            != self.current_waypoint_idx
        ):
            return self._start_post_calib_large_slip_calibration(
                self.nav_context.get("target_waypoint")
            )
        trigger_threshold = self._post_calib_lateral_recovery_effective_trigger()
        if (
            recovery_tier == "STANLEY"
            or abs(lateral_error) <= trigger_threshold
            or not self._post_calib_trigger_confirmed(
                lateral_error, trigger_threshold
            )
            or not self._post_calib_retrigger_allowed(lateral_error)
        ):
            return False
        now = time.monotonic()
        self.nav_context["post_calib_lateral_recovery_active"] = True
        self.nav_context["post_calib_lateral_recovery_start_time"] = now
        self.nav_context["post_calib_lateral_recovery_start_distance"] = distance
        self.nav_context["post_calib_lateral_recovery_initial_error"] = lateral_error
        self.nav_context["post_calib_lateral_recovery_tier"] = recovery_tier
        self.nav_context["post_calib_lateral_recovery_samples"] = 0
        self.nav_context["post_calib_lateral_recovery_sample_seq"] = getattr(
            self, "gps_update_sequence", None
        )
        self.nav_context["post_calib_lateral_recovery_stall_since"] = None
        self.nav_context["post_calib_lateral_recovery_odom_m"] = 0.0
        self.nav_context["post_calib_lateral_recovery_odom_time"] = None
        self.nav_context["post_calib_recovery_phase"] = POST_CALIB_RECOVERY_PHASE_RUNNING
        self.nav_context["post_calib_recovery_attempt_id"] = int(
            self.nav_context.get("post_calib_recovery_attempt_id", 0) or 0
        ) + 1
        self.nav_context["post_calib_recovery_start_position"] = (
            current_lon, current_lat
        )
        self.nav_context["post_calib_recovery_last_position"] = (
            current_lon, current_lat
        )
        async_planner = bool(
            getattr(self, "enable_geofence", False)
            and getattr(self, "enable_geofence_candidate_path_planning", True)
        )
        self.nav_context["post_calib_lateral_recovery_motion_start_time"] = (
            None if async_planner else now
        )
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.nav_context["post_calib_brush_hold_off"] = True
        self.get_logger().info(
            f"[Stanley] 校准后横向偏差{lateral_error:.2f}m，"
            f"超过触发阈值{trigger_threshold:.2f}m，"
            "反向补偿回清扫线"
        )
        return self._update_post_calib_bearing_hold(
            current_lat, current_lon, target_lat, target_lon, distance,
            bridge_direction, _allow_disabled=True,
        )

    def _post_calib_feedback_fresh(self, now: float) -> bool:
        """按接收时间判断回线轮速反馈是否新鲜。

        header 采样戳取左右轮实际采样中较早的一路，正常行驶也可能比
        接收时刻旧 0.3~0.4s；静止或低速时电机还会停止刷新采样戳。因此
        新鲜度只看接收时间，与恢复门控 `_resume_feedback_still_moving()`
        口径一致。
        """
        received = getattr(self, "_boundary_drive_receive_monotonic", None)
        if received is None:
            return False
        age = now - received
        return 0.0 <= age <= POST_CALIB_LATERAL_RECOVERY_FEEDBACK_MAX_AGE_SEC

    def _pause_post_calib_feedback_wait(self, now: float) -> None:
        """反馈断流时停车等待重采样，不把可恢复故障计入回线失败。"""
        if self.nav_context.get("post_calib_recovery_phase") != "FEEDBACK_WAIT":
            self.nav_context["post_calib_recovery_feedback_wait_since"] = now
            self.nav_context["post_calib_recovery_feedback_wait_logged"] = False
            self.nav_context["post_calib_recovery_feedback_wait_expired_logged"] = False
        self.nav_context["post_calib_recovery_phase"] = "FEEDBACK_WAIT"
        self.nav_context["post_calib_recovery_feedback_wait_since"] = (
            self.nav_context.get("post_calib_recovery_feedback_wait_since") or now
        )
        self.nav_context["pause_reason"] = POST_CALIB_RECOVERY_FEEDBACK_WAIT_REASON
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_running = False
        self.multi_waypoint_generator = None
        self.publish_stop_speed()
        self.publish_nav_state(NavState.PAUSE)
        if not self.nav_context.get("post_calib_recovery_feedback_wait_logged", False):
            self.nav_context["post_calib_recovery_feedback_wait_logged"] = True
            self.get_logger().warn(
                "[校准后回线] 底盘运动反馈过期，已停车等待重新采样（最多10秒）"
            )

    def _service_post_calib_feedback_wait(self, now: float) -> bool:
        """等待底盘反馈恢复，恢复后继续当前回线且不消耗内部重试。"""
        if self.nav_context.get("post_calib_recovery_phase") != "FEEDBACK_WAIT":
            return False
        if self.nav_context.get("pause_reason") != POST_CALIB_RECOVERY_FEEDBACK_WAIT_REASON:
            return False
        self.nav_running = False
        self.multi_waypoint_generator = None
        self.publish_stop_speed()
        wait_since = float(
            self.nav_context.get("post_calib_recovery_feedback_wait_since", now)
            or now
        )
        if (
            self._post_calib_feedback_fresh(now)
            and not self._resume_feedback_still_moving(now)
        ):
            self.nav_context["post_calib_recovery_phase"] = POST_CALIB_RECOVERY_PHASE_RUNNING
            self.nav_context["post_calib_recovery_feedback_wait_since"] = None
            self.nav_context["post_calib_recovery_feedback_wait_logged"] = False
            self.nav_context["post_calib_recovery_feedback_wait_expired_logged"] = False
            self.nav_context["post_calib_lateral_recovery_motion_start_time"] = now
            self.nav_context["post_calib_lateral_recovery_stall_since"] = None
            self.nav_context["pause_reason"] = None
            self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
            self.nav_context["pre_pause_state"] = None
            # 反馈等待期间已清空生成器，保留 False 让主循环下一拍重建并
            # 立即发送新的运动指令，避免状态进入 WAYPOINT_MOVE 后无输出。
            self.nav_running = False
            self.publish_nav_state(NavState.WAYPOINT_MOVE)
            self.get_logger().info(
                "[校准后回线] 底盘运动反馈已恢复，继续当前回线"
            )
            return True
        if (
            now - wait_since >= POST_CALIB_LATERAL_RECOVERY_FEEDBACK_WAIT_SEC
            and not self.nav_context.get(
                "post_calib_recovery_feedback_wait_expired_logged", False
            )
        ):
            self.nav_context["post_calib_recovery_feedback_wait_expired_logged"] = True
            self.get_logger().error(
                "[校准后回线] 底盘运动反馈等待超过10秒，保持PAUSE等待恢复，"
                "不切HOLD、不消耗回线重试次数"
            )
        return True

    def _accumulate_post_calib_recovery_odom(self, now):
        """用新鲜轮速反馈累计实际运动距离，避免把定位跳变当成回线进度。"""
        if not self._post_calib_feedback_fresh(now):
            self.nav_context["post_calib_lateral_recovery_odom_time"] = None
            return
        linear = float(self._boundary_drive_velocity[0])
        last_time = self.nav_context.get("post_calib_lateral_recovery_odom_time")
        if not math.isfinite(linear):
            self.nav_context["post_calib_lateral_recovery_odom_time"] = None
            return
        if last_time is not None:
            delta = now - float(last_time)
            if 0.0 < delta <= 0.5:
                self.nav_context["post_calib_lateral_recovery_odom_m"] = (
                    float(self.nav_context.get(
                        "post_calib_lateral_recovery_odom_m", 0.0
                    ) or 0.0) + abs(linear) * delta
                )
        self.nav_context["post_calib_lateral_recovery_odom_time"] = now

    def _post_calib_recovery_motion_stalled(self, now, recovery_travelled):
        """回线指令非零但确实无运动时才判定不能继续。

        反馈停发或采样戳过期不再等同于“没有运动”：2026-12-11 现场回线
        `cmd=(-62.4,+57.9)rpm`、`v=+0.314m/s` 仍因“反馈过期0.42s”被判
        无运动，直接进入失败与内部重试。现在只有“接收新鲜、线速度接近零、
        回线里程增量也不足”并持续 `POST_CALIB_LATERAL_RECOVERY_STALL_SEC`
        才判停顿；反馈缺失交给回线超时与距离上限兜底。起步宽限期内
        `POST_CALIB_LATERAL_RECOVERY_START_GRACE_SEC` 一律不算停顿：
        2026-12-12 现场暂停恢复后 1.6s 就判“指令非零但无运动”，而底盘
        快照 `rpm=0/0` 说明此时还没有真正起步。
        """
        left = abs(float(getattr(self, "_last_motor_left", 0.0) or 0.0))
        right = abs(float(getattr(self, "_last_motor_right", 0.0) or 0.0))
        commanded = max(left, right) >= POST_CALIB_LATERAL_RECOVERY_COMMAND_MIN_RPM
        if not commanded:
            self.nav_context["post_calib_lateral_recovery_stall_since"] = None
            return False
        motion_start_time = self.nav_context.get(
            "post_calib_lateral_recovery_motion_start_time"
        )
        if (
            motion_start_time is None
            or now - float(motion_start_time)
            < POST_CALIB_LATERAL_RECOVERY_START_GRACE_SEC
        ):
            self.nav_context["post_calib_lateral_recovery_stall_since"] = None
            return False
        linear, _angular = getattr(
            self, "_boundary_drive_velocity", (float("nan"), float("nan"))
        )
        odom_moved = float(self.nav_context.get(
            "post_calib_lateral_recovery_odom_m", 0.0
        ) or 0.0)
        if (
            (math.isfinite(linear) and abs(linear) > BOUNDARY_STOP_LINEAR_MPS)
            or odom_moved >= POST_CALIB_LATERAL_RECOVERY_MIN_MOVEMENT_M
        ):
            self.nav_context["post_calib_lateral_recovery_stall_since"] = None
            return False
        if not self._post_calib_feedback_fresh(now):
            # 无反馈不能证明底盘停了，继续等到回线超时或距离上限。
            self.nav_context["post_calib_lateral_recovery_stall_since"] = None
            return False
        since = self.nav_context.get("post_calib_lateral_recovery_stall_since")
        if since is None:
            self.nav_context["post_calib_lateral_recovery_stall_since"] = now
            return False
        return now - since >= POST_CALIB_LATERAL_RECOVERY_STALL_SEC

    def _fail_post_calib_lateral_recovery(
        self, lateral_error, travelled, elapsed, detail, no_motion=False
    ):
        """首次失败保持AUTO/PAUSE等待内部重试；重试耗尽才切HOLD并锁存128。"""
        lat_text = (
            f"{lateral_error:+.3f}m"
            if isinstance(lateral_error, (int, float)) and math.isfinite(lateral_error)
            else "未知"
        )
        now = time.monotonic()
        self._clear_post_calib_bearing_hold()
        self.nav_context["post_calib_lateral_recovery_failed"] = True
        retry_count = int(self.nav_context.get(
            "post_calib_recovery_retry_count", 0
        ) or 0)
        self.nav_context["post_calib_recovery_last_failure"] = (
            "NO_MOTION" if no_motion else "FAILED"
        )
        self.nav_context["post_calib_recovery_retry_count"] = retry_count + 1
        terminal = retry_count >= 1
        if terminal:
            self.nav_context["post_calib_recovery_phase"] = (
                POST_CALIB_RECOVERY_PHASE_TERMINAL
            )
            self.nav_context["post_calib_recovery_terminal"] = True
            self.nav_context["post_calib_recovery_retry_due"] = 0.0
            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        else:
            # 首次失败不切HOLD：保持底盘AUTO_CLEANING，等停稳后内部重试一次。
            self.nav_context["post_calib_recovery_phase"] = (
                POST_CALIB_RECOVERY_PHASE_PAUSE_RETRY
            )
            self.nav_context["post_calib_recovery_terminal"] = False
            self.nav_context["post_calib_recovery_retry_due"] = (
                now + POST_CALIB_RECOVERY_INTERNAL_RETRY_DELAY_SEC
            )
            self.nav_context["post_calib_recovery_wait_logged"] = False
        pause_reason = POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON
        left = float(getattr(self, "_last_motor_left", 0.0) or 0.0)
        right = float(getattr(self, "_last_motor_right", 0.0) or 0.0)
        received = getattr(self, "_boundary_drive_receive_monotonic", None)
        age = (time.monotonic() - received) if received is not None else None
        linear, angular = getattr(
            self, "_boundary_drive_velocity", (0.0, 0.0)
        )
        feedback_text = f"v={linear:+.3f}m/s,w={angular:+.3f}rad/s"
        if age is None:
            feedback_text += "(无反馈)"
        elif age > POST_CALIB_LATERAL_RECOVERY_FEEDBACK_MAX_AGE_SEC:
            feedback_text += f"(反馈过期{age:.2f}s)"
        self.nav_context["calib_generator"] = None
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["pause_reason"] = pause_reason
        self.nav_context["manual_intervention_seen"] = False
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.nav_context["post_calib_brush_hold_off"] = True
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        if terminal:
            self.get_logger().error(
                f"[校准后回线] 重试耗尽，切换HOLD并锁存128（{detail}）："
                f"lat_err={lat_text}，回线{travelled:.2f}m，耗时{elapsed:.1f}s，"
                f"cmd=({left:+.1f},{right:+.1f})rpm，{feedback_text}，"
                f"未达到放行阈值{POST_CALIB_RELEASE_LATERAL_M:.2f}m，"
                f"暂停原因={pause_reason}，等待人工确认"
            )
        else:
            self.get_logger().error(
                f"[校准后回线] 失败，保持AUTO/PAUSE，准备第1次内部重试（{detail}）："
                f"lat_err={lat_text}，回线{travelled:.2f}m，耗时{elapsed:.1f}s，"
                f"cmd=({left:+.1f},{right:+.1f})rpm，{feedback_text}，"
                f"未达到放行阈值{POST_CALIB_RELEASE_LATERAL_M:.2f}m，"
                f"暂停原因={pause_reason}"
            )

    def _parse_post_calib_trigger_metadata(self, raw_metadata: str) -> dict:
        """解析按区域覆盖的校准后回线触发阈值。"""
        metadata = json.loads(raw_metadata)
        if not isinstance(metadata, dict):
            raise ValueError("元数据必须是对象")
        areas_config = metadata.get("areas", {})
        if not isinstance(areas_config, dict):
            raise ValueError("areas 必须是对象")
        parsed = {}
        for name, raw_value in areas_config.items():
            area_name = str(name).strip()
            if not area_name:
                raise ValueError("区域名不能为空")
            try:
                value = float(raw_value)
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"区域{area_name!r}的阈值不是数字"
                ) from exc
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"区域{area_name!r}的阈值无效")
            parsed[area_name] = value
        return parsed

    def _post_calib_lateral_recovery_trigger_for_current_area(self) -> float:
        """优先返回当前航段区域的覆盖阈值，否则使用运行时全局参数。"""
        overrides = getattr(
            self, "post_calib_lateral_recovery_trigger_areas", {}
        )
        if overrides:
            indices = (self.current_waypoint_idx, self.current_waypoint_idx - 1)
            areas = getattr(self, "waypoint_areas", []) or []
            for index in indices:
                if 0 <= index < len(areas):
                    area_name = areas[index]
                    if area_name in overrides:
                        return float(overrides[area_name])
            area_name = getattr(self, "current_cleaning_area", "")
            if area_name in overrides:
                return float(overrides[area_name])
        return float(getattr(
            self,
            "post_calib_lateral_recovery_trigger_m",
            POST_CALIB_LATERAL_RECOVERY_TRIGGER_M,
        ))

    def _post_calib_lateral_recovery_effective_trigger(self) -> float:
        """回线触发门限：区域/参数只能抬高门槛，不低于分层小滑移边界。

        现场在窄廊和坡面把区域阈值配成 0.5/0.6，用来让 0.35~0.5m 的校准
        残差交给 Stanley 自然收敛；低于 `POST_CALIB_SMALL_SLIP_MAX_M` 的
        取值无法进入受控回线分层，直接钳到分层边界即可。
        """
        try:
            configured = float(
                self._post_calib_lateral_recovery_trigger_for_current_area()
            )
        except (AttributeError, TypeError, ValueError):
            configured = POST_CALIB_LATERAL_RECOVERY_TRIGGER_M
        if not math.isfinite(configured) or configured < 0.0:
            configured = POST_CALIB_LATERAL_RECOVERY_TRIGGER_M
        return max(POST_CALIB_SMALL_SLIP_MAX_M, configured)

    def _post_calib_anchor_return_target(self):
        """前向回线被阻断时，返回可短距离回退的上一航点锚点。"""
        if not self.current_gps or not self.waypoints:
            return None
        index = self.current_waypoint_idx
        if index <= 0 or index > len(self.waypoints):
            return None
        if self.nav_context.get("post_calib_anchor_return_idx") == index:
            return None
        previous = self.waypoints[index - 1]
        distance = self._distance_between_lonlat(
            self.current_gps, (previous[0], previous[1])
        )
        if not math.isfinite(distance) or not (
            POST_CALIB_ANCHOR_RETURN_MIN_DISTANCE_M
            <= distance
            <= POST_CALIB_ANCHOR_RETURN_MAX_DISTANCE_M
        ):
            return None
        if self.enable_geofence and self.geofence_payload is not None:
            start = self.latlon_to_utm(
                self.current_gps[1], self.current_gps[0]
            )
            anchor = self.latlon_to_utm(previous[1], previous[0])
            if not point_allowed_by_payload(start, self.geofence_payload):
                return None
            # 起点可能余量不足，只要求整条直线解析覆盖到锚点。
            if not segment_allowed_by_payload(
                start, anchor, self.geofence_payload
            ):
                return None
            clearance = self._point_clearance_level(
                anchor, self.geofence_payload
            )
            if (
                clearance is None
                or clearance < self.geofence_recovery_clearance_m
            ):
                return None
        return (previous[0], previous[1], 0.0)

    def _start_post_calib_anchor_return(self, anchor_waypoint) -> None:
        """记录一次锚点回退尝试并停止滚刷，准备短距离归位。"""
        self.nav_context["post_calib_anchor_return_idx"] = (
            self.current_waypoint_idx
        )
        self.nav_context["post_calib_anchor_return_active"] = True
        self.nav_context["retreat_enabled"] = True
        self.nav_context["retreat_anchor"] = (
            float(anchor_waypoint[0]),
            float(anchor_waypoint[1]),
        )
        self._clear_post_calib_bearing_hold()
        self.nav_context["calib_generator"] = None
        self.nav_context["calibration_active"] = False
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.nav_context["post_calib_brush_hold_off"] = True
        self.get_logger().warn(
            f"[校准后回线] 前向回线被围栏阻断，先短距离回到航点"
            f"{self.current_waypoint_idx - 1}锚点"
            f"({anchor_waypoint[0]:.6f},{anchor_waypoint[1]:.6f})后重试"
        )

    def _run_post_calib_anchor_return(self, anchor_waypoint):
        """执行短距离回锚点，并逐帧确认不离开允许区域。"""
        generator = self._retreat_to_waypoint(
            anchor_waypoint,
            retreat_speed=POST_CALIB_ANCHOR_RETURN_SPEED_RPM,
            distance_threshold=POST_CALIB_ANCHOR_RETURN_ARRIVE_M,
            timeout=POST_CALIB_ANCHOR_RETURN_TIMEOUT_SEC,
        )
        deadline = time.monotonic() + POST_CALIB_ANCHOR_RETURN_TIMEOUT_SEC
        while True:
            if time.monotonic() >= deadline:
                generator.close()
                self.get_logger().error(
                    "[校准后回线] 返回锚点超时，停止"
                )
                return RetreatResult.P1_TIMEOUT
            try:
                left_speed, right_speed = next(generator)
            except StopIteration as stop:
                return stop.value
            if (
                self.enable_geofence
                and self.geofence_payload is not None
                and self.current_gps
            ):
                point = self.latlon_to_utm(
                    self.current_gps[1], self.current_gps[0]
                )
                if not point_allowed_by_payload(
                    point, self.geofence_payload
                ):
                    generator.close()
                    self.get_logger().error(
                        "[校准后回线] 返回锚点过程中离开允许区域，停止"
                    )
                    return RetreatResult.P1_NO_SAFE_CANDIDATE
            yield (left_speed, right_speed)

    def _finish_post_calib_anchor_return(self) -> None:
        """回到锚点后清除回线终态，按当前航点恢复滚刷和正常导航。"""
        self.nav_context["post_calib_anchor_return_active"] = False
        self.nav_context["post_calib_recovery_retry_count"] = 0
        self.nav_context["post_calib_recovery_retry_due"] = 0.0
        self.nav_context["post_calib_recovery_phase"] = (
            POST_CALIB_RECOVERY_PHASE_IDLE
        )
        self.nav_context["post_calib_recovery_terminal"] = False
        self.nav_context["post_calib_recovery_wait_logged"] = False
        self.nav_context["post_calib_lateral_recovery_failed"] = False
        # 回到锚点后仍保持停刷，等 WAYPOINT_MOVE 产生实际前进位移再恢复。
        self.nav_context["post_calib_brush_hold_off"] = True
        self.nav_context["post_calib_brush_resume_pending"] = True
        self.nav_context["post_calib_brush_resume_position"] = (
            tuple(self.current_gps) if self.current_gps else None
        )
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.nav_context["calibration_active"] = False
        self.nav_context["calib_origin"] = None
        self.nav_context["calib_target_heading"] = None
        self.nav_context["retreat_enabled"] = False
        self._clear_post_calib_bearing_hold()
        self.get_logger().info(
            "[校准后回线] 已回到锚点，重新开始当前航段"
        )

    def _service_post_calib_internal_retry(self, now: float) -> bool:
        """首次回线失败后保持AUTO，等底盘停稳后在内部重试一次。"""
        if self.nav_context.get("post_calib_recovery_phase") != (
            POST_CALIB_RECOVERY_PHASE_PAUSE_RETRY
        ):
            return False
        if self.nav_context.get("post_calib_recovery_terminal", False):
            return False
        if (self.nav_context.get("pause_reason")
                != POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON):
            return False
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.publish_stop_speed()
        due = float(self.nav_context.get("post_calib_recovery_retry_due", 0.0) or 0.0)
        if now < due or self._resume_feedback_still_moving(now):
            if not self.nav_context.get("post_calib_recovery_wait_logged", False):
                self.nav_context["post_calib_recovery_wait_logged"] = True
                self.get_logger().info(
                    "[校准后回线] 等待底盘明确仍在运动的反馈结束后重新规划"
                )
            return True
        self._start_post_calib_internal_retry()
        return True

    def _start_post_calib_internal_retry(self) -> None:
        """清除旧回线缓存，回到当前航点重新规划一次回线。"""
        if self._prepare_waypoint_move_resume() is None:
            self.get_logger().error(
                "[校准后回线] 内部重试失败：当前航点索引无效"
            )
            return
        self.nav_context["post_calib_recovery_phase"] = (
            POST_CALIB_RECOVERY_PHASE_RETRYING
        )
        self.nav_context["post_calib_recovery_retry_due"] = 0.0
        self.nav_context["post_calib_recovery_wait_logged"] = False
        self.nav_context["post_calib_recovery_start_position"] = None
        self.nav_context["post_calib_recovery_last_position"] = None
        self.nav_context["post_calib_lateral_recovery_failed"] = False
        self.nav_context["post_calib_bearing_hold_pending"] = True
        # 重试期间滚刷继续关闭，横向误差收敛且车辆实际前进后才恢复。
        self.nav_context["post_calib_brush_hold_off"] = True
        self.brush_active = False
        self.nav_context["brush_active"] = False
        self.clear_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.publish_nav_state(NavState.WAYPOINT_MOVE)
        self.get_logger().info(
            "[校准后回线] 第1次内部重试启动：已清除旧回线缓存，重新计算横向误差"
        )

    def _distance_between_lonlat(self, first, second) -> float:
        lon1, lat1 = first
        lon2, lat2 = second
        east = (lon2 - lon1) * 111320.0 * math.cos(
            math.radians((lat1 + lat2) * 0.5)
        )
        north = (lat2 - lat1) * 111320.0
        return math.hypot(east, north)

    def _service_post_calib_brush_resume(self) -> bool:
        """回线成功后，WAYPOINT_MOVE产生实际前进位移才恢复滚刷。"""
        if not self.nav_context.get("post_calib_brush_resume_pending", False):
            return False
        if not self.nav_context.get("post_calib_brush_hold_off", False):
            self.nav_context["post_calib_brush_resume_pending"] = False
            self.nav_context["post_calib_brush_resume_position"] = None
            return False
        if self.nav_context.get("nav_state") != NavState.WAYPOINT_MOVE:
            return False
        if not getattr(self, "_position_sample_trusted", False):
            return False
        start = self.nav_context.get("post_calib_brush_resume_position")
        current = getattr(self, "current_gps", None)
        if start is None or current is None:
            return False
        moved = self._distance_between_lonlat(start, current)
        if moved < POST_CALIB_LATERAL_RECOVERY_MIN_MOVEMENT_M:
            return False
        self.nav_context["post_calib_brush_resume_pending"] = False
        self.nav_context["post_calib_brush_resume_position"] = None
        self.nav_context["post_calib_brush_hold_off"] = False
        self.nav_context["post_calib_recovery_phase"] = (
            POST_CALIB_RECOVERY_PHASE_SUCCESS
        )
        self.check_and_control_brush()
        self.get_logger().info(
            f"[校准后回线] 已恢复WAYPOINT_MOVE并前进{moved:.2f}m，恢复滚刷"
        )
        return True

    def _get_projection_ratio(self, pos, path_start, path_end):
        """返回未clamp的投影比例 t：0=起点, 1=终点, >1=已越过终点"""
        cx, cy = self.latlon_to_utm(pos[1], pos[0])
        ax, ay = self.latlon_to_utm(path_start[1], path_start[0])
        bx, by = self.latlon_to_utm(path_end[1], path_end[0])
        dx = bx - ax
        dy = by - ay
        len_sq = dx * dx + dy * dy
        if len_sq < 0.0001:
            return 0.0
        ap_dx = cx - ax
        ap_dy = cy - ay
        return (ap_dx * dx + ap_dy * dy) / len_sq

    def _get_calib_slip_prebias_waypoint(self, waypoint, before, after):
        try:
            lon, lat, heading = waypoint
            before_lon, before_lat = before[:2]
            after_lon, after_lat = after[:2]
            if not all(math.isfinite(value) for value in (
                lon, lat, heading, before_lon, before_lat, after_lon, after_lat
            )):
                return waypoint
            east_scale = 111320.0 * math.cos(math.radians(lat))
            if abs(east_scale) < 1.0:
                return waypoint
            east = (after_lon - before_lon) * east_scale
            north = (after_lat - before_lat) * 111320.0
            drift = math.hypot(east, north)
            if drift < 0.01:
                return waypoint
            scale = min(drift, CALIB_SLIP_PREBIAS_MAX) / drift
            return (lon - east * scale / east_scale,
                    lat - north * scale / 111320.0, heading)
        except (TypeError, ValueError, IndexError, OverflowError):
            return waypoint

    def _calib_compensation_turn_safe(self, waypoint, prebias) -> bool:
        if not self.enable_geofence or self.geofence_payload is None:
            return False
        if prebias is None or prebias[:2] == waypoint[:2]:
            return False
        try:
            lon, lat = prebias[:2]
            if not all(math.isfinite(value) for value in (*prebias, *waypoint)):
                return False
            center = self.latlon_to_utm(lat, lon)
            target = self.latlon_to_utm(waypoint[1], waypoint[0])
            if not segment_allowed_by_payload(center, target, self.geofence_payload):
                return False
            for index in range(16):
                angle = 2.0 * math.pi * index / 16
                edge = (
                    center[0] + CALIB_SLIP_PREBIAS_MAX * math.cos(angle),
                    center[1] + CALIB_SLIP_PREBIAS_MAX * math.sin(angle),
                )
                if not segment_allowed_by_payload(center, edge, self.geofence_payload):
                    return False
            return True
        except (TypeError, ValueError, IndexError, OverflowError):
            return False

    def _calib_restricted_entry_safe(self, waypoint) -> bool:
        """预偏置被拒后，检查沿校准航向的短距离直线接入段是否安全。"""
        if not self.enable_geofence or self.geofence_payload is None:
            return False
        if waypoint is None or self.current_gps is None:
            return False
        try:
            lon, lat = self.current_gps
            heading = float(waypoint[2])
            if not all(math.isfinite(value) for value in (lon, lat, heading)):
                return False
            end_lon, end_lat = offset_latlon_by_heading(
                lon,
                lat,
                heading,
                POST_CALIB_LATERAL_RECOVERY_INITIAL_LOOKAHEAD_M,
            )
            start = self.latlon_to_utm(lat, lon)
            end = self.latlon_to_utm(end_lat, end_lon)
            return segment_allowed_with_clearance(
                start,
                end,
                self.geofence_payload,
                self.geofence_recovery_clearance_m,
            )
        except (TypeError, ValueError, IndexError, OverflowError):
            return False

    def _start_post_calib_restricted_entry(self, target_waypoint) -> bool:
        """回线候选被围栏阻断时，若目标航向直线段安全则改为受限直行接入。"""
        if not self._calib_restricted_entry_safe(target_waypoint):
            return False
        self._clear_post_calib_lateral_recovery()
        self.nav_context["post_calib_lateral_recovery_failed"] = False
        self.nav_context["post_calib_recovery_phase"] = (
            POST_CALIB_RECOVERY_PHASE_IDLE
        )
        self.nav_context["post_calib_bearing_hold_active"] = True
        self.nav_context["post_calib_bearing_hold_target"] = self.normalize_angle(
            float(target_waypoint[2])
        )
        self.nav_context["post_calib_recovery_blocked_straight_active"] = True
        self.nav_context["post_calib_recovery_blocked_straight_waypoint"] = (
            self.current_waypoint_idx
        )
        # 受限直行产生实际前进位移后恢复滚刷，不再等横向回线收敛。
        if self.current_gps is not None:
            self.nav_context["post_calib_brush_resume_pending"] = True
            self.nav_context["post_calib_brush_resume_position"] = (
                self.current_gps[0], self.current_gps[1]
            )
        self.get_logger().warn(
            "[校准后回线] 候选回线被围栏阻断，取消横向补偿，"
            "按目标方位低速直线接入；到下一航点或横向误差回到放行门限内"
            "后恢复普通Stanley"
        )
        return True

    def _force_bearing_diverging(self, distance: float) -> bool:
        """force_bearing 直行时检测是否持续背离目标。

        每次接近都刷新历史最近距离；只有连续帧都比最近点远出阈值才累计，
        中间任一帧回到阈值内立即清零，避免稀疏 GPS 抖动跨帧累积误判。
        """
        min_d = self.nav_context.get("force_bearing_min_distance", float('inf'))
        if distance < min_d:
            self.nav_context["force_bearing_min_distance"] = distance
            self.nav_context["distance_increase_count"] = 0
        elif distance > min_d + FORCE_BEARING_DIVERGE_DIST:
            self.nav_context["distance_increase_count"] += 1
            if self.nav_context["distance_increase_count"] >= FORCE_BEARING_DIVERGE_COUNT:
                return True
        else:
            self.nav_context["distance_increase_count"] = 0
        return False

    def _recovery_leg_speed(self, current_pos, target):
        """Return physical wheel speeds. Only the active leg owns translation and turns."""
        context = self.nav_context
        leg = context.get("recovery_leg")
        direction = context.get("waypoint_recovery_direction")
        if (not self._position_sample_trusted or self.last_orientation_status != 4
                or self.last_gps_status != 4):
            return 0.0, 0.0
        if (not leg or leg["target"] != target or direction not in (-1, 1)
                or leg["waypoint"] != context.get("target_waypoint")):
            self._pause_waypoint_recovery_turn_blocked()
            return 0.0, 0.0
        now = time.monotonic()
        start = self.latlon_to_utm(*leg["start"][::-1])
        end = self.latlon_to_utm(*target[::-1])
        point = self.latlon_to_utm(*current_pos[::-1])
        length = math.dist(start, end)
        if (not math.isfinite(length) or length < SEGMENT_RECOVERY_MIN_MOVE_M
                or not all(math.isfinite(x) for x in (*point, self.imu_yaw))):
            self._pause_waypoint_recovery_turn_blocked()
            return 0.0, 0.0
        progress = sum((x - a) * (b - a) for x, a, b in zip(point, start, end)) / length
        if leg["sequence"] != self.gps_update_sequence:
            leg["sequence"] = self.gps_update_sequence
            leg["best"] = max(leg["best"], progress)
            if progress < leg["best"] - RTK_WAYPOINT_TOLERANCE:
                leg["regressions"] += 1
            else:
                leg["regressions"] = 0
        # 到点确认先于本函数。越过终点截面却仍在容差外时禁止继续直行。
        if (progress >= length or leg["regressions"] >= WAYPOINT_OVERSHOOT_DIVERGE_COUNT
                or now - leg["started"] > 90.0):
            self.publish_stop_speed()
            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
            context.update(nav_state=NavState.PAUSE, pre_pause_state=NavState.WAYPOINT_MOVE,
                           pause_reason="waypoint_recovery_diverge", manual_intervention_seen=False)
            self.nav_running = False
            self.publish_nav_state(NavState.PAUSE)
            self.get_logger().error(
                f"[航段恢复] 停车，投影={progress:.3f}/{length:.3f}m，"
                f"最佳进度={leg['best']:.3f}m，方向={direction}"
            )
            return 0.0, 0.0
        if self.enable_geofence and (
            not self.geofence_payload
            or not segment_allowed_by_payload(point, end, self.geofence_payload)
        ):
            self._pause_geofence_recovery_path_blocked("waypoint_recovery_outside_allowed_region")
            return 0.0, 0.0

        # 每次分段转向后停稳重测，保留前进/倒车选择，消除转向侧滑引入的瞄准误差。
        if leg["turn_target"] is not None:
            error = self.normalize_angle(leg["turn_target"] - self.imu_yaw)
            if abs(error) <= 1.0 or error * leg["turn_sign"] <= 0:
                # 越过分段角也要先停稳，不能直接反打。
                leg["turn_target"] = None
                return 0.0, 0.0
            speed = -math.copysign(GEOFENCE_RECOVERY_TURN_SPEED, error)
            return speed, speed
        if not context["waypoint_recovery_aligned"] and not self._boundary_chassis_stopped():
            return 0.0, 0.0
        bearing = self.calculate_bearing(current_pos[1], current_pos[0], target[1], target[0])
        heading = self.normalize_angle(bearing + (180.0 if direction < 0 else 0.0))
        error = self.normalize_angle(heading - self.imu_yaw)
        if not math.isfinite(error) or abs(error) > 90.0:
            self._pause_waypoint_recovery_turn_blocked()
            return 0.0, 0.0
        context["force_bearing_target"] = heading
        if abs(error) > min(FORCE_BEARING_RECOVERY_ALIGN_DEG,
                            self.force_bearing_recovery_alignment_deg):
            context["waypoint_recovery_aligned"] = False
            if self._boundary_chassis_stopped():
                step = min(abs(error), CALIB_SEGMENT_TURN_DEG, self.calib_segment_turn_deg)
                leg["turn_sign"] = math.copysign(1.0, error)
                leg["turn_target"] = self.normalize_angle(self.imu_yaw + step * leg["turn_sign"])
            return 0.0, 0.0
        context["waypoint_recovery_aligned"] = True
        speed = direction * WAYPOINT_RECOVERY_SPEED
        return -speed, speed

    def _record_waypoint_overshoot(self, projection: float, distance: float, path_end) -> bool:
        """到点判断优先。容差外仅按纵向越点距离触发停车，避免横偏掩盖越点。"""
        if not self._position_sample_trusted:
            return False
        sequence = getattr(self, "gps_update_sequence", None)
        if sequence is None:
            return False
        if sequence == self.nav_context.get("waypoint_divergence_last_sequence"):
            return False
        self.nav_context["waypoint_divergence_last_sequence"] = sequence

        if projection <= 1.0 or distance < RTK_WAYPOINT_TOLERANCE:
            return False
        start_lon, start_lat = self.stanley_path_start
        start = self.latlon_to_utm(start_lat, start_lon)
        end = self.latlon_to_utm(path_end[1], path_end[0])
        past_end = (projection - 1.0) * math.dist(start, end)
        return past_end >= WAYPOINT_OVERSHOOT_STOP_M - 1e-9

    def _waypoint_initial_recovery_needed(self, pos, path_start, path_end, distance):
        if distance < RTK_WAYPOINT_TOLERANCE:
            return False
        cx, cy = self.latlon_to_utm(pos[1], pos[0])
        ax, ay = self.latlon_to_utm(path_start[1], path_start[0])
        bx, by = self.latlon_to_utm(path_end[1], path_end[0])
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        if length < 0.10:
            return True
        return ((cx - bx) * dx + (cy - by) * dy) / length > 0.30

    def _get_resume_path_direction(self, target_waypoint):
        """恢复时仅复用完整航段缓存，否则按当前目标和前置航点重算方向。"""
        # 桥架内的近距离航点航向通常是末端姿态角，不能覆盖车辆当前
        # 正在通过的航段方向。覆盖后会在同一航点反复产生接近 90° 的
        # 航向误差，触发原地校准和 force_bearing 极限环。
        area_name = self.get_cleaning_area_for_waypoint() if hasattr(
            self, "get_cleaning_area_for_waypoint"
        ) else None
        if (
            self._is_bridge_area_name(area_name)
            and self.stanley_path_start is not None
            and self.stanley_path_direction is not None
        ):
            return self.stanley_path_direction
        if self.current_gps:
            distance = self.calc_distance_to_waypoint(target_waypoint)
            if math.isfinite(distance) and distance < RESUME_MIN_PATH_BASELINE:
                heading = self.get_path_heading(target_waypoint)
                self.get_logger().warn(
                    f"[RTKNav] 恢复时距目标仅{distance:.2f}m，"
                    f"改用航点航向{heading:.2f}°"
                )
                return heading
        if self.stanley_path_start is not None and self.stanley_path_direction is not None:
            return self.stanley_path_direction
        if self.current_waypoint_idx > 0:
            path_start = self.waypoints[self.current_waypoint_idx - 1][:2]
        elif self.cross_file_last_waypoint is not None:
            path_start = self.cross_file_last_waypoint[:2]
        else:
            path_start = None
        if path_start is None:
            path_start = self.current_gps
        return self.calculate_path_bearing(
            path_start[0], path_start[1], target_waypoint[0], target_waypoint[1]
        )

    def _get_resume_calibration_heading(self, target_waypoint) -> float:
        """恢复校准优先复用暂停前目标；无保存目标时才重算，避免极小基线方位角。"""
        for key in ("calib_resume_target_heading", "calib_target_heading"):
            saved = self.nav_context.get(key)
            if saved is not None:
                return float(saved)
        return self._get_effective_path_heading(
            self._get_resume_path_direction(target_waypoint)
        )

    def _is_bridge_area_name(self, area_name: Optional[str]) -> bool:
        return (
            isinstance(area_name, str)
            and area_name.strip().lower().startswith(BRIDGE_AREA_PREFIX)
        )

    def _bridge_arrival_tolerance(self, distance: float) -> float:
        """桥架航点到点容差：仅在同点连续航向异常后放宽到 0.20m。"""
        if (
            distance < BRIDGE_CLOSE_ARRIVAL_TOLERANCE
            and self._is_bridge_area_name(self.get_cleaning_area_for_waypoint())
            and self.nav_context.get("waypoint_recalib_count", 0) >= 2
        ):
            return BRIDGE_CLOSE_ARRIVAL_TOLERANCE
        return RTK_WAYPOINT_TOLERANCE

    def _prefer_bridge_arrival_over_force_bearing(self, distance: float) -> bool:
        """桥架端点连续异常后先按放宽容差确认到点，避免大角度掉头追点。"""
        return (
            distance < BRIDGE_CLOSE_ARRIVAL_TOLERANCE
            and self._is_bridge_area_name(self.get_cleaning_area_for_waypoint())
            and self.nav_context.get("waypoint_recalib_count", 0) >= 2
        )

    def _is_bridge_entry_waypoint(self, index: Optional[int] = None) -> bool:
        waypoint_index = self.current_waypoint_idx if index is None else int(index)
        areas = getattr(self, "waypoint_areas", None) or []
        if not 0 <= waypoint_index < len(areas):
            return False
        if not self._is_bridge_area_name(areas[waypoint_index]):
            return False
        return waypoint_index == 0 or not self._is_bridge_area_name(
            areas[waypoint_index - 1]
        )

    def _select_bridge_drive_direction(self, path_bearing: float) -> str:
        _, direction = select_geofence_recovery_heading(self.imu_yaw, path_bearing)
        forward_error = abs(self.normalize_angle(path_bearing - self.imu_yaw))
        if forward_error <= BRIDGE_REVERSE_TURN_THRESHOLD_DEG:
            return "FORWARD"
        return direction

    def _is_bridge_approach_waypoint(self, index: Optional[int] = None) -> bool:
        waypoint_index = self.current_waypoint_idx if index is None else int(index)
        areas = getattr(self, "waypoint_areas", None) or []
        return (
            0 <= waypoint_index + 1 < len(areas)
            and not self._is_bridge_area_name(areas[waypoint_index])
            and self._is_bridge_area_name(areas[waypoint_index + 1])
        )

    def _get_bridge_approach_bearing(self, index: int) -> Optional[float]:
        if not self._is_bridge_approach_waypoint(index):
            return None
        if not 0 <= index + 1 < len(self.waypoints):
            return None
        current_waypoint = self.waypoints[index]
        bridge_entry = self.waypoints[index + 1]
        return self.calculate_path_bearing(
            current_waypoint[0], current_waypoint[1],
            bridge_entry[0], bridge_entry[1],
        )

    def _get_waypoint_calibration_heading(
        self,
        waypoint: Tuple[float, float, float],
        index: Optional[int] = None,
    ) -> float:
        waypoint_index = self.current_waypoint_idx if index is None else int(index)
        bridge_bearing = self._get_bridge_approach_bearing(waypoint_index)
        if bridge_bearing is None:
            return self.get_path_heading(waypoint)

        direction = self.nav_context.get("bridge_entry_direction")
        if direction not in ("FORWARD", "BACKWARD"):
            direction = self._select_bridge_drive_direction(bridge_bearing)
        self.nav_context["bridge_entry_direction"] = direction
        target_heading = (
            self.normalize_angle(bridge_bearing + 180.0)
            if direction == "BACKWARD" else bridge_bearing
        )
        self.get_logger().info(
            f"[桥架接入] 清扫末点到桥架入口方向={bridge_bearing:.1f}°，"
            f"选择{direction}，末点校准目标={target_heading:.1f}°"
        )
        return target_heading

    def _get_effective_path_heading(self, path_direction: float) -> float:
        if self._is_bridge_approach_waypoint():
            return self._get_waypoint_calibration_heading(
                self.nav_context.get("target_waypoint"), self.current_waypoint_idx
            )
        self._ensure_bridge_entry_direction(path_direction)
        if self.nav_context.get("bridge_entry_direction") == "BACKWARD":
            return self.normalize_angle(path_direction + 180.0)
        return path_direction

    def _resolve_waypoint_control_heading(
        self, path_direction: float, distance: float
    ) -> float:
        """桥架端部固定使用航点/桥架方向，避免同一航点反复切换航向来源。"""
        target_waypoint = self.nav_context.get("target_waypoint")
        if (
            target_waypoint is not None
            and math.isfinite(distance)
            and distance < BRIDGE_WAYPOINT_HOLD_DISTANCE
            and self._is_bridge_area_name(self.get_cleaning_area_for_waypoint())
        ):
            if distance > RTK_WAYPOINT_TOLERANCE:
                # 0.10~1.00m 仍按进入航点的航段方向 / 目标方位行驶；
                # 桥架航点航向是下一航段方向，提前切换会在航点前
                # 触发约90°原地转向，随后又被新航段拉回，形成反复校准。
                if (not self.nav_context.get("waypoint_recovery_active")
                        and not self.nav_context.get("force_bearing_mode")
                        and not self.nav_context.get("post_calib_lateral_recovery_active")):
                    segment_direction = self.stanley_path_direction
                    if segment_direction is not None:
                        return segment_direction
                if self.current_gps is not None:
                    return self.calculate_bearing(
                        self.current_gps[1],
                        self.current_gps[0],
                        target_waypoint[1],
                        target_waypoint[0],
                    )
                return path_direction
            cached = self.nav_context.get("waypoint_effective_heading")
            if cached is not None:
                return float(cached)
            heading = self._get_waypoint_calibration_heading(
                target_waypoint, self.current_waypoint_idx
            )
            self.nav_context["waypoint_effective_heading"] = heading
            return heading
        return path_direction

    def _ensure_bridge_entry_direction(self, path_bearing: float) -> str:
        if not self._is_bridge_entry_waypoint():
            return "FORWARD"
        direction = self.nav_context.get("bridge_entry_direction")
        if direction not in ("FORWARD", "BACKWARD"):
            direction = self._select_bridge_drive_direction(path_bearing)
            self.nav_context["bridge_entry_direction"] = direction
            self.get_logger().info(
                f"[桥架接入] 当前目标为桥架入口，路径方向={path_bearing:.1f}°，"
                f"选择{direction}"
            )
        return direction

    def _reset_waypoint_tracking(self):
        """切换目标后清除上一目标的 force_bearing 距离和计数状态。"""
        bridge_entry_direction = (
            self.nav_context.get("bridge_entry_direction")
            if self._is_bridge_entry_waypoint() else None
        )
        self.nav_context["force_bearing_mode"] = False
        self.nav_context["slope_recovery_active"] = False
        self.nav_context["force_bearing_target"] = None
        self.nav_context["force_bearing_recalib_count"] = 0
        self.nav_context["force_bearing_min_distance"] = float("inf")
        self.nav_context["force_bearing_align_last_time"] = None
        self.nav_context["force_bearing_align_last_distance"] = None
        self.nav_context["distance_increase_count"] = 0
        self.nav_context["waypoint_min_distance"] = float("inf")
        self.nav_context["waypoint_distance_growth_count"] = 0
        self.nav_context["waypoint_divergence_last_sequence"] = None
        self.nav_context["waypoint_recovery_active"] = False
        self.nav_context["waypoint_recovery_aligned"] = False
        self.nav_context["waypoint_recovery_direction"] = None
        self.nav_context["recovery_leg"] = None
        self.nav_context["rejoin_line_start"] = None
        self.nav_context["waypoint_low_clearance_active"] = False
        self.nav_context["waypoint_recovery_overshoot"] = False
        self.nav_context["waypoint_projection_pending"] = False
        self.nav_context["waypoint_recovery_pending"] = False
        self.nav_context["waypoint_recovery_intermediate"] = None
        self.nav_context["waypoint_recovery_leg_clearance_m"] = None
        self.nav_context["waypoint_recovery_leg_clearances"] = None
        self.nav_context["waypoint_recovery_leg_target"] = None
        self.nav_context["waypoint_recovery_outside_leg"] = False
        self.nav_context["waypoint_recovery_brush_held_off"] = False
        self.nav_context["geofence_recovery_path"] = None
        self.nav_context["geofence_recovery_path_index"] = 0
        self.nav_context["calib_prebias_waypoint"] = None
        self.nav_context["calib_slip_start"] = None
        self.nav_context["calib_slip_compensation_active"] = False
        self.nav_context["calib_resume_target_heading"] = None
        self.nav_context["angle_abnormal_count"] = 0
        self.nav_context["waypoint_recalib_count"] = 0
        self.nav_context["waypoint_effective_heading"] = None
        self.nav_context["bearing_mode_locked"] = False
        self.nav_context["waypoint_slip_recovery_active"] = False
        self.nav_context["waypoint_slip_recovery_retry_count"] = 0
        self.nav_context["waypoint_slip_recovery_deadline"] = None
        self.nav_context["waypoint_slip_recovery_trigger_gps"] = None
        self.nav_context["waypoint_slip_recovery_segment_start"] = None
        self.nav_context["waypoint_slip_recovery_segment_direction"] = None
        self.nav_context["waypoint_slip_recovery_max_displacement"] = 0.0
        self.nav_context["waypoint_slip_recovery_motion_observed"] = False
        self.nav_context["waypoint_slip_feedback_missing_count"] = 0
        self.nav_context["waypoint_slip_failure_reason"] = None
        self.nav_context["post_calib_lateral_recovery_failed"] = False
        # 桥架回边后的“沿廊直行”窗口只对当前航段有效：起算距离记录在
        # 上一航点，跨航点后用它和到新航点的距离相减没有物理意义
        # （2026-12-12 现场出现过 -13.24m 的负里程），同时窗口内的
        # skip_heading_recalibration 也不得延续到后续航点。
        self.nav_context["bridge_recovery_heading_guard"] = False
        self.nav_context["bridge_recovery_straight_armed"] = False
        self.nav_context["bridge_recovery_straight_start_distance"] = None
        self.nav_context["bridge_recovery_straight_start_time"] = None
        self.nav_context["bridge_entry_direction"] = bridge_entry_direction
        self.heading_abnormal_start_time = None
        self.heading_timed_out = False

    def get_adaptive_stanley_k(self, velocity, distance_to_target):
        if distance_to_target < 1.3:
            return self.stanley_k_near_target
        return self.stanley_k_path

    def stanley_steering_control(self, current_pos: Tuple[float, float],
                                 current_heading: float,
                                 path_start: Tuple[float, float],
                                 path_end: Tuple[float, float],
                                 path_direction: float,
                                 velocity: float,
                                 distance_to_target: float = float('inf'),
                                 bearing_only: bool = False,
                                 drive_direction: str = "FORWARD") -> Tuple[float, float]:
        """
        Stanley控制器计算左右轮速度
        使用自适应K值和横向误差限幅
        velocity: 轮子输出轴速度（r/min）；仅在 Stanley 几何计算中转换为 m/s
        bearing_only: force_bearing 方位角直行模式，抑制横向项，只用航向误差
                      （path_direction 已是实时指向目标的方位角，横向项基于旧固定
                       路径段会与之冲突，导致自激极限环，故置零）
        drive_direction: 车体实际运动方向；倒车时横向误差基准反向
        """
        heading_error = self.normalize_angle(path_direction - current_heading)
        # 轮子输出轴转速只在 Stanley 几何计算中换算为车体线速度。
        real_velocity = velocity * WHEEL_RPM_TO_MPS
        self.real_velocity = real_velocity
        if bearing_only:
            lateral_error = 0.0
            raw_lateral_error = 0.0
            steering_correction = 0.0
            k = 0.0
        else:
            raw_lateral_error = self.calculate_lateral_error(
                current_pos, path_start, path_end
            )
            if drive_direction == "BACKWARD":
                raw_lateral_error = -raw_lateral_error
            lateral_error = max(
                -MAX_LATERAL_ERROR, min(MAX_LATERAL_ERROR, raw_lateral_error)
            )
            k = self.get_adaptive_stanley_k(real_velocity, distance_to_target)
            steering_correction = math.degrees(
                math.atan(
                    k * lateral_error
                    / max(real_velocity, STANLEY_MIN_SPEED_RPM * WHEEL_RPM_TO_MPS)
                )
            )
        total_steering = steering_correction - heading_error
        # if abs(heading_error) > 20.0:
        #     total_steering = heading_error * 0.5 + steering_correction * 0.5
        stanley_speed_diff, _, speed_diff = combine_rtk_correction(
                total_steering, self.rtk_max_correction,
                self.rtk_correction_ratio,
        )
        left_speed = -velocity + speed_diff
        right_speed = velocity + speed_diff
        left_speed = max(
            min(left_speed, RTK_OUTPUT_SPEED_LIMIT), -RTK_OUTPUT_SPEED_LIMIT
        )
        right_speed = max(
            min(right_speed, RTK_OUTPUT_SPEED_LIMIT), -RTK_OUTPUT_SPEED_LIMIT
        )
        now = time.monotonic()
        if now - self._last_stanley_log_time >= 1.0:
            self.get_logger().debug(
                f"[航向诊断] raw_ins_heading={self.raw_ins_heading:+.3f}°, "
                f"install_offset={self.rtk_install_offset:+.3f}°, "
                f"imu_yaw={self.imu_yaw:+.3f}°, "
                f"path_direction={path_direction:+.3f}°, "
                f"heading_error={heading_error:+.3f}°, "
                f"orientation_status={self.last_orientation_status}"
            )
            self.get_logger().debug(
                f"stanley_correction={stanley_speed_diff:+.3f}, "
                f"correction={speed_diff:+.3f}, "
                f"left_speed={left_speed:+.3f}, "
                f"right_speed={right_speed:+.3f}"
            )
            self._last_stanley_log_time = now
        if abs(raw_lateral_error) > MAX_LATERAL_ERROR and (
            now - getattr(self, "_last_lateral_warn_time", 0.0) >= 10.0
        ):
            self._last_lateral_warn_time = now
            self.get_logger().warn(
                f"[横向偏差] lat_err={raw_lateral_error:+.3f}m 已到限幅"
                f"({MAX_LATERAL_ERROR:.2f}m)，wp={getattr(self, 'current_waypoint_idx', 0)} "
                f"dist={distance_to_target:.2f}m，仍按限幅纠偏"
            )
        if now - getattr(self, "_last_nav_heartbeat_log_time", 0.0) >= 10.0:
            self._last_nav_heartbeat_log_time = now
            io_age = (
                now - self.last_io_time
                if getattr(self, "last_io_time", None) is not None else -1.0
            )
            self.get_logger().info(
                f"[导航心跳] state={getattr(self, 'nav_context', {}).get('nav_state')} "
                f"wp={getattr(self, 'current_waypoint_idx', 0)}/"
                f"{len(getattr(self, 'waypoints', []) or [])} "
                f"dist={distance_to_target:.2f}m "
                f"pos=({current_pos[0]:.7f},{current_pos[1]:.7f}) "
                f"hdg_err={heading_error:+.2f}° "
                f"lat_err={lateral_error:+.3f}m "
                f"path_dir={path_direction:+.1f}° "
                f"imu={self.imu_yaw:+.1f}° "
                f"cmd=({left_speed:+.1f},{right_speed:+.1f}) "
                f"corr={speed_diff:+.2f} "
                f"rtk={getattr(self, 'last_gps_status', -1)}/"
                f"{getattr(self, 'last_orientation_status', -1)} "
                f"pos_ok={int(bool(getattr(self, 'position_data_valid', False)))} "
                f"io={getattr(self, 'sensors_status', 0):04b} "
                f"io_age={io_age:.2f}s "
                f"pause={getattr(self, 'nav_context', {}).get('pause_reason')}"
                f"{self._post_calib_recovery_heartbeat_text()}"
            )
        return (left_speed, right_speed)

    def straight_get_speed_correction(self, target_heading: float) -> float:
        """计算对称纠正量（优化PID，减少长距离累积偏移）"""
        yaw_error = target_heading
        # 强制归一化误差到[-180°, 180°]，防止边界情况
        yaw_error = ((yaw_error + 180.0) % 360.0) - 180.0
        yaw_error_abs = abs(yaw_error)

        # 异常过滤：yaw_error绝对值大于30度视为异常，不处理（增大阈值让更多误差能被修正）
        if yaw_error_abs > 30.0:
            self.get_logger().warn(f"直线：yaw_error={yaw_error:.2f}°（>{30.0}°），跳过处理")
            self.last_yaw_error = 0.0
            self.integral_yaw = 0.0
            return 0.0

        # # 1. 误差死区：缩小死区，及时响应小误差
        if yaw_error_abs < 0.1:
            self.last_yaw_error = 0.0
            self.integral_yaw = 0.0
            return 0.0

        # # 2. KP参数优化：大幅增强
        if yaw_error_abs > 10:
            kp = 1.002676  # 比例增益：输出 r/min/度。
        elif yaw_error_abs > 5:
            kp = 1.002676  # 比例增益：输出 r/min/度。
        else:
            kp = 0.802141  # 比例增益：输出 r/min/度。

        # 3. KD参数：减小阻尼，避免过度抑制
        kd = 0.267380  # 微分增益：输出 r/min/度差分。

        # 4. 积分项：增强积分作用
        ki = 0.053476  # 积分增益：输出 r/min/累计度数。

        # 5. 误差差分计算
        yaw_error_diff = yaw_error - self.last_yaw_error
        d_term = kd * yaw_error_diff

        # 6. 积分累积（小误差时积分）
        if yaw_error_abs < 5.0:
            self.integral_yaw += yaw_error
        else:
            self.integral_yaw = 0.0
        self.integral_yaw = max(min(self.integral_yaw, 30.0), -30.0)
        i_term = ki * self.integral_yaw

        # 7. PID修正量计算
        correction = (kp * yaw_error) - d_term + i_term

        # 8. 最大修正量限制
        correction_clamped = -max(
            min(correction, self.rtk_max_correction), -self.rtk_max_correction
        )

        # 日志输出
        # if abs(yaw_error - self.last_yaw_error) > 0.1:
        #     self.get_logger().info(f"直线：yaw_error={yaw_error:.2f}，修正量={correction_clamped:.2f}")
        
        self.last_yaw_error = yaw_error
        return correction_clamped
    
    def get_speed_correction(self, target_heading: float) -> float:
        """计算对称纠正量（优化PID，减少长距离累积偏移）"""
        yaw_error = self.get_heading_error(target_heading)
        yaw_error_abs = abs(yaw_error)

        # 1. 误差死区：缩小死区，及时响应
        if yaw_error_abs < 0.1:
            self.last_yaw_error = 0.0
            self.get_logger().debug(
                f"[RTK Correction] target={target_heading:.2f}°，"
                f"yaw_error={yaw_error:+.2f}°，输出=0.000 r/min（死区）"
            )
            return 0.0

        # 2. KP参数优化：增强大误差时的修正能力
        if yaw_error_abs > 60:
            kp = 1.002676  # 比例增益：输出 r/min/度。
        elif yaw_error_abs > 20:
            kp = 0.668451  # 比例增益：输出 r/min/度。
        else:
            kp = 0.334225  # 比例增益：输出 r/min/度。

        # 3. KD参数：增强阻尼
        kd = 0.534761  # 微分增益：输出 r/min/度差分。

        # 4. 误差差分计算
        yaw_error_diff = yaw_error - self.last_yaw_error
        d_term = kd * yaw_error_diff

        # 5. 修正量计算
        correction = (kp * yaw_error) + d_term

        # 6. 最大修正量限制
        correction_clamped = -max(min(correction, MAX_CORRECTION), -MAX_CORRECTION)

        # 日志输出
        self.get_logger().debug(
            f"[RTK Correction] target={target_heading:.2f}°，"
            f"yaw_error={yaw_error:+.2f}°，"
            f"kp={kp:.6f} r/min/deg，kd={kd:.6f} r/min/deg，"
            f"输出={correction_clamped:+.3f} r/min"
        )
        
        self.last_yaw_error = yaw_error
        return correction_clamped
    
    def get_adaptive_turn_speed(self, yaw_error_abs: float) -> float:
        """
        分级自适应转向基准速度（核心：大误差快，小误差慢）
        无需减小PID参数，通过基准速度分级实现快慢切换
        """
        if yaw_error_abs > 45:
            return TURN_SPEED_FAST  # type: ignore # 大误差（>45°）：快速转向
        elif yaw_error_abs > 20:
            return TURN_SPEED_MID   # 中误差（5°~30°）：中等速度
        else:
            return TURN_SPEED_SLOW  # 小误差（<5°）：慢速转向，防止超调

    def start_heading_recalibration(self, path_direction: float, heading_error: float, reason: str) -> None:
        """进入航向重新校准，校准目标使用当前有效路径方向。"""
        self.get_logger().warn(
            f"[Stanley] {reason}：hdg_err={heading_error:.1f}°，"
            f"阈值={HEADING_ABNORMAL_THRESHOLD:.1f}°，重新校准到路径方向{path_direction:.1f}°"
        )
        # 行驶异常与原地校准分别计时，校准和脱困耗时不计入行驶超时。
        self._reset_heading_abnormal_tracking()
        self.nav_context["is_angle_recalib"] = True
        self.nav_context["calibration_active"] = True
        self.nav_context["calib_origin"] = CalibOrigin.HEADING_RECOVERY
        # 航向异常恢复也允许通过几何回退脱困，避免固定边界矫正反复回到原位。
        self.nav_context["retreat_enabled"] = True
        self._clear_retreat_context()
        if self.current_gps:
            # 保存本次航向恢复的入口坐标，几何回退的 P2 返回该锚点。
            self.nav_context["retreat_anchor"] = tuple(self.current_gps)
        self.nav_context["calib_target_heading"] = path_direction
        self.nav_context["calib_generator"] = self.calibrate_heading_at_waypoint(
            path_direction, self.nav_context.get("target_waypoint")
        )
        

    def _roof_heading_progress(self, start_heading: float, current_heading: float) -> float:
        """Return the shortest physical heading change in degrees."""
        return abs(self.normalize_angle(current_heading - start_heading))

    def _roof_ridge_straight_escape_allowed(self, straight_sign: float) -> bool:
        """Return whether the planned straight escape stays inside the fence."""
        if not getattr(self, "enable_geofence", False):
            return True
        if getattr(self, "geofence_payload", None) is None or not self.current_gps:
            return True
        try:
            lat, lon = self.current_gps[1], self.current_gps[0]
            # 与左右轮符号约定一致：sign>0 为倒车，sign<0 为前进。
            motion_heading = (
                self.normalize_angle(self.imu_yaw + 180.0)
                if straight_sign > 0.0 else self.imu_yaw
            )
            distance = (
                ROOF_RIDGE_STRAIGHT_SPEED * WHEEL_RPM_TO_MPS
                * ROOF_RIDGE_STRAIGHT_DURATION
            )
            cos_lat = max(0.2, math.cos(math.radians(lat)))
            dest_lat = (
                lat + distance * math.cos(math.radians(motion_heading)) / 111320.0
            )
            dest_lon = (
                lon + distance * math.sin(math.radians(motion_heading))
                / (111320.0 * cos_lat)
            )
            return bool(segment_allowed_by_payload(
                self.latlon_to_utm(lat, lon),
                self.latlon_to_utm(dest_lat, dest_lon),
                self._geofence_recovery_safety_payload(),
            ))
        except (AttributeError, TypeError, ValueError, OverflowError):
            return False

    def _select_roof_escape_direction(
            self,
            target_waypoint: Optional[Tuple[float, float, float]],
            target_heading: float,
    ) -> str:
        """Select the first escape turn from the target point's relative bearing."""
        relative_bearing = None
        if target_waypoint is not None and self.current_gps:
            current_lon, current_lat = self.current_gps[:2]
            target_lon, target_lat = target_waypoint[:2]
            bearing = self.calculate_bearing(
                current_lat, current_lon, target_lat, target_lon
            )
            relative_bearing = self.normalize_angle(bearing - self.imu_yaw)

        if (relative_bearing is not None
                and abs(relative_bearing) >= ROOF_RIDGE_SIDE_THRESHOLD_DEG):
            return "RIGHT" if relative_bearing > 0.0 else "LEFT"

        heading_error = self.get_heading_error(target_heading)
        if abs(heading_error) >= ROOF_RIDGE_SIDE_THRESHOLD_DEG:
            return "RIGHT" if heading_error > 0.0 else "LEFT"
        return "RIGHT"

    def _use_calibration_position_correction(
            self, origin: Optional[str] = None
    ) -> bool:
        """仅对航点最终校准和首点对准启用分段转向与平移回位。"""
        if not self.enable_calib_position_correction:
            return False
        if origin is not None:
            return origin in (
                CalibOrigin.WAYPOINT_FINAL,
                CalibOrigin.INITIAL_ALIGN,
                CalibOrigin.WAYPOINT_SLIP_RECOVERY,
            )
        return (
            not self.nav_context.get("is_angle_recalib", False)
            and not self.nav_context.get("force_bearing_mode", False)
            and self.nav_context.get("calib_origin") not in (
                CalibOrigin.HEADING_RECOVERY,
                CalibOrigin.FORCE_BEARING,
            )
        )

    def _calibration_position_drift(self, target_gps) -> Optional[float]:
        """返回车体中心相对校准起点的平面距离，定位不可用时返回 None。"""
        if target_gps is None or not self.current_gps:
            return None
        lon, lat = self.current_gps
        if not (math.isfinite(lon) and math.isfinite(lat)):
            return None
        distance = self.calc_distance_to_waypoint(
            (float(target_gps[0]), float(target_gps[1]), 0.0)
        )
        if not math.isfinite(distance):
            return None
        return distance

    def _calibration_along_heading_error(
            self, target_gps, heading_deg: float
    ) -> Optional[float]:
        """目标点在校准起点方向上的投影误差，正值表示目标位于车头前方。"""
        if target_gps is None or not self.current_gps:
            return None
        lon, lat = self.current_gps
        if not (
            math.isfinite(lon)
            and math.isfinite(lat)
            and math.isfinite(heading_deg)
        ):
            return None
        current_x, current_y = self.latlon_to_utm(lat, lon)
        target_x, target_y = self.latlon_to_utm(target_gps[1], target_gps[0])
        delta_e = target_x - current_x
        delta_n = target_y - current_y
        heading_rad = math.radians(heading_deg)
        return delta_e * math.sin(heading_rad) + delta_n * math.cos(heading_rad)

    def _can_continue_after_calibration(self, target_waypoint, drift):
        index = self.current_waypoint_idx
        now = time.monotonic()
        if (self.nav_context.get("calib_origin") != CalibOrigin.WAYPOINT_FINAL
                or self.nav_context.get("calib_slip_compensation_active")
                or target_waypoint != self.waypoints[index]
                or index + 1 >= len(self.waypoints)
                or self._is_bridge_entry_waypoint(index)
                or self._is_bridge_entry_waypoint(index + 1)
                or not self.current_gps or not self.position_data_valid
                or not self.rtk_solution_ready or not self._position_sample_trusted
                or self.last_gps_status != 4 or self.last_orientation_status != 4
                or self._fallback_age(now, self._position_trusted_time) > 0.5
                or self._fallback_age(now, self.last_io_time) > BOUNDARY_IO_MAX_AGE
                or self._is_calibration_boundary_active()
                or drift is None or drift > CALIB_POSITION_DRIFT_TOLERANCE
                or not self.enable_geofence or self.geofence_payload is None):
            return False
        next_waypoint = self.waypoints[index + 1]
        if self.calc_distance_to_waypoint(next_waypoint) <= RTK_WAYPOINT_TOLERANCE:
            return False
        bearing = self.calculate_bearing(
            self.current_gps[1], self.current_gps[0], next_waypoint[1], next_waypoint[0]
        )
        if abs(self.normalize_angle(bearing - self.imu_yaw)) > HEADING_ABNORMAL_THRESHOLD:
            return False
        return segment_allowed_by_payload(
            self.latlon_to_utm(self.current_gps[1], self.current_gps[0]),
            self.latlon_to_utm(next_waypoint[1], next_waypoint[0]),
            self.geofence_payload,
        )

    def _roof_ridge_turning_per_feedback(self) -> Optional[float]:
        """返回新鲜轮速角速度绝对值，否则返回 None。"""
        stamp_ns = getattr(self, "_boundary_drive_stamp_ns", None)
        if not stamp_ns:
            return None
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if not (0.0 <= age <= BOUNDARY_DRIVE_FEEDBACK_MAX_AGE):
            return None
        _linear, angular = getattr(
            self, "_boundary_drive_velocity", (float("nan"), float("nan"))
        )
        if not math.isfinite(angular):
            return None
        return abs(angular)

    def calibrate_heading_at_waypoint(
            self,
            target_heading: float,
            target_waypoint: Optional[Tuple[float, float, float]] = None,
            enable_position_correction: bool = False,
    ) -> Generator[Tuple[float, float], None, bool]:
        self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
        self.nav_context["calib_rtk_quality_interrupted"] = False
        calib_start_time = self.get_clock().now()
        calib_start_gps = None
        if (
            enable_position_correction
            and self.current_gps
            and self._position_sample_trusted
        ):
            lon, lat = self.current_gps
            if math.isfinite(lon) and math.isfinite(lat):
                calib_start_gps = (lon, lat)
        segmented = calib_start_gps is not None
        initial_heading = self.imu_yaw
        initial_error = self.normalize_angle(target_heading - initial_heading)
        total_turn_deg = abs(initial_error)
        # 固定按现场斜坡分段；angle_x/angle_y 只用于诊断，不参与分段判断。
        segment_deg = float(getattr(
            self, "calib_segment_turn_deg", CALIB_SEGMENT_TURN_DEG
        ))
        segment_count = (
            max(1, int(math.ceil(total_turn_deg / segment_deg)))
            if segmented else 1
        )
        next_segment_progress = min(total_turn_deg, segment_deg)
        segment_correction_attempts = 0
        correction_start_time = None
        correction_start_drift = 0.0
        correction_last_along = 0.0
        correction_worsen_count = 0

        preferred_direction = self._select_roof_escape_direction(
            target_waypoint, target_heading
        )
        current_direction = preferred_direction
        direction_attempts = {"LEFT": 0, "RIGHT": 0}
        worsened_directions = set()
        straight_sign = -1.0
        straight_start_error = self.get_heading_error(target_heading)
        phase = "TURN_SEGMENT" if segmented else "NORMAL_TURN"
        phase_start_time = calib_start_time
        attempt_start_heading = self.imu_yaw
        escape_started = None
        feedback_deferred = False
        straight_origin = None
        blocked_drives = 0
        next_phase = None
        if segmented:
            self.last_yaw_error = 0.0

        def elapsed_seconds(start_time) -> float:
            return (self.get_clock().now() - start_time).nanoseconds / 1e9

        while rclpy.ok():
            # 通用断流超时长于两个观察窗口，不能凭缓存的 Fixed 航向启动脱困。
            checking_stall = escape_started is not None or (
                phase in ("NORMAL_TURN", "TURN_SEGMENT", "ESCAPE_TURN")
                and elapsed_seconds(phase_start_time) >= ROOF_RIDGE_TURN_WINDOW
            )
            heading_max_age = WTRTK_RECEIVE_GAP_WARN_SEC if checking_stall else RTK_DATA_TIMEOUT
            if (self.last_wtrtk_time is None
                    or not 0.0 <= time.monotonic() - self.last_wtrtk_time <= heading_max_age
                    or self.last_orientation_status != 4
                    or not math.isfinite(self.imu_yaw)):
                self.nav_context["calib_rtk_quality_interrupted"] = True
                self.get_logger().error("[航向校准] 航向数据失效或过期，停止校准")
                yield (0.0, 0.0)
                return CalibrationResult.QUALITY_LOSS
            if self.current_control_mode != ControlMode.AUTO_CLEANING:
                self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                self.get_logger().warn("[航向校准] 已退出AUTO_CLEANING，停止脱困")
                yield (0.0, 0.0)
                return False

            if escape_started is not None and (
                    not self.rtk_solution_ready
                    or not self._position_sample_trusted
                    or not self.current_gps
                    or self._fallback_age(time.monotonic(), self._position_trusted_time) > 0.5
                    or self._boundary_io_timed_out(time.monotonic())):
                self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                self.get_logger().error("[航向校准脱困] 定位或边界IO失效，停止脱困")
                yield (0.0, 0.0)
                return False

            heading_error = self.get_heading_error(target_heading)
            heading_error = math.fmod(heading_error + 180.0, 360.0) - 180.0
            heading_error_deg = abs(heading_error)
            # 校准达标；分段模式先停车确认位置，再决定是否需要平移回位。
            if heading_error_deg <= RTK_HEADING_TOLERANCE:
                if not segmented and phase == "NORMAL_TURN":
                    self.get_logger().info(f"航向校准完成！误差：{heading_error_deg:.2f}°")
                    self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
                    return True
                if segmented and phase in ("TURN_SEGMENT", "NORMAL_TURN", "ESCAPE_TURN"):
                    phase = "STOP_SETTLE"
                    next_phase = "SEGMENT_CHECK"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue

            elapsed_time = elapsed_seconds(calib_start_time)
            normal_timeout = HEADING_CALIBRATION_TIMEOUT + (
                CALIB_SEGMENT_EXTRA_TIMEOUT * max(0, segment_count - 1)
                if segmented else 0.0
            )
            timeout = normal_timeout
            if escape_started is not None:
                elapsed_time = elapsed_seconds(escape_started)
                timeout = ROOF_RIDGE_TOTAL_TIMEOUT
            if elapsed_time > timeout:
                # 二次判定：严格阈值未达标但残余误差很小时放行，避免差零点几度就停机；
                # 位置偏差仍由调用方按 CALIB_POSITION_DRIFT_TOLERANCE 检查。
                if heading_error_deg <= CALIB_TIMEOUT_ACCEPT_TOLERANCE:
                    self.get_logger().warn(
                        f"[航向校准] 超时{elapsed_time:.1f}s，残余误差{heading_error_deg:.2f}°"
                        f"未达{RTK_HEADING_TOLERANCE:.1f}°但≤{CALIB_TIMEOUT_ACCEPT_TOLERANCE:.1f}°，"
                        f"放行继续导航"
                    )
                    self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
                    yield (0.0, 0.0)
                    return True
                self.set_rtk_error_bits(ERROR_CALIB_HEADING_NOT_REACHED)
                self.get_logger().error(
                    f"[航向校准] 超时{elapsed_time:.1f}s且残余误差{heading_error_deg:.2f}°"
                    f">{CALIB_TIMEOUT_ACCEPT_TOLERANCE:.1f}°，"
                    f"上报故障码{ERROR_CALIB_HEADING_NOT_REACHED}，停止并等待处理"
                )
                yield (0.0, 0.0)
                return False

            if phase == "STOP_SETTLE":
                correction_trigger = float(getattr(
                    self,
                    "calib_position_correction_trigger_m",
                    CALIB_POSITION_CORRECTION_TRIGGER_M,
                ))
                if (elapsed_seconds(phase_start_time) >= ROOF_RIDGE_STOP_SETTLE
                        and self._boundary_chassis_stopped()):
                    settle_now = self.get_clock().now()
                    if next_phase == "SEGMENT_CHECK":
                        drift = (
                            self._calibration_position_drift(calib_start_gps)
                            if self._position_sample_trusted else None
                        )
                        along = (
                            self._calibration_along_heading_error(
                                calib_start_gps, self.imu_yaw
                            )
                            if drift is not None else None
                        )
                        if (heading_error_deg <= RTK_HEADING_TOLERANCE
                                and self._can_continue_after_calibration(target_waypoint, drift)):
                            self.get_logger().info(
                                f"[航向校准] 当前位置可安全接入下一航段，跳过最终回位，偏差{drift:.2f}m"
                            )
                            self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
                            return True
                        if (
                            drift is not None
                            and drift > correction_trigger
                            and along is not None
                            and abs(along) > CALIB_POSITION_CORRECTION_TOLERANCE_M
                            and segment_correction_attempts
                            < CALIB_POSITION_CORRECTION_MAX_ATTEMPTS
                        ):
                            current_progress = abs(self.normalize_angle(
                                self.imu_yaw - initial_heading
                            ))
                            segment_label = min(
                                segment_count,
                                max(1, int(current_progress / segment_deg)),
                            )
                            segment_correction_attempts += 1
                            correction_start_time = self.get_clock().now()
                            correction_start_drift = drift
                            correction_last_along = abs(along)
                            correction_worsen_count = 0
                            phase = "POSITION_CORRECTION"
                            self.get_logger().warn(
                                f"[航向校准回位] 第{segment_label}/{segment_count}段后"
                                f"偏离起点{drift:.2f}m，"
                                f"{'前进' if along > 0.0 else '后退'}平移回位"
                            )
                            yield (0.0, 0.0)
                            continue

                        if (
                            drift is not None
                            and drift > correction_trigger
                            and (along is None
                                 or abs(along) <= CALIB_POSITION_CORRECTION_TOLERANCE_M)
                        ):
                            self.get_logger().info(
                                f"[航向校准回位] 当前航向垂直方向剩余偏差"
                                f"{drift:.2f}m，留待后续航段处理"
                            )
                            # 航向已达标且残差主要是垂直于当前航向的分量时，
                            # 平移回位无法继续改善该误差。结束当前校准，
                            # 避免重新进入下一分段转向造成左右摆头和超时。
                            if heading_error_deg <= RTK_HEADING_TOLERANCE:
                                self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
                                self.get_logger().info(
                                    f"航向校准完成！误差：{heading_error_deg:.2f}°"
                                    f"，位置偏差{drift:.2f}m"
                                )
                                return True

                        segment_correction_attempts = 0
                        final_error = abs(self.get_heading_error(target_heading))
                        if final_error > RTK_HEADING_TOLERANCE:
                            # 与段边界判断一致，按朝目标方向的有符号进度推进下一段。
                            current_progress = (
                                (1.0 if initial_error >= 0.0 else -1.0)
                                * self.normalize_angle(self.imu_yaw - initial_heading)
                            )
                            next_segment_progress = min(
                                total_turn_deg,
                                max(0.0, current_progress) + segment_deg,
                            )
                            phase = "TURN_SEGMENT"
                            next_phase = None
                            phase_start_time = settle_now
                            attempt_start_heading = self.imu_yaw
                            feedback_deferred = False
                            self.last_yaw_error = 0.0
                            yield (0.0, 0.0)
                            continue

                        if (drift is not None
                                and drift > CALIB_POSITION_DRIFT_TOLERANCE):
                            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                            self.get_logger().error(
                                f"[航向校准] 位置回位后仍偏离起点{drift:.2f}m，"
                                f"超过允许值{CALIB_POSITION_DRIFT_TOLERANCE:.2f}m，"
                                "停止并等待处理"
                            )
                            yield (0.0, 0.0)
                            return False

                        self.get_logger().info(
                            f"航向校准完成！误差：{final_error:.2f}°"
                            f"，位置偏差{(drift or 0.0):.2f}m"
                        )
                        self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
                        return True

                    phase = next_phase
                    next_phase = None
                    phase_start_time = settle_now
                    attempt_start_heading = self.imu_yaw
                    feedback_deferred = False
                    if segmented and phase == "NORMAL_TURN":
                        phase = "TURN_SEGMENT"
                    if phase == "STRAIGHT_ESCAPE":
                        straight_origin = self.current_gps
                        straight_start_error = self.get_heading_error(target_heading)
                        if abs(straight_start_error) <= CALIB_TIMEOUT_ACCEPT_TOLERANCE:
                            self.get_logger().warn(
                                f"[航向校准脱困] 停车后残余误差"
                                f"{abs(straight_start_error):.2f}°"
                                f"≤{CALIB_TIMEOUT_ACCEPT_TOLERANCE:.1f}°，"
                                "取消直行脱困并放行"
                            )
                            self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
                            yield (0.0, 0.0)
                            return True
                        if not self._roof_ridge_straight_escape_allowed(straight_sign):
                            self.get_logger().warn(
                                "[航向校准脱困] 直行脱困路径不在允许区域，"
                                "取消直行并继续原地转向"
                            )
                            phase = "ESCAPE_TURN"
                    if phase == "ESCAPE_TURN":
                        direction_attempts[current_direction] += 1
                        self.get_logger().info(
                            f"[航向校准脱困] {current_direction}转向尝试 "
                            f"{direction_attempts[current_direction]}/{ROOF_RIDGE_MAX_ATTEMPTS_PER_DIRECTION}"
                        )
                    continue
                if elapsed_seconds(phase_start_time) > BOUNDARY_STOP_CONFIRM_TIMEOUT:
                    self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                    self.get_logger().error("[航向校准脱困] 停车反馈缺失或未停稳")
                    yield (0.0, 0.0)
                    return False
                yield (0.0, 0.0)
                continue

            if phase == "POSITION_CORRECTION":
                if elapsed_seconds(correction_start_time) > CALIB_POSITION_CORRECTION_TIMEOUT:
                    self.get_logger().warn("[航向校准回位] 平移回位超时，结束本段回位")
                    segment_correction_attempts = CALIB_POSITION_CORRECTION_MAX_ATTEMPTS
                    phase = "STOP_SETTLE"
                    next_phase = "SEGMENT_CHECK"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue
                drift = (
                    self._calibration_position_drift(calib_start_gps)
                    if self._position_sample_trusted else None
                )
                along = (
                    self._calibration_along_heading_error(
                        calib_start_gps, self.imu_yaw
                    )
                    if drift is not None else None
                )
                if drift is None or along is None:
                    phase = "STOP_SETTLE"
                    next_phase = "SEGMENT_CHECK"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue
                if abs(along) <= CALIB_POSITION_CORRECTION_TOLERANCE_M:
                    self.get_logger().info(
                        f"[航向校准回位] 已回到校准起点附近，剩余偏差{drift:.2f}m"
                    )
                    phase = "STOP_SETTLE"
                    next_phase = "SEGMENT_CHECK"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue
                along_abs = abs(along)
                if along_abs > correction_last_along + 0.05:
                    correction_worsen_count += 1
                else:
                    correction_worsen_count = 0
                correction_last_along = along_abs
                if (correction_worsen_count >= 3
                        or drift > correction_start_drift + 0.30):
                    self.get_logger().warn(
                        f"[航向校准回位] 平移回位未收敛（当前{drift:.2f}m），"
                        "结束本段回位"
                    )
                    phase = "STOP_SETTLE"
                    next_phase = "SEGMENT_CHECK"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue
                speed = CALIB_POSITION_CORRECTION_SPEED
                if along_abs < 0.10:
                    speed *= 0.5
                if along > 0.0:
                    yield (-speed, speed)
                else:
                    yield (speed, -speed)
                continue

            if phase == "STRAIGHT_ESCAPE":
                progress = self._roof_heading_progress(
                    attempt_start_heading, self.imu_yaw
                )
                if elapsed_seconds(phase_start_time) >= ROOF_RIDGE_STRAIGHT_DURATION:
                    displacement = self._distance_between_lonlat(straight_origin, self.current_gps)
                    if not math.isfinite(displacement) or displacement < ROOF_RIDGE_MIN_DISPLACEMENT_M:
                        blocked_drives += 1
                        self.get_logger().warn(
                            f"[航向校准脱困] 直行受阻，RTK净位移={displacement:.3f}m，"
                            f"连续{blocked_drives}次"
                        )
                        if blocked_drives >= 2:
                            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                            self.get_logger().error("[航向校准脱困] 连续直行受阻，停止本轮脱困")
                            yield (0.0, 0.0)
                            return False
                    else:
                        blocked_drives = 0
                        self.get_logger().info(f"[航向校准脱困] RTK净位移={displacement:.3f}m")
                    straight_end_error = self.get_heading_error(target_heading)
                    error_before = abs(straight_start_error)
                    error_after = abs(straight_end_error)
                    helped = error_after < error_before - ROOF_RIDGE_STRAIGHT_WORSEN_DEG
                    worsened = error_after > error_before + ROOF_RIDGE_STRAIGHT_WORSEN_DEG
                    if helped:
                        result = "航向误差缩小"
                    elif worsened:
                        result = "航向误差增大"
                    else:
                        result = "航向误差无明显改善"
                    self.get_logger().info(
                        f"[航向校准脱困] {current_direction}直行完成，"
                        f"航向变化={progress:.1f}°，"
                        f"误差{error_before:.1f}°→{error_after:.1f}°，结果={result}"
                    )

                    if worsened:
                        worsened_directions.add(current_direction)
                        opposite_direction = (
                            "LEFT" if current_direction == "RIGHT" else "RIGHT"
                        )
                        if (opposite_direction in worsened_directions
                                or direction_attempts[opposite_direction]
                                >= ROOF_RIDGE_MAX_ATTEMPTS_PER_DIRECTION):
                            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                            self.get_logger().error(
                                "[航向校准脱困] 两个方向直行后均使航向误差增大，"
                                "停止脱困并等待人工处理"
                            )
                            yield (0.0, 0.0)
                            return False
                        current_direction = opposite_direction
                        straight_sign *= -1.0
                        self.get_logger().warn(
                            f"[航向校准脱困] 直行使航向误差增大，切换"
                            f"{current_direction}方向并反向下一次直行"
                        )
                        next_phase = "ESCAPE_TURN"
                    elif helped and error_after <= ROOF_RIDGE_STRAIGHT_RECOVER_DEG:
                        self.get_logger().info(
                            f"[航向校准脱困] 直行后航向误差已降至{error_after:.1f}°，"
                            "恢复目标航向校准"
                        )
                        next_phase = "NORMAL_TURN"
                    else:
                        if helped:
                            expected_direction = (
                                "RIGHT" if straight_end_error > 0.0 else "LEFT"
                            )
                            if (expected_direction != current_direction
                                    and expected_direction not in worsened_directions):
                                current_direction = expected_direction
                                self.get_logger().info(
                                    f"[航向校准脱困] 直行后航向反向，切换"
                                    f"{current_direction}方向"
                                )
                        if (direction_attempts[current_direction]
                                >= ROOF_RIDGE_MAX_ATTEMPTS_PER_DIRECTION):
                            opposite_direction = (
                                "LEFT" if current_direction == "RIGHT" else "RIGHT"
                            )
                            if (opposite_direction in worsened_directions
                                    or direction_attempts[opposite_direction]
                                    >= ROOF_RIDGE_MAX_ATTEMPTS_PER_DIRECTION):
                                self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                                self.get_logger().error(
                                    "[航向校准脱困] 两个方向的尝试次数均已耗尽"
                                )
                                yield (0.0, 0.0)
                                return False
                            current_direction = opposite_direction
                            straight_sign *= -1.0
                            self.get_logger().warn(
                                f"[航向校准脱困] {preferred_direction}方向尝试耗尽，"
                                f"切换{current_direction}方向并反向下一次直行"
                            )
                        next_phase = "ESCAPE_TURN"

                    phase = "STOP_SETTLE"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue
                yield (
                    ROOF_RIDGE_STRAIGHT_SPEED * straight_sign,
                    -ROOF_RIDGE_STRAIGHT_SPEED * straight_sign,
                )
                continue

            signed_progress = self.normalize_angle(self.imu_yaw - attempt_start_heading)
            turn_progress = abs(signed_progress)
            if phase == "ESCAPE_TURN":
                expected_progress = signed_progress if current_direction == "RIGHT" else -signed_progress
                if expected_progress >= ROOF_RIDGE_TURN_PROGRESS_DEG:
                    self.get_logger().info(
                        f"[航向校准脱困] {current_direction}转向有进展{expected_progress:.1f}°，"
                        "停车后恢复目标航向校准"
                    )
                    phase = "STOP_SETTLE"
                    next_phase = "NORMAL_TURN"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue
            else:
                expected_direction = "RIGHT" if heading_error > 0.0 else "LEFT"
                expected_progress = (
                    signed_progress if expected_direction == "RIGHT" else -signed_progress
                )
                if expected_progress >= ROOF_RIDGE_TURN_PROGRESS_DEG:
                    phase_start_time = self.get_clock().now()
                    attempt_start_heading = self.imu_yaw
                    feedback_deferred = False

            if segmented and phase != "ESCAPE_TURN":
                # 段边界按"朝目标方向"的有符号进度判断。无符号进度在越过目标
                # （转向超调、坡面滑移）或反向滑过起点后同样会达到段边界，导致
                # 每帧停车、停滞窗口被反复重置，永远不下发回正转向，只能等总
                # 超时上报 2048。越过目标时剩余误差已小于一段，直接回正即可。
                initial_sign = 1.0 if initial_error >= 0.0 else -1.0
                current_progress = initial_sign * self.normalize_angle(
                    self.imu_yaw - initial_heading
                )
                overshot = heading_error * initial_error < 0.0
                if (not overshot
                        and total_turn_deg > RTK_HEADING_TOLERANCE
                        and current_progress + 0.1 >= next_segment_progress
                        and heading_error_deg > RTK_HEADING_TOLERANCE):
                    phase = "STOP_SETTLE"
                    next_phase = "SEGMENT_CHECK"
                    phase_start_time = self.get_clock().now()
                    yield (0.0, 0.0)
                    continue

            if elapsed_seconds(phase_start_time) >= ROOF_RIDGE_TURN_WINDOW:
                # 延长时保留起始航向，按两个窗口的累计有符号进展判断。
                near_target = (
                    phase != "ESCAPE_TURN"
                    and heading_error_deg <= CALIB_TIMEOUT_ACCEPT_TOLERANCE
                )
                angular = self._roof_ridge_turning_per_feedback()
                wheels_turning = angular is not None and angular >= ROOF_RIDGE_FEEDBACK_TURNING_RAD_S
                if near_target:
                    self.get_logger().info(
                        f"[航向校准] 转向窗口到期但残余误差{heading_error_deg:.2f}°"
                        f"≤{CALIB_TIMEOUT_ACCEPT_TOLERANCE:.1f}°，不判定屋脊卡滞，"
                        "交由超时放行处理"
                    )
                    phase_start_time = self.get_clock().now()
                    attempt_start_heading = self.imu_yaw
                    feedback_deferred = False
                elif wheels_turning and not feedback_deferred:
                    self.get_logger().info(
                        f"[航向校准] 疑似空转，方向进展={expected_progress:.2f}°，"
                        f"轮速推算角速度={angular:.3f}rad/s，延长一次观察"
                    )
                    feedback_deferred = True
                    phase_start_time = self.get_clock().now()
                else:
                    reason = "疑似空转" if wheels_turning else "轮速低，疑似受阻"
                    if angular is None:
                        reason = "轮速反馈无效"
                    speed_text = "未知" if angular is None else f"{angular:.3f}rad/s"
                    self.get_logger().warn(
                        f"[航向校准脱困] 转向无有效进展，航向变化={turn_progress:.1f}°，"
                        f"方向进展={expected_progress:.2f}°，连续窗口={2 if feedback_deferred else 1}，"
                        f"轮速角速度绝对值={speed_text}（{reason}）"
                    )
                    if escape_started is None:
                        escape_started = self.get_clock().now()
                    phase = "STOP_SETTLE"
                    next_phase = "STRAIGHT_ESCAPE"
                    phase_start_time = self.get_clock().now()
                yield (0.0, 0.0)
                continue

            if phase == "ESCAPE_TURN":
                turn_speed = self.get_adaptive_turn_speed(heading_error_deg)
                min_positive_speed = ROOF_RIDGE_ESCAPE_TURN_SPEED
                speed = max(turn_speed, min_positive_speed)
                if current_direction == "RIGHT":
                    yield (-speed, -speed)
                else:
                    yield (speed, speed)
                continue

            turn_speed = self.get_adaptive_turn_speed(heading_error_deg)
            correction = self.get_speed_correction(target_heading)
            min_positive_speed = CALIB_TURN_MIN_SPEED
            if heading_error > 0:
                left_speed = -max(turn_speed - correction, min_positive_speed)
                right_speed = -max(turn_speed - correction, min_positive_speed)
            else:
                left_speed = max(turn_speed + correction, min_positive_speed)
                right_speed = max(turn_speed + correction, min_positive_speed)
            yield (left_speed, right_speed)

        return False

    def calculate_bearing(self, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        """
        计算两点间的绝对朝向角（方位角），用于初始点→第一个航点的转向目标
        :param lat1: 起点纬度
        :param lon1: 起点经度
        :param lat2: 终点纬度
        :param lon2: 终点经度
        :return: 绝对朝向角（°，归一化到[-180°, 180°]，与IMU航向角格式一致）
        """
        # 转换为弧度
        lat1_rad = math.radians(lat1)
        lon1_rad = math.radians(lon1)
        lat2_rad = math.radians(lat2)
        lon2_rad = math.radians(lon2)
        
        # 方位角公式计算（0°=正北，90°=正东，180°=正南，270°=正西）
        delta_lon = lon2_rad - lon1_rad
        y = math.sin(delta_lon) * math.cos(lat2_rad)
        x = math.cos(lat1_rad) * math.sin(lat2_rad) - math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(delta_lon)
        bearing_rad = math.atan2(y, x)
        
        # 转换为角度并归一化到[0°, 360°]
        bearing_deg = math.degrees(bearing_rad)
        bearing_deg = math.fmod(bearing_deg + 360.0, 360.0)
        # 转换到[-180°, 180°]，与IMU航向角格式统一
        raw_bearing = bearing_deg - 360.0 if bearing_deg > 180.0 else bearing_deg
        # 强制归一化到[-180°, 180°]，防止边界情况
        raw_bearing = ((raw_bearing + 180.0) % 360.0) - 180.0
        return raw_bearing

    def _pause_initial_heading_calibration_failure(self, detail: str) -> None:
        """初始航向校准明确失败后锁定停车，等待人工处理。"""
        # 航向超时未达标已单独置 2048 时不再叠加 128，保持故障码含义单一。
        if not (getattr(self, "rtk_error_code", 0) & ERROR_CALIB_HEADING_NOT_REACHED):
            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.nav_context["calib_generator"] = None
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.INITIAL_MOVE
        self.nav_context["pause_reason"] = "initial_heading_calib_failed"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(f"[初始航向对准] {detail}，已停车并进入PAUSE等待人工处理")

    def _pause_calibration_for_quality_loss(self, detail: str) -> None:
        """RTK质量在航向校准期间丢失时停车，质量恢复后允许自动续行。"""
        resume_state = self.nav_context.get("nav_state")
        if resume_state in (None, NavState.PAUSE):
            resume_state = self.nav_context.get("pre_pause_state") or NavState.WAYPOINT_CALIB
        self.clear_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.set_rtk_error_bits(ERROR_RTK_NOT_FIXED)
        self.nav_context["calib_generator"] = None
        self.nav_context["calibration_active"] = False
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = resume_state
        self.nav_context["pause_reason"] = "rtk_not_fixed"
        self.nav_context["brush_active"] = self.brush_active
        # 校准自己的恢复路径会复用原 calib_target_heading；通用AUTO航向门控会
        # 用漂移中的IMU重新采样并可能改写校准上下文，因此此处不启动该门控。
        self.nav_context["calibration_quality_resume_pending"] = True
        self._calibration_quality_fixed_since = None
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().warn(
            f"[航向校准] {detail}，保持原校准目标并等待双Fixed稳定恢复"
        )

    def _pause_waypoint_calibration(self, detail: str) -> None:
        """普通航点最终校准无法自动恢复时锁定停车，等待人工处理。"""
        self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.nav_context["calib_generator"] = None
        self.nav_context["calibration_active"] = False
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_CALIB
        self.nav_context["pause_reason"] = "calib_stuck"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        self.get_logger().error(detail)

    def _pause_boundary_retreat_timeout(self, result: str, label: str) -> None:
        """边界矫正或撤退无法继续时锁定停车，等待人工处理。"""
        phase = {
            RetreatResult.P1_TIMEOUT: "P1",
            RetreatResult.P1_NO_SAFE_CANDIDATE: "P1",
            RetreatResult.P1_SENSOR_BLOCKED: "P1",
            RetreatResult.P1_ESCAPE_TIMEOUT: "P1_ESCAPE",
            RetreatResult.P2_TIMEOUT: "P2",
            RetreatResult.P2_BACK_BLOCKED: "平移",
        }.get(result, str(result))
        pre_pause_state = self.nav_context.get("nav_state")
        if pre_pause_state in (None, NavState.PAUSE):
            pre_pause_state = self.nav_context.get("pre_pause_state", NavState.WAYPOINT_CALIB)
        self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
        self.nav_context["calib_generator"] = None
        self.nav_context["nav_state"] = NavState.PAUSE
        self.nav_context["pre_pause_state"] = pre_pause_state
        self.nav_context["pause_reason"] = "boundary_retreat_timeout"
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["brush_active"] = self.brush_active
        self.nav_running = False
        self.publish_nav_state(NavState.PAUSE)
        self.publish_stop_speed()
        detail = {
            RetreatResult.P1_NO_SAFE_CANDIDATE: "无安全候选",
            RetreatResult.P1_SENSOR_BLOCKED: "被边界传感器阻断",
            RetreatResult.P1_ESCAPE_TIMEOUT: "有限脱困超时",
            RetreatResult.P2_BACK_BLOCKED: "被边界传感器阻断",
        }.get(result, "超时")
        self.get_logger().error(
            f"[RTKNav] {label} {phase}{detail}，已停车并进入PAUSE等待人工处理")

    def move_to_first_waypoint(self) -> Generator[Tuple[float, float], None, bool]:
        if not self.waypoints:
            self.get_logger().error("无航点数据, 无法执行初始移动")
            yield (0.0, 0.0)  # 占位，使函数成为合法生成器
            return
        
        first_waypoint = self.waypoints[0]
        self.nav_context["target_waypoint"] = first_waypoint
        self.get_logger().info(f"开始准备移动到第一个航点：{first_waypoint[:2]}")
        
        # ========== 步骤1：等待GPS和IMU初始化 ==========
        start_gps_time = self.get_clock().now()

        while not self.current_gps and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            gps_elapsed = (self.get_clock().now() - start_gps_time).nanoseconds / 1e9
            if gps_elapsed > RTK_CALIBRATION_TIMEOUT:
                self.get_logger().error("获取GPS初始位置超时，无法计算行驶朝向")
                return False
        self.get_logger().info(f"GPS初始位置获取成功：({self.current_gps[0]:.6f}, {self.current_gps[1]:.6f})")

        if self.enable_geofence:
            approach_start = self.latlon_to_utm(self.current_gps[1], self.current_gps[0])
            approach_end = self.latlon_to_utm(first_waypoint[1], first_waypoint[0])
            route_payload = self.geofence_payload or {}
            entry_payload = (
                self.geofence_entry_payload
                if self.geofence_entry_pending and self.geofence_entry_payload
                else {}
            )
            approach_payload = self._build_initial_approach_payload(
                route_payload, entry_payload
            )
            start_in_route = point_allowed_by_payload(approach_start, route_payload)
            start_in_entry = point_allowed_by_payload(approach_start, entry_payload)
            end_in_route = point_allowed_by_payload(approach_end, route_payload)
            end_in_entry = point_allowed_by_payload(approach_end, entry_payload)
            segment_allowed = segment_allowed_by_payload(
                approach_start, approach_end, approach_payload
            )
            if self.geofence_payload is None or not segment_allowed:
                entry_path = self.geofence_entry_area_path or os.path.join(
                    os.path.dirname(self.geofence_path),
                    "common_entry_area.fence.json",
                )
                self.get_logger().error(
                    "[电子围栏] 首点接入拒绝: "
                    f"起点路线围栏覆盖={start_in_route}, "
                    f"起点公共接入区域覆盖={start_in_entry}, "
                    f"首点路线围栏覆盖={end_in_route}, "
                    f"首点公共接入区域覆盖={end_in_entry}, "
                    f"直线全程覆盖={segment_allowed}, "
                    f"公共接入文件={entry_path}"
                )
                self.trip_geofence_stop("initial_approach_outside_allowed_region")
                yield (0.0, 0.0)
                return False
            self.get_logger().info("[电子围栏] 首点接入检查通过，使用当前位置重算方向")
        
        start_imu_time = self.get_clock().now()
        while not self.imu_initialized and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            imu_elapsed = (self.get_clock().now() - start_imu_time).nanoseconds / 1e9
            if imu_elapsed > IMU_CALIBRATION_TIMEOUT:
                self.get_logger().warn("IMU校准超时, 使用当前偏航角")
                break
        self.get_logger().info(f"IMU初始化完成，当前航向：{self.imu_yaw:.2f}°")
        
        # ========== 步骤2：初始航向对准（仅首次转向，后续用实时朝向角） ==========
        init_lon, init_lat = self.current_gps
        first_lon, first_lat, _ = first_waypoint
        initially_at_waypoint = (
            self.calc_distance_to_waypoint(first_waypoint) < INITIAL_MOVE_TOLERANCE
        )
        heading_aligned = initially_at_waypoint
        initial_direction = "FORWARD"
        last_heading = None
        if initially_at_waypoint:
            # 已在首点容差内时，首段方位没有可靠长度；先停车并确认RTK位置。
            self.get_logger().info(
                "初始位置已在第一个航点容差内，跳过初始直线与首段航向对准，"
                "停车确认后直接进行航点最终航向校准"
            )
            self.publish_stop_speed()
        else:
            initial_bearing = self.calculate_bearing(init_lat, init_lon, first_lat, first_lon)
            initial_distance = self.calc_distance_to_waypoint(first_waypoint)
            target_heading, initial_direction = select_initial_approach_heading(
                self.imu_yaw, initial_bearing, initial_distance
            )
            self.get_logger().info(
                f"公共区域起点→首航点接入方向：{initial_bearing:.2f}°，"
                f"距离={initial_distance:.2f}m，选择{initial_direction}，"
                f"车体航向={target_heading:.2f}°"
            )

            self.get_logger().info(f"开始初始航向对准：目标航向{target_heading:.2f}°")
            try:
                heading_aligned = yield from self._calibrate_with_boundary_retreat(
                    target_heading, first_waypoint, "初始航向对准", CalibOrigin.INITIAL_ALIGN)
            except Exception as e:
                self._pause_initial_heading_calibration_failure(f"执行异常: {e}")
                yield (0.0, 0.0)
                return False
            if heading_aligned:
                self.get_logger().info("初始航向对准完成, 开始实时纠偏直线行驶")
                last_heading = (target_heading + 180) % 360 - 180
                self.get_logger().info(f"记录初始旋转完成航向角：{last_heading:.2f}°")
            else:
                if self.nav_context.get("nav_state") != NavState.PAUSE:
                    self._pause_initial_heading_calibration_failure("校准超时且误差仍未达标")
                yield (0.0, 0.0)
                return False
        
        # ========== 步骤3：Stanley控制器直线行驶 ==========
        self._arrival_confirmation.reset()
        last_distance = 0.0
        consecutive_threshold = 5
        consecutive_count = 0
        arrival_hold_active = initially_at_waypoint
        last_arrival_gps_sequence = self.gps_update_sequence

        last_left_speed = None
        last_right_speed = None

        path_start = (init_lon, init_lat)
        path_end = (first_lon, first_lat)
        fixed_path_dir = self.calculate_path_bearing(init_lon, init_lat, first_lon, first_lat)
        self.get_logger().info(f"[Stanley] 初始路径：({init_lon:.6f}, {init_lat:.6f}) → ({first_lon:.6f}, {first_lat:.6f}), 方向={fixed_path_dir:.1f}°")

        while rclpy.ok():
            if not self._position_sample_trusted:
                consecutive_count = 0
                last_arrival_gps_sequence = self.gps_update_sequence
                self.publish_stop_speed()
                yield (0.0, 0.0)
                continue
            if self.boundary_correct_locked:
                yield self.get_boundary_correct_speed()
                continue
            current_lon, current_lat = self.current_gps
            current_pos = (current_lon, current_lat)
            target_lon, target_lat, target_heading = first_waypoint

            distance = self.calc_distance_to_waypoint(first_waypoint)
            arrival_confirmed = self._confirm_waypoint_arrival(first_waypoint)

            if abs(last_distance - distance) > 0.1:
                self.get_logger().debug(f"到第一个航点距离：{distance:.2f} m")
                last_distance = distance

            if distance < INITIAL_MOVE_TOLERANCE:
                arrival_hold_active = True

            if arrival_hold_active:
                # 命中阈值即发零速；仅新的车体中心RTK样本可推进确认计数。
                self.publish_stop_speed()
                if self.gps_update_sequence != last_arrival_gps_sequence:
                    last_arrival_gps_sequence = self.gps_update_sequence
                    if distance < INITIAL_MOVE_TOLERANCE:
                        consecutive_count = self._arrival_confirmation.count
                        self.get_logger().info(
                            f"距离达标, 新RTK样本连续计数："
                            f"{consecutive_count}/{consecutive_threshold}"
                        )
                    else:
                        consecutive_count = 0
                        self.get_logger().info(
                            "首点确认期间RTK样本离开距离阈值，保持停车并重新计数"
                        )
                        if initially_at_waypoint:
                            # 初始点实际在阈值外时，从最新位置重建有效路径段。
                            initially_at_waypoint = False
                            path_start = current_pos
                            fixed_path_dir = self.calculate_path_bearing(
                                current_lon, current_lat, first_lon, first_lat
                            )
                            self.get_logger().info(
                                f"当前位置距首点{distance:.2f}m，"
                                f"从新RTK位置恢复初始直线跟踪，方向={fixed_path_dir:.1f}°"
                            )
                        arrival_hold_active = False
                if arrival_confirmed:
                    self.geofence_entry_pending = False
                    self.get_logger().info(f"已到达第一个航点距离阈值：{distance:.2f} m")
                    target_waypoint_heading = self.get_path_heading(first_waypoint)
                    self.get_logger().info(f"开始最终航向校准：目标{target_waypoint_heading:.2f}°, 当前{self.imu_yaw:.2f}°")
                    self.nav_context["nav_state"] = NavState.WAYPOINT_CALIB
                    self.nav_context["calib_generator"] = None
                    final_aligned = yield from self._calibrate_with_boundary_retreat(
                        target_waypoint_heading, first_waypoint, "第一个航点最终校准",
                        CalibOrigin.WAYPOINT_FINAL)
                    self.nav_context["calib_generator"] = None
                    if not final_aligned:
                        if (self.nav_context.get("calib_rtk_quality_interrupted")
                                and self.nav_context.get("pause_reason") not in MANUAL_INTERVENTION_PAUSE_REASONS
                                and not self.geofence_latched):
                            self._pause_calibration_for_quality_loss(
                                "首点最终校准期间RTK定位或定向离开Fixed"
                            )
                        elif self.nav_context.get("nav_state") != NavState.PAUSE:
                            self._pause_initial_heading_calibration_failure("首点最终航向校准失败")
                        yield (0.0, 0.0)
                        return False
                    self.nav_context["post_calib_bearing_hold_pending"] = True
                    self.nav_context["target_waypoint"] = None
                    return True
                yield (0.0, 0.0)
                continue
            else:
                consecutive_count = 0
                last_arrival_gps_sequence = self.gps_update_sequence

            if distance < LOW_DISTANCE:
                speed_scale = max(0.3, distance / LOW_DISTANCE * 0.7)
                current_base_speed = LINEAR_SPEED_BASE * speed_scale
            else:
                speed_scale = 1.0
                current_base_speed = LINEAR_SPEED_BASE

            t = self._get_projection_ratio(current_pos, path_start, path_end)
            if (
                t > WAYPOINT_OVERSHOOT_MIN_PROJECTION
                and not self.nav_context.get("initial_recovery_pending")
                and self._waypoint_initial_recovery_needed(
                    current_pos, path_start, path_end, distance
                )
            ):
                self.nav_context["initial_recovery_pending"] = True
                self.publish_stop_speed()
                self.get_logger().warn(
                    f"[Stanley] 初始移动已越过首航点（距目标{distance:.2f}m），"
                    "停车确认后从当前位置重新规划接入方向"
                )
                yield (0.0, 0.0)
                continue
            if self.nav_context.get("initial_recovery_pending"):
                if not self._boundary_chassis_stopped():
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    continue
                if self.enable_geofence and (
                    self.geofence_payload is None or not segment_allowed_by_payload(
                        self.latlon_to_utm(current_lat, current_lon),
                        self.latlon_to_utm(first_lat, first_lon),
                        self.geofence_payload,
                    )
                ):
                    self.trip_geofence_stop("initial_recovery_outside_allowed_region")
                    yield (0.0, 0.0)
                    return False

                self.nav_context["initial_recovery_pending"] = False
                recovery_bearing = self.calculate_bearing(
                    current_lat, current_lon, first_lat, first_lon
                )
                recovery_heading, initial_direction = select_geofence_recovery_heading(
                    self.imu_yaw, recovery_bearing
                )
                path_start = current_pos
                fixed_path_dir = recovery_bearing
                self.get_logger().warn(
                    f"[Stanley] 首点越点恢复选择{initial_direction}，"
                    f"车体目标航向={recovery_heading:.1f}°，重新执行航向对准"
                )
                heading_aligned = yield from self._calibrate_with_boundary_retreat(
                    recovery_heading, first_waypoint, "首点越点恢复航向对准",
                    CalibOrigin.FORCE_BEARING,
                )
                if not heading_aligned:
                    self._pause_initial_heading_calibration_failure(
                        "首点越点恢复航向校准失败"
                    )
                    yield (0.0, 0.0)
                    return False
                arrival_hold_active = False
                last_distance = distance
                self.get_logger().info(
                    "首点越点恢复航向对准完成，继续从当前位置跟踪首航点"
                )
                continue
            lateral_error = self.calculate_lateral_error(current_pos, path_start, path_end)
            current_base_speed = self._speed_for_lateral_error_growth(
                current_base_speed, lateral_error
            )
            # 首点最后30cm只确认位置，不再追逐实时目标方位，避免
            # force_bearing 在目标附近随厘米级RTK噪声形成航向极限环。
            near_first_waypoint = distance < 0.30
            if near_first_waypoint and self.nav_context.get("force_bearing_mode"):
                self.nav_context["force_bearing_mode"] = False
                self.nav_context["force_bearing_target"] = None
                self.nav_context["force_bearing_recalib_count"] = 0
                self.nav_context["force_bearing_min_distance"] = float("inf")
                self.nav_context["angle_abnormal_count"] = 0
                self.nav_context["waypoint_recalib_count"] = 0
                self.get_logger().info(
                    f"[Stanley] 首点距离{distance:.2f}m，退出force_bearing，"
                    "保持固定接入方向等待位置确认"
                )
            if self.nav_context.get("force_bearing_mode") and not near_first_waypoint:
                current_bearing = self.calculate_bearing(current_lat, current_lon, first_lat, first_lon)
                self.nav_context["force_bearing_target"] = current_bearing
                recovery_heading = self.normalize_angle(
                    current_bearing + (180.0 if initial_direction == "BACKWARD" else 0.0)
                )
                bearing_err = abs(self.normalize_angle(recovery_heading - self.imu_yaw))
                if bearing_err > 15.0:
                    self.nav_context["force_bearing_recalib_count"] += 1
                    if self.nav_context["force_bearing_recalib_count"] > FORCE_BEARING_MAX_RECALIB:
                        self.get_logger().error(
                            f"[Stanley] force_bearing 原地对准反复触发{self.nav_context['force_bearing_recalib_count']}次"
                            f"（疑似极限环），暂停导航等待人工介入"
                        )
                        self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                        self.nav_context["calib_generator"] = None
                        self.nav_context["nav_state"] = NavState.PAUSE
                        self.nav_context["pre_pause_state"] = NavState.INITIAL_MOVE
                        self.nav_context["pause_reason"] = "force_bearing_limit_cycle"
                        self.nav_context["manual_intervention_seen"] = False
                        self.nav_context["brush_active"] = self.brush_active
                        self.nav_running = False
                        self.publish_nav_state(NavState.PAUSE)
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        return False
                    self.get_logger().warn(
                        f"[Stanley] force_bearing 航向偏差{bearing_err:.1f}°>15°，原地旋转对准{recovery_heading:.1f}°")
                    aligned = yield from self._calibrate_with_boundary_retreat(
                        recovery_heading, first_waypoint, "初始force_bearing原地对准")
                    if not aligned:
                        if self.nav_context.get("nav_state") != NavState.PAUSE:
                            self._pause_initial_heading_calibration_failure("首点方位恢复校准失败")
                        yield (0.0, 0.0)
                        return False
                    continue
                if self._force_bearing_diverging(distance):
                    self.get_logger().error(
                        f"[Stanley] force_bearing 持续背离目标（距最近点+{FORCE_BEARING_DIVERGE_DIST}m超"
                        f"{FORCE_BEARING_DIVERGE_COUNT}帧，当前{distance:.2f}m），暂停导航等待人工介入"
                    )
                    self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                    self.nav_context["calib_generator"] = None
                    self.nav_context["nav_state"] = NavState.PAUSE
                    self.nav_context["pre_pause_state"] = NavState.INITIAL_MOVE
                    self.nav_context["pause_reason"] = "force_bearing_diverge"
                    self.nav_context["manual_intervention_seen"] = False
                    self.nav_context["brush_active"] = self.brush_active
                    self.nav_running = False
                    self.publish_nav_state(NavState.PAUSE)
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    return False
                path_direction = current_bearing
            elif self.nav_context.get("bearing_mode_locked"):
                path_direction = self.calculate_bearing(current_lat, current_lon, first_lat, first_lon)
            else:
                path_direction = fixed_path_dir

            if initial_direction == "BACKWARD":
                control_path_start, control_path_end = path_start, path_end
                control_heading = self.normalize_angle(self.imu_yaw + 180.0)
            else:
                control_path_start, control_path_end = path_start, path_end
                control_heading = self.imu_yaw
            left_speed, right_speed = self.stanley_steering_control(
                current_pos=current_pos,
                current_heading=control_heading,
                path_start=control_path_start,
                path_end=control_path_end,
                path_direction=path_direction,
                velocity=current_base_speed,
                distance_to_target=distance,
                bearing_only=self.nav_context.get("force_bearing_mode", False),
                drive_direction=initial_direction,
            )
            if initial_direction == "BACKWARD":
                left_speed, right_speed = right_speed, left_speed

            heading_err = self.normalize_angle(path_direction - control_heading)
            # force_bearing_mode 时航向误差来自侧向接近目标，非 IMU 异常，跳过重校准
            in_bearing_mode = self.nav_context.get("force_bearing_mode", False)
            if abs(heading_err) > HEADING_ABNORMAL_THRESHOLD and not near_first_waypoint:
                if not in_bearing_mode and not self.boundary_correct_locked:
                    self.nav_context["angle_abnormal_count"] += 1
                    if self.heading_abnormal_start_time is None:
                        self.heading_abnormal_start_time = time.monotonic()
                else:
                    self.nav_context["angle_abnormal_count"] = 0
                    self.heading_abnormal_start_time = None
                    self.heading_timed_out = False
            else:
                self.nav_context["angle_abnormal_count"] = 0
                self.heading_abnormal_start_time = None
                self.heading_timed_out = False

            # 连续航向异常触发即时重校准；同航点≥2次则切换到方位角直行模式
            if self.nav_context["angle_abnormal_count"] >= ANGLE_ABNORMAL_COUNT:
                self.nav_context["waypoint_recalib_count"] += 1
                self.get_logger().warn(
                    f"[Stanley] 航向异常持续{self.nav_context['angle_abnormal_count']}帧："
                    f"hdg_err={heading_err:.1f}°，同航点第{self.nav_context['waypoint_recalib_count']}次校准"
                )
                self.nav_context["angle_abnormal_count"] = 0
                if self.nav_context["waypoint_recalib_count"] >= 2:
                    self.nav_context["force_bearing_mode"] = True
                    self.heading_abnormal_start_time = None
                    self.heading_timed_out = False
                    fixed_bearing = self.calculate_bearing(current_lat, current_lon, first_lat, first_lon)
                    self.nav_context["force_bearing_target"] = fixed_bearing
                    recovery_heading = self.normalize_angle(
                        fixed_bearing + (180.0 if initial_direction == "BACKWARD" else 0.0)
                    )
                    self.nav_context["calib_target_heading"] = recovery_heading
                    self.get_logger().warn(
                        f"[Stanley] 同航点≥2次航向异常，先原地旋转校准到车体航向{recovery_heading:.1f}°，再直行"
                    )
                    aligned = yield from self._calibrate_with_boundary_retreat(
                        recovery_heading, first_waypoint, "初始航向异常方位校准")
                    if not aligned:
                        if self.nav_context.get("nav_state") != NavState.PAUSE:
                            self._pause_initial_heading_calibration_failure("首点航向异常方位校准失败")
                        yield (0.0, 0.0)
                        return False
                    continue
                aligned = yield from self._calibrate_with_boundary_retreat(
                    self.normalize_angle(path_direction + (180.0 if initial_direction == "BACKWARD" else 0.0)),
                    first_waypoint, "初始航向异常路径校准")
                if not aligned:
                    if self.nav_context.get("nav_state") != NavState.PAUSE:
                        self._pause_initial_heading_calibration_failure("首点航向异常路径校准失败")
                    yield (0.0, 0.0)
                    return False
                continue

            left_speed, right_speed = self._apply_travel_boundary(left_speed, right_speed)
            if left_speed != last_left_speed or right_speed != last_right_speed:
                lateral_err = self.calculate_lateral_error(current_pos, path_start, path_end)
                self.get_logger().debug(
                    f"[Stanley] 初始移动：left={left_speed:.2f}, right={right_speed:.2f}, "
                    f"base={current_base_speed:.2f}, scale={speed_scale:.2f}, "
                    f"lat_err={lateral_err:.3f}m, hdg_err={heading_err:.1f}°, path_dir={path_direction:.1f}°, t={t:.3f}"
                )
            last_left_speed = left_speed
            last_right_speed = right_speed

            yield (left_speed, right_speed)

        return False

    def reset_imu_calibration(self):
        """重置IMU校准状态, 用于在切换模式后重新校准"""
        self.imu_initialized = False
        self.imu_calibration_offset = 0.0
        self.get_logger().info("IMU校准状态已重置")

    def reset_nav_context(self):
        """重置导航状态"""
        self._cancel_geofence_planner_state()
        self.current_waypoint_idx = 0
        self.stanley_path_start = None
        self.stanley_path_direction = None
        self._reset_ultrasonic_suppression_runtime()
        self._reset_boundary_cycle_tracking()
        self.nav_context = {
            "nav_state": NavState.IDLE,
            "target_waypoint": None,
            "calib_generator": None,
            "last_distance": 0.0,
            "last_target_heading": 0.0,
            "pre_pause_state": None,
            "pause_reason": None,
            "manual_intervention_seen": False,
            "angle_abnormal_count": 0,
            "is_angle_recalib": False,
            "waypoint_recalib_count": 0,
            "waypoint_effective_heading": None,
            "force_bearing_mode": False,
            "slope_recovery_active": False,
            "force_bearing_target": None,
            "force_bearing_recalib_count": 0,
            "force_bearing_min_distance": float('inf'),
            "force_bearing_align_last_time": None,
            "force_bearing_align_last_distance": None,
            "distance_increase_count": 0,
            "waypoint_min_distance": float("inf"),
            "waypoint_distance_growth_count": 0,
            "waypoint_divergence_last_sequence": None,
            "waypoint_recovery_active": False,
            "waypoint_recovery_aligned": False,
            "waypoint_recovery_direction": None,
            "recovery_leg": None,
            "waypoint_recovery_intermediate": None,
            "waypoint_recovery_leg_clearance_m": None,
            "waypoint_recovery_leg_clearances": None,
            "waypoint_recovery_leg_target": None,
            "waypoint_recovery_outside_leg": False,
            "waypoint_recovery_brush_held_off": False,
            "geofence_recovery_path": None,
            "geofence_recovery_path_index": 0,
            "geofence_post_calib_plan_state": None,
            "geofence_post_calib_plan_failure_key": None,
            "geofence_post_calib_plan_result": None,
            "geofence_path_retry_count": 0,
            "geofence_path_retry_until": 0.0,
            "geofence_path_blocked_reason": None,
            "geofence_path_blocked_terminal": False,
            "geofence_path_blocked_geometry_key": None,
            "degenerate_escape_active": False,
            "degenerate_escape_target": None,
            "degenerate_escape_bearing": None,
            "degenerate_escape_leg_m": None,
            "degenerate_escape_start_pos": None,
            "degenerate_escape_deadline": None,
            "degenerate_escape_attempts": 0,
            "geofence_path_blocked_wait_log_time": 0.0,
            "geofence_auto_recovery_attempts": 0,
            "geofence_auto_recovery_pending": False,
            "geofence_auto_recovery_stop_issued": False,
            "geofence_auto_recovery_due": 0.0,
            "geofence_auto_recovery_reason": None,
            "geofence_auto_recovery_started": None,
            "geofence_auto_recovery_progress_origin": None,
            "geofence_auto_recovery_progress_sequence": None,
            "geofence_auto_recovery_request_sent": False,
            "geofence_auto_recovery_request_last_sent": 0.0,
            "geofence_auto_recovery_exhausted_logged": False,
            "geofence_auto_recovery_terminal": False,
            "geofence_recovery_requires_motion": False,
            "initial_recovery_pending": False,
            "skip_rejoin_pending": False,
            "skip_rejoin_origin": None,
            "skip_rejoin_waypoint_idx": None,
            "bearing_mode_locked": False,
            "brush_active": False,  # 滚刷是否激活
            "calib_retry_count": 0,
            "calib_realign_count": 0,
            "calib_slip_compensation_active": False,
            "post_calib_bearing_hold_pending": False,
            "post_calib_bearing_hold_active": False,
            "post_calib_bearing_hold_start_time": None,
            "post_calib_bearing_hold_start_distance": None,
            "post_calib_bearing_hold_target": None,
            "post_calib_handoff_waypoint_idx": None,
            "post_calib_handoff_lateral_abs": None,
            "post_calib_lateral_recovery_active": False,
            "post_calib_lateral_recovery_tier": None,
            "post_calib_large_slip_recalibration_done": False,
            "post_calib_large_slip_recalibration_waypoint": None,
            "post_calib_lateral_recovery_limited_active": False,
            "post_calib_lateral_recovery_start_time": None,
            "post_calib_lateral_recovery_motion_start_time": None,
            "post_calib_recovery_blocked_straight_active": False,
            "post_calib_recovery_blocked_straight_waypoint": None,
            "post_calib_lateral_recovery_start_distance": None,
            "post_calib_lateral_recovery_correction_deg": 0.0,
            "post_calib_lateral_recovery_lateral_error": None,
            "post_calib_lateral_recovery_failed": False,
            "post_calib_lateral_recovery_initial_error": None,
            "post_calib_lateral_recovery_samples": 0,
            "post_calib_lateral_recovery_sample_seq": None,
            "post_calib_lateral_recovery_max_heading_deg": (
                POST_CALIB_LATERAL_RECOVERY_MAX_HEADING_DEG
            ),
            "waypoint_slip_recovery_active": False,
            "waypoint_slip_recovery_retry_count": 0,
            "waypoint_slip_recovery_deadline": None,
            "waypoint_slip_recovery_trigger_gps": None,
            "waypoint_slip_recovery_segment_start": None,
            "waypoint_slip_recovery_segment_direction": None,
            "waypoint_slip_recovery_max_displacement": 0.0,
            "waypoint_slip_recovery_motion_observed": False,
            "waypoint_slip_feedback_missing_count": 0,
            "waypoint_slip_failure_reason": None,
            "traction_loss_since": None,
            "calib_target_heading": None,
            "calib_resume_target_heading": None,
            "calibration_active": False,
            "calib_origin": None,
            "calib_edge_turn_brush_off": False,
            "edge_turn_brush_reverse_hold_pending": False,
            "edge_turn_brush_reverse_hold_active": False,
            "edge_turn_brush_reverse_hold_start_gps": None,
            "edge_turn_brush_reverse_hold_start_time": None,
            "edge_turn_brush_reverse_hold_until_waypoint": None,
            "retreat_enabled": False,
            "retreat_active": False,
            "retreat_phase": RetreatPhase.IDLE,
            "retreat_anchor": None,
            "retreat_drive_mode": None,
            "retreat_target_heading": None,
            "retreat_resume_pending": False,
            "bridge_entry_direction": None,
        }
        self.heading_abnormal_start_time = None  # 重置航向异常计时
        self.heading_timed_out = False
        self.return_to_loading_added = False  # 重置出仓点追加标志
        self.brush_active = False  # 重置滚刷状态
        self._last_brush_drive_direction = "FORWARD"
        self.is_boundary_triggered = False
        self.boundary_correct_state = BoundaryCorrectState.IDLE
        self.boundary_correct_start_time = None
        self.boundary_correct_direction = None
        self.boundary_correct_locked = False
        self.boundary_active_since = None
        self.boundary_clear_since = None
        self.boundary_active_signature = None
        self.boundary_trigger_yaw = 0.0
        self.boundary_slow_since = None
        self.boundary_slow_sensor = None
        self.boundary_correction_start_time = None
        self._reset_boundary_cycle_tracking()
        self.confirmed_sensors.clear()
        self.blocked_directions.clear()
            # 重置后退纠正相关计数器
        self.last_distance_for_backup = 0.0
        self.distance_increase_count = 0
            # ========== 新增：重置所有信号过滤缓存 ==========
        if hasattr(self, 'gps_cache'):
            self.gps_cache.clear()
        if hasattr(self, 'distance_cache'):
            self.distance_cache.clear()
        if hasattr(self, 'heading_cache'):
            self.heading_cache.clear()
        # 后退纠正计数器重置
        if hasattr(self, 'last_distance_for_backup'):
            self.last_distance_for_backup = 0.0
        if hasattr(self, 'distance_increase_count'):
            self.distance_increase_count = 0
        # self.get_logger().info("RTK导航状态已重置")

    def load_pending_path_after_task(self):
        """任务COMPLETED并重置为IDLE后，加载下一条路径，等待下一次UNLOADING启动。"""
        if not self.pending_next_path_file:
            return

        next_file = self.pending_next_path_file
        self.pending_next_path_file = None
        self.get_logger().info(f"[RTKNav] 任务收尾完成，切换到下一次清扫路径: {next_file}")

        self.cross_file_last_waypoint = None
        self.waypoints = []
        self.waypoint_areas = []
        self.nav_context["skip_rejoin_pending"] = False
        self.nav_context["skip_rejoin_origin"] = None
        self.nav_context["skip_rejoin_waypoint_idx"] = None
        self.current_cleaning_area = ""
        self.update_cleaning_area(force=True)
        self.current_waypoint_idx = 0
        self.return_to_loading_added = False
        self.brush_start_indices.clear()
        self.brush_stop_indices.clear()
        self.brush_active = False
        self.rtk_path_file = next_file
        self.path_dir = os.path.dirname(self.rtk_path_file)
        self.progress_path = os.path.join(self.path_dir, ".rtk_nav_progress.json")

        if self.load_waypoints_from_file(self.rtk_path_file):
            self.nav_context["nav_state"] = NavState.IDLE
            self.nav_context["pre_pause_state"] = None
            self.publish_nav_state(NavState.IDLE)
            self.publish_current_route_id()
            self.waiting_for_next_unloading = True
            self.get_logger().info(f"[RTKNav] 下一次清扫路径已加载，共 {len(self.waypoints)} 个航点，等待下一次UNLOADING后启动")
        else:
            self.get_logger().error(f"[RTKNav] 下一次清扫路径加载失败: {next_file}")

    def finish_navigation_task(self):
        """统一处理任务完成后的停车、状态重置和下一路径预加载。"""
        has_pending_path = self.pending_next_path_file is not None
        self.rtk_error_code = 0
        self.update_rtk_error_status(0, force=True)
        self.geofence_latched = False
        self.geofence_outside_count = 0
        self.geofence_recovery_active = False
        self.geofence_recovery = None
        self.publish_geofence_recovery_ready(False)
        self._publish_geofence_recovery_active(False)
        self.nav_context["nav_state"] = NavState.COMPLETED
        self.publish_nav_state(NavState.COMPLETED)
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.brush_active = False
        self.publish_stop_speed()
        self.reset_nav_context()
        self.publish_nav_state(NavState.IDLE)
        self._clear_progress_snapshot()
        self.get_logger().info("[ROSNode] 导航COMPLETED收尾完成，已清理上下文并发布IDLE")
        if has_pending_path:
            self.load_pending_path_after_task()
        else:
            self.waypoints = []
            self.waypoint_areas = []
            self.current_cleaning_area = ""
            self.update_cleaning_area(force=True)
            self.waiting_for_next_unloading = True
            self.get_logger().info("[RTKNav] 没有下一条清扫路径，已清空当前航点并等待退出AUTO_CLEANING")

    # ================== 原有控制模式检查 + 多点导航生成器 ==================
    def check_control_mode(self) -> bool:
        """
        检查当前控制模式, 若切换为遥控器模式, 暂停导航
        返回：True=保持RTK模式, False=已切换为遥控器模式
        """
        # if self.current_control_mode == ControlMode.REMOTE:
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            self.get_logger().info("[ROSNode] 切换到遥控器控制模式, 暂停RTK导航（保存上下文）")
            # 发布停止速度
            self.publish_stop_speed()
            self.nav_running = False
            return False
        return True

    def _is_manual_intervention_pause(self) -> bool:
        return (
            self.nav_context.get("nav_state") == NavState.PAUSE
            and self.nav_context.get("pause_reason") in MANUAL_INTERVENTION_PAUSE_REASONS
        )

    def manual_intervention_ack_callback(self, msg: String) -> None:
        if msg.data.strip() != "CONFIRM" or not self._is_manual_intervention_pause():
            return
        # 底盘保持HOLD即已收到零速指令，不再要求实测轮速达到停稳判据：
        # 静止时电机可能停发反馈、残留采样值也可能在0.01~0.05m/s抖动，
        # 按实测轮速判定会让人工确认被永久拒绝（2026-12-11 现场：
        # 连续6次"人工确认被拒绝：请保持HOLD并等待底盘停稳反馈"，
        # 人工无法放行，只能重启服务）。
        if (self.geofence_latched or self.last_state != "HOLD"
                or self.current_control_mode == ControlMode.AUTO_CLEANING):
            linear, angular = getattr(
                self, "_boundary_drive_velocity", (float("nan"), float("nan"))
            )
            self.get_logger().warn(
                f"[RTKNav] 人工确认被拒绝：需底盘HOLD且非AUTO"
                f"（当前{self.last_state or '未知'}，"
                f"围栏锁存={self.geofence_latched}，"
                f"v={linear:+.3f}m/s w={angular:+.3f}rad/s）"
            )
            return
        cleared_terminal = False
        if self.nav_context.get("post_calib_recovery_terminal", False):
            # 终态只能由人工确认或人工移动解除。
            self.nav_context["post_calib_recovery_terminal"] = False
            self.nav_context["post_calib_recovery_phase"] = (
                POST_CALIB_RECOVERY_PHASE_IDLE
            )
            self.nav_context["post_calib_recovery_retry_count"] = 0
            self.nav_context["post_calib_recovery_retry_due"] = 0.0
            self.nav_context["post_calib_recovery_wait_logged"] = False
            self.nav_context["post_calib_brush_resume_pending"] = False
            self.nav_context["post_calib_brush_resume_position"] = None
            self.nav_context["post_calib_brush_hold_off"] = False
            self.clear_rtk_error_bits(ERROR_CALIB_TIMEOUT)
            cleared_terminal = True
        self.nav_context["manual_intervention_seen"] = True
        self.publish_nav_state(NavState.PAUSE)
        self.publish_nav_context()
        if cleared_terminal:
            self.get_logger().info(
                "[校准后回线] 人工确认完成，已清除终态并允许重新进入AUTO"
            )
        self.get_logger().info("[RTKNav] 已收到人工处理确认，等待重新进入AUTO_CLEANING")

    def _resume_manual_intervention_pause(self) -> bool:
        """人工处理完成后，从当前航点重新进入WAYPOINT_MOVE。"""
        if not self._is_manual_intervention_pause():
            return False
        if not self.nav_context.get("manual_intervention_seen", False):
            return False
        if not (0 <= self.current_waypoint_idx < len(self.waypoints)):
            self.get_logger().error(
                f"[RTKNav] 人工暂停无法恢复：航点索引{self.current_waypoint_idx}无效，"
                f"航点总数={len(self.waypoints)}"
            )
            return False

        pause_reason = self.nav_context.get("pause_reason")
        if pause_reason == "waypoint_recovery_diverge":
            if not self._position_sample_trusted or not self._rebuild_manual_recovery_segment():
                return False
        if pause_reason == POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON:
            if (
                self.nav_context.get("post_calib_recovery_terminal", False)
                or int(self.nav_context.get(
                    "post_calib_recovery_retry_count", 0
                ) or 0) > 1
            ):
                self.get_logger().error(
                    "[RTKNav] 校准后横向回线重试已耗尽，拒绝再次恢复"
                )
                return False
            if self.last_state != "HOLD":
                self.get_logger().warn(
                    "[RTKNav] 校准后横向回线恢复被拒绝：底盘未保持HOLD"
                )
                return False
        if pause_reason == "geofence_stop":
            if not self.check_geofence_position():
                self.get_logger().error("[电子围栏] 当前位置仍不在允许区域，拒绝复位")
                return False
            self.geofence_latched = False
            self.geofence_outside_count = 0
            self.publish_geofence_recovery_ready(False)

        # 人工暂停期间目标上下文可能被状态切换清空。当前航点索引仍然
        # 有效时先恢复目标，避免恢复门控因 target_waypoint 缺失永久 blocked。
        if self.nav_context.get("target_waypoint") is None:
            self.nav_context["target_waypoint"] = self.waypoints[
                self.current_waypoint_idx
            ]

        decision = self._motion_resume_gate(time.monotonic())
        if (
            decision == "calibrate"
            and pause_reason != POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON
        ):
            # 人工移动后通常无法直接满足航向/横向门控；先原地校准到当前
            # 路径方向，再回到正常恢复流程。校准后横向回线失败仍按原
            # 专用流程处理，避免用航向校准替代横向回线。
            if self._gate_resume_or_start_calibration(
                time.monotonic(), f"人工暂停恢复({pause_reason})"
            ):
                self.nav_context["manual_intervention_seen"] = False
                return True
        if decision != "ok" and not (
            pause_reason == POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON
            and decision == "calibrate"
        ):
            self._log_resume_gate_blocked(
                time.monotonic(), "人工暂停恢复", decision
            )
            return False
        if decision == "calibrate":
            self.get_logger().info(
                "[RTKNav] 校准后横向回线失败恢复进入航向校准，不等待人工重复确认"
            )
        if self._prepare_waypoint_move_resume() is None:
            self.get_logger().error(
                f"[RTKNav] 人工暂停无法恢复：航点索引{self.current_waypoint_idx}无效，"
                f"航点总数={len(self.waypoints)}"
            )
            return False
        # 人工暂停恢复会清除暂停期间缓存的 brush_active，按当前航点标记
        # 重新计算滚刷状态，避免车轮恢复后滚刷仍保持关闭。
        self.check_and_control_brush()
        self.nav_context["brush_active"] = self.brush_active
        self.publish_nav_state(NavState.WAYPOINT_MOVE)
        self.get_logger().info(
            f"[RTKNav] 人工处理完成，解除{pause_reason}锁定，"
            f"从航点{self.current_waypoint_idx}重新进入WAYPOINT_MOVE"
        )
        return True

    def _prepare_waypoint_move_resume(self):
        """重置暂停/校准上下文，准备从当前航点继续WAYPOINT_MOVE。"""
        if not (0 <= self.current_waypoint_idx < len(self.waypoints)):
            return None
        manual_segment_ready = bool(
            self.nav_context.pop("manual_recovery_segment_ready", False)
        )
        manual_overshoot = bool(
            self.nav_context.pop("manual_recovery_overshoot", False)
        )
        target_waypoint = self.waypoints[self.current_waypoint_idx]
        self._reset_heading_abnormal_tracking()
        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["target_waypoint"] = target_waypoint
        self.nav_context["calib_generator"] = None
        self.nav_context["calib_target_heading"] = None
        self.nav_context["calib_resume_target_heading"] = None
        self.nav_context["calibration_active"] = False
        self.nav_context["calib_origin"] = None
        self.nav_context["retreat_enabled"] = False
        self._clear_retreat_context()
        self.nav_context["calib_retry_count"] = 0
        self.nav_context["calib_realign_count"] = 0
        self.nav_context["calib_prebias_waypoint"] = None
        self.nav_context["calib_slip_start"] = None
        self.nav_context["calib_slip_compensation_active"] = False
        self.nav_context["waypoint_slip_recovery_active"] = False
        self.nav_context["waypoint_slip_recovery_retry_count"] = 0
        self.nav_context["waypoint_slip_recovery_deadline"] = None
        self.nav_context["waypoint_slip_recovery_trigger_gps"] = None
        self.nav_context["waypoint_slip_failure_reason"] = None
        self.nav_context["angle_abnormal_count"] = 0
        self.nav_context["is_angle_recalib"] = False
        self.nav_context["waypoint_recalib_count"] = 0
        self.nav_context["force_bearing_mode"] = False
        self.nav_context["force_bearing_target"] = None
        self.nav_context["force_bearing_recalib_count"] = 0
        self.nav_context["force_bearing_min_distance"] = float('inf')
        self.nav_context["distance_increase_count"] = 0
        self.nav_context["waypoint_min_distance"] = float("inf")
        self.nav_context["waypoint_distance_growth_count"] = 0
        self.nav_context["waypoint_divergence_last_sequence"] = None
        self.nav_context["waypoint_recovery_active"] = False
        self.nav_context["waypoint_recovery_aligned"] = False
        self.nav_context["waypoint_recovery_direction"] = None
        self.nav_context["waypoint_recovery_pending"] = False
        self.nav_context["waypoint_projection_pending"] = False
        self.nav_context["rejoin_line_start"] = None
        self.nav_context["recovery_leg"] = None
        self.nav_context["waypoint_low_clearance_active"] = False
        self.nav_context["waypoint_recovery_brush_held_off"] = False
        self.nav_context["waypoint_recovery_overshoot"] = False
        self.nav_context["initial_recovery_pending"] = False
        self.nav_context["bearing_mode_locked"] = False
        self.nav_context["pre_pause_state"] = None
        self.nav_context["pause_reason"] = None
        self.nav_context["manual_intervention_seen"] = False
        self._reset_boundary_correction()
        self._reset_boundary_cycle_tracking()

        if not manual_segment_ready or manual_overshoot:
            self.stanley_path_start = None
            self.stanley_path_direction = None
        if self.current_waypoint_idx > 0:
            self.last_waypoint_cache = self.waypoints[self.current_waypoint_idx - 1]
        else:
            # 航点0没有前置航点，下一轮以当前GPS作为Stanley路径起点。
            self.last_waypoint_cache = None
        if manual_overshoot:
            self.nav_context["waypoint_recovery_brush_held_off"] = True
            self.nav_context["waypoint_recovery_pending"] = True
            self.nav_context["waypoint_recovery_overshoot"] = True

        self.heading_abnormal_start_time = None
        self.heading_timed_out = False
        self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
        self.multi_waypoint_generator = None
        self.nav_running = False
        return target_waypoint

    def _rebuild_manual_recovery_segment(self) -> bool:
        """人工解除越点背离后，按上一航点重建当前航段基准。

        越点恢复通常发生在距目标很近的位置。此时用当前位置到目标点的
        方位会被厘米级横向偏差放大，人工转向后反而会得到错误的短基线。
        复用正常航段的上一航点→当前目标方向，避免恢复后再次进入错误的
        force-bearing/Stanley 方向切换。
        """
        if not (0 <= self.current_waypoint_idx < len(self.waypoints)):
            return False
        target = self.waypoints[self.current_waypoint_idx]
        if self.current_waypoint_idx > 0:
            start = self.waypoints[self.current_waypoint_idx - 1]
        elif self.cross_file_last_waypoint:
            start = self.cross_file_last_waypoint
        elif self.current_gps:
            start = (self.current_gps[0], self.current_gps[1], 0.0)
        else:
            return False
        segment_start = (float(start[0]), float(start[1]))
        segment_end = (float(target[0]), float(target[1]))
        if not self.current_gps:
            return False
        a = self.latlon_to_utm(*segment_start[::-1])
        b = self.latlon_to_utm(*segment_end[::-1])
        point = self.latlon_to_utm(*self.current_gps[::-1])
        length = math.dist(a, b)
        past_end = (sum((x - end) * (end - begin) for x, begin, end in zip(point, a, b))
                    / length if length > 1e-9 else math.dist(point, b))
        self.nav_context["manual_recovery_overshoot"] = False
        if past_end > RTK_WAYPOINT_TOLERANCE:
            self.nav_context["manual_recovery_segment_ready"] = False
            self.nav_context["manual_recovery_overshoot"] = True
            self.stanley_path_start = None
            self.stanley_path_direction = None
            self.get_logger().info(
                f"[RTKNav] 人工越点恢复保持越点模式：越过终点{past_end:.2f}m，"
                "重新选择前进/倒车恢复航向，不直接进入Stanley"
            )
            return True
        self.last_waypoint_cache = start
        self._reset_waypoint_tracking()
        self.stanley_path_start = segment_start
        self.stanley_path_direction = self.calculate_path_bearing(
            segment_start[0], segment_start[1], segment_end[0], segment_end[1]
        )
        self.nav_context["manual_recovery_segment_ready"] = True
        self.get_logger().info(
            f"[RTKNav] 人工越点恢复重建航段："
            f"({start[0]:.6f},{start[1]:.6f}) → "
            f"({target[0]:.6f},{target[1]:.6f})，"
            f"方向={self.stanley_path_direction:.1f}°"
        )
        return True

    def multi_waypoint_nav_generator(self, resume: bool = False):
        """
        多点RTK导航生成器（适配ROS2定时器回调）
        每次yield返回左右轮速度, 支持中断恢复
        """
        self._arrival_confirmation.reset()
        # 1. 初始化/恢复导航状态
        if resume:
            current_nav_state = self.nav_context["nav_state"]
            if self.nav_context.get("waypoint_recovery_active"):
                self.nav_context["waypoint_recovery_aligned"] = False
                self.nav_context["waypoint_recovery_brush_held_off"] = True
                leg = self.nav_context.get("recovery_leg")
                if leg:
                    leg["turn_target"] = None
            pause_reason = self.nav_context.get("pause_reason", "")
            
            # 处理暂停状态恢复：检查故障条件是否已清除
            if current_nav_state == NavState.PAUSE:
                if pause_reason == GEOFENCE_PATH_BLOCKED_PAUSE_REASON:
                    if time.monotonic() < float(
                            self.nav_context.get("geofence_path_retry_until", 0.0)
                    ):
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        return
                    current_nav_state = self.nav_context.get(
                        "pre_pause_state", NavState.WAYPOINT_MOVE
                    )
                    self.nav_context["nav_state"] = current_nav_state
                    self.nav_context["pause_reason"] = None
                    self.nav_context["pre_pause_state"] = None
                    self.get_logger().info(
                        f"[电子围栏] 候选恢复路线第{int(self.nav_context.get('geofence_path_retry_count', 0))}次重规划"
                    )
                    pause_reason = None
                if pause_reason in MANUAL_INTERVENTION_PAUSE_REASONS:
                    self.get_logger().error(
                        f"[ROSNode] {pause_reason}为人工介入锁定暂停，"
                        "拒绝自动恢复；请先切出AUTO_CLEANING处理，再重新进入AUTO_CLEANING"
                    )
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    return
                fault_active = False
                if pause_reason == "heading_timeout" and self.heading_timed_out:
                    self.get_logger().warn("[ROSNode] 航向超时仍活跃，保持PAUSE等待航向恢复")
                    fault_active = True
                elif pause_reason == "rtk_not_fixed" and not self.rtk_solution_ready:
                    self.get_logger().warn(
                        f"[ROSNode] RTK未就绪(position={self.last_gps_status}, "
                        f"orientation={self.last_orientation_status}, "
                        f"gga_valid={self.position_data_valid})，保持PAUSE"
                    )
                    fault_active = True
                elif pause_reason == "rtk_timeout" and self.rtk_data_timed_out:
                    self.get_logger().warn("[ROSNode] RTK数据超时仍活跃，保持PAUSE等待数据恢复")
                    fault_active = True

                if not fault_active:
                    pre_pause_state = self.nav_context.get("pre_pause_state", NavState.WAYPOINT_MOVE)
                    current_nav_state = pre_pause_state
                    self.nav_context["nav_state"] = current_nav_state

            # 撤退未完成时优先从当前位置重新规划，不能覆盖为普通校准。
            if self.nav_context.get("retreat_active"):
                self.nav_context["retreat_resume_pending"] = True
                self.nav_context["calibration_active"] = False
                self.get_logger().info("[RTKNav] RTK恢复：保留撤退上下文，从当前位置重新规划")
            # 新增：恢复校准状态时，重新初始化校准生成器
            elif current_nav_state == NavState.WAYPOINT_CALIB:
                target_waypoint = self.nav_context["target_waypoint"]
                if target_waypoint:
                    target_heading = self._get_resume_calibration_heading(
                        target_waypoint
                    )
                    self.nav_context["calibration_active"] = True
                    self.nav_context["calib_target_heading"] = target_heading
                    # 重新创建校准生成器（重置超时计时和误差计算）
                    self.nav_context["calib_generator"] = self.calibrate_heading_at_waypoint(
                        target_heading, target_waypoint,
                        enable_position_correction=(
                            self._use_calibration_position_correction()
                        ),
                    )
                    self.get_logger().info(f"重新初始化航向校准：目标{target_heading:.2f}°, 当前{self.imu_yaw:.2f}°")
                # 清零航向异常状态，避免恢复后立即触发heading_timeout杀死校准
                self.heading_abnormal_start_time = None
                self.heading_timed_out = False
                self.nav_context["angle_abnormal_count"] = 0
            
            # 恢复导航时检查滚刷控制（处理暂停恢复场景）
            self.check_and_control_brush()

            # 新增：强制更新一次到目标航点的距离
            if self.nav_context["target_waypoint"]:
                distance = self.calc_distance_to_waypoint(self.nav_context["target_waypoint"])
                self.nav_context["last_distance"] = distance

                if (current_nav_state == NavState.WAYPOINT_MOVE and self.current_gps
                        and not self.nav_context.get("waypoint_recovery_pending")
                        and not self.nav_context.get("waypoint_recovery_active")
                        and self._position_sample_trusted):
                    path_direction = self._get_resume_path_direction(
                        self.nav_context["target_waypoint"]
                    )
                    bridge_drive_direction = "FORWARD"
                    if self._is_bridge_entry_waypoint():
                        bridge_bearing = self._get_bridge_approach_bearing(
                            self.current_waypoint_idx - 1
                        )
                        if bridge_bearing is not None:
                            self._ensure_bridge_entry_direction(bridge_bearing)
                            if self.nav_context.get("bridge_entry_direction") == "BACKWARD":
                                path_direction = self.normalize_angle(path_direction + 180.0)
                                bridge_drive_direction = "BACKWARD"

                    heading_err = self.normalize_angle(path_direction - self.imu_yaw)
                    if self.nav_context.pop("bridge_recovery_heading_guard", False):
                        if abs(heading_err) > BRIDGE_RECOVERY_MAX_HEADING_ERROR_DEG:
                            # 只转半程：剩余航向差留给沿廊直行后的正常纠偏，
                            # 避免窄廊内一次掉头把车推出围栏。
                            partial_err = math.copysign(
                                min(abs(heading_err),
                                    BRIDGE_RECOVERY_STRAIGHT_FIRST_TURN_DEG),
                                heading_err,
                            )
                            partial_target = self.normalize_angle(
                                self.imu_yaw + partial_err
                            )
                            self.start_heading_recalibration(
                                partial_target,
                                self.normalize_angle(partial_target - self.imu_yaw),
                                "桥架回边后分段航向校准（首段）",
                            )
                            self.nav_context["bridge_recovery_straight_armed"] = True
                            self.nav_context[
                                "bridge_recovery_straight_start_distance"
                            ] = distance
                            self.nav_context[
                                "bridge_recovery_straight_start_time"
                            ] = time.monotonic()
                            current_nav_state = NavState.WAYPOINT_CALIB
                            self.nav_context["nav_state"] = NavState.WAYPOINT_CALIB
                            self.publish_nav_state(NavState.WAYPOINT_CALIB)
                            self.publish_stop_speed()
                            self.get_logger().warn(
                                f"[电子围栏] 桥架回边后航向差{heading_err:.1f}°超过"
                                f"{BRIDGE_RECOVERY_MAX_HEADING_ERROR_DEG:.0f}°，"
                                f"先转{abs(partial_err):.0f}°再沿廊直行"
                                f"{BRIDGE_RECOVERY_STRAIGHT_M:.2f}m，最后补剩余航向校准"
                            )
                            yield (0.0, 0.0)
                            # 生成器结束后由定时器按 nav_state 重建；不能当作全部
                            # 航点完成，否则会触发 COMPLETED 并清空航点。
                            return
                    skip_heading_recalibration = False
                    if self.nav_context.get("bridge_recovery_straight_armed"):
                        straight_start_distance = self.nav_context.get(
                            "bridge_recovery_straight_start_distance"
                        )
                        straight_start_time = self.nav_context.get(
                            "bridge_recovery_straight_start_time"
                        )
                        straight_travelled = (
                            max(0.0, straight_start_distance - distance)
                            if straight_start_distance is not None else 0.0
                        )
                        straight_timed_out = (
                            straight_start_time is not None
                            and time.monotonic() - straight_start_time
                            >= BRIDGE_RECOVERY_STRAIGHT_TIMEOUT_SEC
                        )
                        if (straight_travelled >= BRIDGE_RECOVERY_STRAIGHT_M
                                or abs(heading_err) <= HEADING_ABNORMAL_THRESHOLD
                                or straight_timed_out):
                            self.nav_context["bridge_recovery_straight_armed"] = False
                            self.nav_context[
                                "bridge_recovery_straight_start_distance"
                            ] = None
                            self.nav_context["bridge_recovery_straight_start_time"] = None
                            self.get_logger().info(
                                f"[电子围栏] 回边后已沿廊直行{straight_travelled:.2f}m，"
                                f"恢复航向校准判定（剩余航向差{heading_err:.1f}°）"
                            )
                        else:
                            # 直行窗口内不因航向偏差停车校准，先把车带离围栏边缘。
                            skip_heading_recalibration = True
                    if (abs(heading_err) > HEADING_ABNORMAL_THRESHOLD
                            and not skip_heading_recalibration):
                        target = self.nav_context["target_waypoint"]
                        target_lon, target_lat = target[0], target[1]
                        path_start = self.stanley_path_start
                        if path_start is None and self.current_waypoint_idx > 0:
                            path_start = self.waypoints[self.current_waypoint_idx - 1][:2]
                        if path_start is None and self.cross_file_last_waypoint:
                            path_start = self.cross_file_last_waypoint[:2]
                        lateral_error = self.calculate_lateral_error(
                            self.current_gps, path_start or self.current_gps,
                            (target_lon, target_lat),
                        )
                        handled = False
                        if not self.nav_context.get("force_bearing_mode"):
                            handled = self._start_slope_heading_recovery(
                                lateral_error, distance,
                                self.current_gps[1], self.current_gps[0],
                                target_lat, target_lon,
                                bridge_drive_direction, "暂停恢复时横向滑移，按目标方位校准",
                            )
                        if handled:
                            if handled == "blocked":
                                yield (0.0, 0.0)
                                return
                            current_nav_state = NavState.WAYPOINT_CALIB
                            yield (0.0, 0.0)
                        else:
                            self.start_heading_recalibration(path_direction, heading_err, "恢复导航时航向异常")
                            current_nav_state = NavState.WAYPOINT_CALIB
                            if self.heading_abnormal_start_time is None:
                                self.heading_abnormal_start_time = time.monotonic()
                    else:
                        self.nav_context["angle_abnormal_count"] = 0
                        self.heading_abnormal_start_time = None
                        self.heading_timed_out = False
        else:
            # AUTO 航向门控已在创建生成器前完成短窗和收敛窗校验。
            # 这里仅在 IDLE 时初始化初始移动，避免再次读取不会继续更新的
            # _last_heading_stable 标志造成重复等待或生成器死循环。
            if self.nav_context["nav_state"] == NavState.IDLE:
                current_nav_state = NavState.INITIAL_MOVE
                self.nav_context["nav_state"] = current_nav_state
                self.current_waypoint_idx = 0
                self.nav_context["target_waypoint"] = None
                self.nav_context["calib_generator"] = None
                self._persist_progress()
            else:
                current_nav_state = self.nav_context["nav_state"]
        
        # 首次启动导航时也检查滚刷控制
        self.publish_nav_state(current_nav_state)
        self.check_and_control_brush()
        if self.blocked_directions:
            self.get_logger().warn(f"boundary blocked: {sorted(self.blocked_directions)}")

        # 2. 阶段1：初始移动（初始点→第一个航点）- 仅首次启动且非恢复时执行
        if current_nav_state == NavState.INITIAL_MOVE:
            self.get_logger().info("[ROSNode] 进入初始移动阶段：初始点→第一个航点")
            initial_move_generator = self.move_to_first_waypoint()
            # 新增1：判断生成器是否有效（空航点时返回False，无效）
            if not initial_move_generator:
                self.get_logger().fatal("[ROSNode] 初始移动生成器初始化失败，无航点数据，终止导航")
                self.nav_running = False
                self.publish_stop_speed()
                self.reset_nav_context()
                yield (0.0, 0.0)
                return
            while True:
                # 检查控制模式, 若切换则退出
                if not self.check_control_mode():
                    yield (0.0, 0.0)  # 返回停止速度
                    return
                if self.nav_context.get("nav_state") == NavState.PAUSE:
                    yield (0.0, 0.0)
                    return
                # 获取初始移动速度
                try:
                    yield next(initial_move_generator)
                except StopIteration as initial_result:
                    # force_bearing 极限环兜底：子生成器已置 PAUSE 并停车，
                    # 不能落入下方"到达第一航点"逻辑误切 WAYPOINT_MOVE
                    if self.nav_context.get("nav_state") == NavState.PAUSE:
                        yield (0.0, 0.0)
                        return
                    if initial_result.value is not True:
                        self._pause_initial_heading_calibration_failure("首点接入未完成")
                        yield (0.0, 0.0)
                        return
                    if len(self.waypoints) == 0:
                        self.get_logger().error("[ROSNode] 初始移动StopIteration：无航点数据，终止导航")
                        self.nav_running = False
                        self.publish_stop_speed()
                        self.reset_nav_context()
                        yield (0.0, 0.0)
                        return
                    # 初始移动已经完成航点0的距离到达和最终航向校准，后续必须进入航点1。
                    # 避免历史 is_angle_recalib 标志残留导致继续导航到航点0，生成零长度Stanley路径。
                    if self.nav_context.get("is_angle_recalib", False):
                        self.get_logger().warn("[ROSNode] 初始移动完成时发现残留角度异常标志，已清除并切换到航点1")
                        self.nav_context["is_angle_recalib"] = False
                    if len(self.waypoints) <= 1:
                        self.get_logger().info(
                            "[ROSNode] 当前路径只有1个航点，初始航点完成后按配置处理清扫收尾"
                        )
                    if self.waypoints:
                        self.last_waypoint_cache = self.waypoints[0]
                    self.current_waypoint_idx = 1
                    self._persist_progress()
                    self._reset_waypoint_tracking()
                    current_nav_state = NavState.WAYPOINT_MOVE
                    self.nav_context["nav_state"] = current_nav_state
                    self.stanley_path_start = None
                    self.stanley_path_direction = None
                    self.get_logger().info("[ROSNode] 初始移动完成, 进入航点导航阶段")
                    break
                except Exception as e:
                    self.get_logger().error(f"[ROSNav] 初始移动失败：{str(e)}")
                    self.nav_running = False
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    return
        
        # 3. 阶段2：多点航点循环（含实时角度矫正）
        last_waypoint_idx = self.current_waypoint_idx
        while True:
            # 检查退出条件：控制模式切换/航点全部完成
            if not self.check_control_mode():
                yield (0.0, 0.0)
                return
            # if self.current_waypoint_idx >= len(self.waypoints):
            #     break  # 所有航点导航完成
                # 核心修改：先获取目标航点，无航点时再终止循环（触发get_target_waypoint出仓点逻辑）
            target_waypoint = self.get_target_waypoint(self.current_waypoint_idx)
            if not target_waypoint:
                break  # 只有get_target_waypoint返回None时，才真正终止循环
            self.nav_context["target_waypoint"] = target_waypoint  # 赋值目标航点
            

            # 关键修复：若航点索引切换（新航点）, 强制重置为WAYPOINT_MOVE状态
            # 但如果当前是航向校准阶段（is_angle_recalib），则不重置状态
            is_calib_state = self.nav_context.get("nav_state") == NavState.WAYPOINT_CALIB
            if self.current_waypoint_idx != last_waypoint_idx and not is_calib_state:
                self._reset_waypoint_tracking()
                current_nav_state = NavState.WAYPOINT_MOVE
                self.nav_context["nav_state"] = current_nav_state
                self.stanley_path_start = None
                self.stanley_path_direction = None
                self.get_logger().info(f"[航点切换] 进入路段{self.current_waypoint_idx - 1}→{self.current_waypoint_idx}")
                
                # 核心修正：处理「新文件第一个航点（索引0）+ 跨文件缓存」的场景
                if self.current_waypoint_idx == 0 and self.cross_file_last_waypoint is not None:
                    # 跨文件场景下，索引0的上一航点是cross_file_last_waypoint
                    self.last_waypoint_cache = self.cross_file_last_waypoint
                    self.get_logger().info(f"[航点切换] 跨文件场景 - 缓存上一个文件最后一个航点：{self.last_waypoint_cache}（作为当前航点0的前置参考）")
                    self.has_printed_coincide_log = False
                # 原有逻辑：处理当前文件内的航点切换（索引≥1）
                elif self.current_waypoint_idx - 1 >= 0 and len(self.waypoints) > self.current_waypoint_idx - 1:
                    self.last_waypoint_cache = self.waypoints[self.current_waypoint_idx - 1]
                    self.get_logger().info(f"[航点切换] 缓存当前文件上一个航点{self.current_waypoint_idx - 1}：{self.last_waypoint_cache}")
                    self.has_printed_coincide_log = False
                # else:
                #     # self.last_waypoint_cache = None
                #     if not self.has_printed_coincide_log:
                #         self.get_logger().warn("[航点切换] 无有效上一个航点，无法缓存")
                #         self.has_printed_coincide_log = True
                
                last_waypoint_idx = self.current_waypoint_idx

            if (
                self.nav_context.get("post_calib_bearing_hold_pending")
                and current_nav_state == NavState.WAYPOINT_MOVE
            ):
                self._activate_post_calib_bearing_hold()

            # # 获取目标航点
            # if self.nav_context["target_waypoint"]:
            #     target_waypoint = self.nav_context["target_waypoint"]
            # else:
            #     target_waypoint = self.get_target_waypoint(self.current_waypoint_idx)
            #     if not target_waypoint:
            #         self.get_logger().warn("[ROSNode] 未获取到目标航点, 退出导航")
            #         yield (0.0, 0.0)
            #         return
            #     self.nav_context["target_waypoint"] = target_waypoint
            
            # 发布导航状态
            self.publish_nav_state(current_nav_state)

            # PAUSE状态处理：停止电机并等待故障恢复
            if current_nav_state == NavState.PAUSE:
                yield (0.0, 0.0)
                current_nav_state = self.nav_context["nav_state"]
                continue

            # 子阶段A：航向校准（到达航点后执行）
            if current_nav_state == NavState.WAYPOINT_CALIB:
                # RTK Float 会丢弃外层导航生成器。恢复后必须先从当前坐标
                # 重新规划未完成的 P1/P2，不能直接回到普通航向校准。
                if (self.nav_context.get("retreat_active")
                        and self.nav_context.get("retreat_resume_pending")):
                    retreat_target = self.nav_context.get("target_waypoint") or target_waypoint
                    if retreat_target is None:
                        self._pause_boundary_retreat_timeout(
                            RetreatResult.P1_TIMEOUT, "撤退恢复")
                        yield (0.0, 0.0)
                        return
                    self.get_logger().info("[RTKNav] 恢复未完成撤退：从当前位置重新规划P1/P2")
                    retreat_gen = self._retreat_to_waypoint(retreat_target)
                    try:
                        while True:
                            left_speed, right_speed = next(retreat_gen)
                            yield (left_speed, right_speed)
                    except StopIteration as e:
                        retreat_result = e.value
                    if retreat_result != RetreatResult.SUCCESS:
                        self._pause_boundary_retreat_timeout(retreat_result, "撤退恢复")
                        yield (0.0, 0.0)
                        return
                    target_heading = self._get_resume_calibration_heading(
                        retreat_target
                    )
                    self.nav_context["calibration_active"] = True
                    self.nav_context["calib_target_heading"] = target_heading
                    self.nav_context["calib_generator"] = (
                        self._create_calibration_generator(
                            target_heading, retreat_target
                        )
                    )
                    self.get_logger().info("[RTKNav] 撤退恢复完成，重新执行航向校准")

                retry_after = self.nav_context.get("calib_retry_after")
                if retry_after is not None:
                    if (time.monotonic() < float(retry_after)
                            or not self._boundary_chassis_stopped()):
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        continue
                    self.nav_context["calib_retry_after"] = None

                calib_generator = self.nav_context["calib_generator"]
                if not calib_generator:
                    self.get_logger().warn("[ROSNode] 校准生成器不存在, 重新初始化")
                    target_heading = self._get_resume_calibration_heading(
                        target_waypoint
                    )
                    self.nav_context["calib_target_heading"] = target_heading
                    calib_generator = self._create_calibration_generator(
                        target_heading, target_waypoint
                    )
                    self.nav_context["calib_generator"] = calib_generator
                def restart_calibration_generator():
                    next_heading = self._get_resume_calibration_heading(
                        target_waypoint
                    )
                    self.nav_context["calibration_active"] = True
                    self.nav_context["calib_target_heading"] = next_heading
                    return self._create_calibration_generator(
                        next_heading, target_waypoint
                    )

                # 边界保护必须先于next(calib_generator)，避免消耗校准帧。
                if self._is_calibration_boundary_active():
                    boundary_result = yield from self._service_calibration_boundary(
                        target_waypoint, "航向校准"
                    )
                    if boundary_result == "pause":
                        self._mark_waypoint_slip_io_pause()
                        yield (0.0, 0.0)
                        return
                    if boundary_result in ("restart", "clear"):
                        calib_generator = restart_calibration_generator()
                        self.nav_context["calib_generator"] = calib_generator
                    continue

                try:
                    # self.get_logger().info(f"{self.current_waypoint_idx}:航向校准：目标{target_heading:.2f}°, 当前{self.imu_yaw:.2f}°")
                    left_speed, right_speed = next(calib_generator)
                    # 传感器可能在next()期间到达；丢弃本帧校准速度并转入保护。
                    if self._is_calibration_boundary_active():
                        boundary_result = yield from self._service_calibration_boundary(
                            target_waypoint, "航向校准"
                        )
                        if boundary_result == "pause":
                            self._mark_waypoint_slip_io_pause()
                            yield (0.0, 0.0)
                            return
                        if boundary_result in ("restart", "clear"):
                            calib_generator = restart_calibration_generator()
                            self.nav_context["calib_generator"] = calib_generator
                        continue
                    yield (left_speed, right_speed)
                except StopIteration as e:
                    # 生成器完成但边界在最后一帧到达时，不能接受校准成功。
                    if self._is_calibration_boundary_active():
                        boundary_result = yield from self._service_calibration_boundary(
                            target_waypoint, "航向校准"
                        )
                        if boundary_result == "pause":
                            self._mark_waypoint_slip_io_pause()
                            yield (0.0, 0.0)
                            return
                        if boundary_result in ("restart", "clear"):
                            calib_generator = restart_calibration_generator()
                            self.nav_context["calib_generator"] = calib_generator
                        continue
                    calib_result = e.value if hasattr(e, 'value') else False
                    # 校准失败（卡滞无法克服）
                    if (calib_result is CalibrationResult.QUALITY_LOSS
                            or not calib_result):
                        calib_origin = self.nav_context.get("calib_origin")
                        is_slip_recovery = (
                            calib_origin == CalibOrigin.WAYPOINT_SLIP_RECOVERY
                        )
                        if (self.nav_context.get("calib_rtk_quality_interrupted")
                                and self.nav_context.get("pause_reason") not in MANUAL_INTERVENTION_PAUSE_REASONS
                                and not self.geofence_latched):
                            self._pause_calibration_for_quality_loss(
                                "校准期间RTK定位或定向离开Fixed"
                            )
                            yield (0.0, 0.0)
                            return
                        retry_count = int(self.nav_context.get("calib_retry_count", 0))
                        retry_limit = (
                            int(getattr(
                                self,
                                "waypoint_slip_recovery_max_retries",
                                WAYPOINT_SLIP_RECOVERY_MAX_RETRIES,
                            ))
                            if is_slip_recovery else CALIB_STUCK_MAX_RETRIES
                        )
                        attempts_used = (
                            int(self.nav_context.get(
                                "waypoint_slip_recovery_retry_count", 0
                            ))
                            if is_slip_recovery else retry_count
                        )
                        deadline = self.nav_context.get("calib_retry_deadline")
                        if deadline is None:
                            deadline = time.monotonic() + CALIB_RETRY_TOTAL_TIMEOUT
                            self.nav_context["calib_retry_deadline"] = deadline
                        if is_slip_recovery:
                            slip_deadline = self.nav_context.get(
                                "waypoint_slip_recovery_deadline"
                            )
                            if slip_deadline is not None:
                                deadline = float(slip_deadline)
                        data_fresh = (
                            getattr(self, "last_wtrtk_time", None) is not None
                            and 0.0 <= time.monotonic() - self.last_wtrtk_time
                            <= RTK_DATA_TIMEOUT
                        )
                        quality_ok = (
                            data_fresh
                            and getattr(self, "last_gps_status", 0) == 4
                            and getattr(self, "last_orientation_status", 0) == 4
                            and getattr(self, "rtk_solution_ready", False)
                            and getattr(self, "_position_sample_trusted", False)
                            and getattr(self, "current_gps", None) is not None
                            and not getattr(
                                self, "_boundary_io_timed_out",
                                lambda _now: True,
                            )(time.monotonic())
                        )
                        if (attempts_used < retry_limit
                                and time.monotonic() < float(deadline)
                                and quality_ok):
                            self.nav_context["calib_retry_count"] = retry_count + 1
                            if is_slip_recovery:
                                self.nav_context[
                                    "waypoint_slip_recovery_retry_count"
                                ] = attempts_used + 1
                            self.nav_context["calib_retry_after"] = (
                                time.monotonic() + CALIB_RETRY_DELAY_SEC
                            )
                            self.nav_context["calib_generator"] = None
                            self.nav_context["calibration_active"] = False
                            self.nav_context["calib_origin"] = (
                                CalibOrigin.WAYPOINT_SLIP_RECOVERY
                                if is_slip_recovery else None
                            )
                            self.nav_context["calib_edge_turn_brush_off"] = False
                            self.nav_context["retreat_enabled"] = False
                            self._clear_retreat_context()
                            self.nav_context["pause_reason"] = None
                            self.nav_context["nav_state"] = NavState.WAYPOINT_CALIB
                            self.publish_stop_speed()
                            label = "途中打滑专项校准" if is_slip_recovery else "航向校准"
                            self.get_logger().warn(
                                f"[{label}] 校准失败，第{attempts_used + 1}/"
                                f"{retry_limit}次自动重试"
                            )
                            yield (0.0, 0.0)
                            continue
                        self.get_logger().error(
                            "[ROSNode] 航向校准失败（卡滞/超时），暂停导航等待人工介入"
                        )
                        # 航向超时未达标已单独置 2048 时不再叠加 128，保持故障码含义单一。
                        if not (getattr(self, "rtk_error_code", 0) & ERROR_CALIB_HEADING_NOT_REACHED):
                            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                        self.nav_context["calib_generator"] = None
                        self.nav_context["nav_state"] = NavState.PAUSE
                        if is_slip_recovery:
                            self.nav_context[
                                "waypoint_slip_recovery_active"
                            ] = False
                            self.nav_context["pre_pause_state"] = (
                                NavState.WAYPOINT_MOVE
                            )
                            self.nav_context["pause_reason"] = (
                                self.nav_context.get(
                                    "waypoint_slip_failure_reason"
                                )
                                or "waypoint_slip_correction_timeout"
                            )
                        else:
                            self.nav_context["pre_pause_state"] = (
                                NavState.WAYPOINT_CALIB
                            )
                            self.nav_context["pause_reason"] = "calib_stuck"
                            if getattr(self, "rtk_error_code", 0) & ERROR_CALIB_HEADING_NOT_REACHED:
                                self.nav_context["pause_reason"] = (
                                    "calib_heading_timeout"
                                )
                        self.nav_context["manual_intervention_seen"] = False
                        self.nav_context["brush_active"] = self.brush_active
                        self.nav_running = False
                        self.publish_nav_state(NavState.PAUSE)
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        return

                    is_recalib = self.nav_context.get("is_angle_recalib", False)
                    is_slip_recovery = (
                        self.nav_context.get("calib_origin")
                        == CalibOrigin.WAYPOINT_SLIP_RECOVERY
                    )

                    if not is_recalib and not self._position_sample_trusted:
                        self._pause_waypoint_calibration(
                            "[航向校准] 转向后定位不可信，停车等待人工处理"
                        )
                        yield (0.0, 0.0)
                        return

                    if not is_recalib and not is_slip_recovery:
                        position_drift = self.calc_distance_to_waypoint(target_waypoint)
                        if position_drift >= CALIB_POSITION_DRIFT_TOLERANCE:
                            if self.nav_context.get("calib_slip_compensation_active"):
                                self._pause_waypoint_calibration(
                                    f"[航向校准] 预偏置转向后仍偏离航点"
                                    f"{position_drift:.2f}m，补偿失败，停止重复转向"
                                )
                                self.nav_context["pause_reason"] = (
                                    "calib_slip_compensation_failed"
                                )
                                self.publish_nav_state(NavState.PAUSE)
                                yield (0.0, 0.0)
                                return
                            realign_count = self.nav_context.get(
                                "calib_realign_count", 0
                            )
                            if realign_count < CALIB_REALIGN_MAX_RETRIES:
                                use_prebias = getattr(
                                    self, "enable_calib_slip_compensation", False
                                )
                                realign_waypoint = None
                                skip_realign = False
                                if use_prebias:
                                    prebias = self._get_calib_slip_prebias_waypoint(
                                        target_waypoint,
                                        self.nav_context.get("calib_slip_start"),
                                        self.current_gps,
                                    )
                                    if not self._calib_compensation_turn_safe(
                                        target_waypoint, prebias
                                    ):
                                        if self._calib_restricted_entry_safe(
                                            target_waypoint
                                        ):
                                            # 预偏置转向被围栏拒绝，但沿校准航向的
                                            # 短距离直线接入安全：保留航向结果，
                                            # 跳过预偏置，按校准成功进入低速接入。
                                            self.get_logger().warn(
                                                "[航向校准] 预偏置转向范围未被电子围栏覆盖，"
                                                "取消预偏置，保留航向校准结果，"
                                                "按目标方位低速直线接入"
                                            )
                                            self.nav_context[
                                                "calib_prebias_waypoint"
                                            ] = None
                                            self.nav_context[
                                                "calib_slip_compensation_active"
                                            ] = False
                                            self.nav_context[
                                                "calib_edge_turn_brush_off"
                                            ] = False
                                            self.nav_context[
                                                "angle_abnormal_count"
                                            ] = 0
                                            self.nav_context["pause_reason"] = None
                                            skip_realign = True
                                        else:
                                            self._pause_waypoint_calibration(
                                                "[航向校准] 预偏置转向范围未被电子围栏覆盖，"
                                                "且无安全直线接入路径，停车等待人工处理"
                                            )
                                            self.nav_context["pause_reason"] = (
                                                "calib_slip_compensation_failed"
                                            )
                                            self.publish_nav_state(NavState.PAUSE)
                                            yield (0.0, 0.0)
                                            return
                                    else:
                                        realign_waypoint = prebias
                                        realign_target = f"预偏置目标={prebias[:2]}"
                                else:
                                    realign_target = "回原航点重试"
                                if not skip_realign:
                                    self.nav_context["calib_realign_count"] = realign_count + 1
                                    self.nav_context["calib_prebias_waypoint"] = realign_waypoint
                                    self.nav_context["calib_slip_compensation_active"] = use_prebias
                                    self.get_logger().warn(
                                        f"[航向校准] 校准后偏离航点{position_drift:.2f}m"
                                        f"（打滑/转向位移），第{realign_count + 1}/"
                                        f"{CALIB_REALIGN_MAX_RETRIES}次自动回对准，{realign_target}"
                                    )
                                    self.nav_context["calib_generator"] = None
                                    self.nav_context["calibration_active"] = False
                                    self.nav_context["calib_origin"] = None
                                    self.nav_context["calib_edge_turn_brush_off"] = False
                                    self.nav_context["retreat_enabled"] = False
                                    self._clear_retreat_context()
                                    self.nav_context["waypoint_recovery_pending"] = True
                                    self.nav_context["waypoint_recovery_active"] = False
                                    self.nav_context["waypoint_recovery_aligned"] = False
                                    self.nav_context["waypoint_recovery_direction"] = None
                                    self.nav_context["force_bearing_mode"] = False
                                    self.nav_context["force_bearing_target"] = None
                                    self.nav_context["force_bearing_recalib_count"] = 0
                                    self.nav_context["force_bearing_min_distance"] = float("inf")
                                    self.nav_context["distance_increase_count"] = 0
                                    self.nav_context["angle_abnormal_count"] = 0
                                    self.heading_abnormal_start_time = None
                                    self.heading_timed_out = False
                                    self.nav_context["pause_reason"] = None
                                    self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
                                    current_nav_state = NavState.WAYPOINT_MOVE
                                    self._arrival_confirmation.reset()
                                    self.publish_stop_speed()
                                    yield (0.0, 0.0)
                                    continue

                            self._pause_waypoint_calibration(
                                f"[航向校准] 自动回对准{CALIB_REALIGN_MAX_RETRIES}次后"
                                f"仍偏离航点{position_drift:.2f}m，停车等待人工处理"
                            )
                            yield (0.0, 0.0)
                            return

                    # 校准成功，清零卡滞重试计数和暂停原因（防止残留导致StopIteration误判）
                    if self.nav_context.get("calib_retry_count", 0) > 0:
                        self.get_logger().info(f"[航向校准] 校准成功，清零卡滞重试计数（之前重试{self.nav_context['calib_retry_count']}次）")
                        self.nav_context["calib_retry_count"] = 0
                    self.nav_context["calib_retry_after"] = None
                    self.nav_context["calib_retry_deadline"] = None
                    self.nav_context["pause_reason"] = None
                    self.nav_context["calib_resume_target_heading"] = None

                    if is_recalib:
                        self._reset_heading_abnormal_tracking()
                        # 角度异常后的重新校准：校准完成后继续前往当前航点
                        self.get_logger().info(
                            f"[ROSNode] 角度异常重新校准完成，继续前往航点{self.current_waypoint_idx}"
                        )
                        release_lateral = None
                        if (
                            self.current_gps
                            and self.stanley_path_start is not None
                            and target_waypoint is not None
                        ):
                            release_lateral = self.calculate_lateral_error(
                                (self.current_gps[0], self.current_gps[1]),
                                self.stanley_path_start,
                                (target_waypoint[0], target_waypoint[1]),
                            )
                        if (
                            not self.nav_context.get("force_bearing_mode", False)
                            and self.nav_context.get("bridge_entry_direction")
                            != "BACKWARD"
                            and not self._is_bridge_entry_waypoint()
                            and not self._is_bridge_approach_waypoint()
                            and release_lateral is not None
                            and math.isfinite(release_lateral)
                            and self._classify_post_calib_lateral_recovery(
                                release_lateral
                            ) in {"RECOVERY", "LARGE_RECOVERY"}
                            and abs(release_lateral)
                            > self._post_calib_lateral_recovery_effective_trigger()
                        ):
                            # 航向重校准同样不能带大横向偏差直接进入 Stanley。
                            self.nav_context[
                                "post_calib_bearing_hold_pending"
                            ] = True
                            self.get_logger().warn(
                                f"[Stanley] 航向重校准后横向偏差"
                                f"{release_lateral:+.2f}m，启用校准后横向回线"
                            )
                        self.nav_context["is_angle_recalib"] = False
                        self.nav_context["calib_generator"] = None
                        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
                        self._reset_boundary_cycle_tracking()
                        current_nav_state = NavState.WAYPOINT_MOVE
                        self.last_valid_heading = None  # 清空航向缓存，强制重新计算
                        if hasattr(self, 'heading_history'):
                            self.heading_history = []  # 清空航向历史
                    elif is_slip_recovery:
                        # 途中打滑：原地校准完成后仍停在当前航段，不切换航点；
                        # 横向 0.15m 放行交给校准后回线。
                        self.get_logger().info(
                            f"[ROSNode] 航点{self.current_waypoint_idx}途中打滑校准完成，"
                            "进入横向回线确认"
                        )
                        self.nav_context["waypoint_slip_recovery_active"] = False
                        self.nav_context["waypoint_slip_recovery_retry_count"] = 0
                        self.nav_context["waypoint_slip_recovery_deadline"] = None
                        self.nav_context["waypoint_slip_failure_reason"] = None
                        self.nav_context["waypoint_recalib_count"] = 0
                        self.nav_context["force_bearing_mode"] = False
                        self.nav_context["force_bearing_target"] = None
                        self.nav_context["force_bearing_recalib_count"] = 0
                        self.nav_context["force_bearing_min_distance"] = float("inf")
                        self.nav_context["distance_increase_count"] = 0
                        self.nav_context["is_angle_recalib"] = False
                        self.nav_context["bearing_mode_locked"] = False
                        self.nav_context["calib_generator"] = None
                        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
                        self._reset_boundary_cycle_tracking()
                        current_nav_state = NavState.WAYPOINT_MOVE
                        self.stanley_path_start = None
                        self.stanley_path_direction = None
                        self.nav_context["post_calib_bearing_hold_pending"] = True
                        self.last_valid_heading = None
                        if hasattr(self, 'heading_history'):
                            self.heading_history = []
                    else:
                        # 正常航点间校准：切换到下一个航点
                        self.get_logger().info(
                            f"[ROSNode] 航点{self.current_waypoint_idx}航向校准完成, 结果：{calib_result}"
                        )
                        self._reset_boundary_cycle_tracking()
                        self.current_waypoint_idx += 1
                        self.nav_context[
                            "post_calib_large_slip_recalibration_done"
                        ] = False
                        self.nav_context[
                            "post_calib_large_slip_recalibration_waypoint"
                        ] = None
                        self.nav_context["post_calib_recovery_retry_count"] = 0
                        self.nav_context["post_calib_recovery_terminal"] = False
                        self.nav_context["post_calib_recovery_phase"] = (
                            POST_CALIB_RECOVERY_PHASE_IDLE
                        )
                        self.nav_context["post_calib_recovery_retry_due"] = 0.0
                        self.nav_context["post_calib_brush_resume_pending"] = False
                        self.nav_context["post_calib_brush_resume_position"] = None
                        self.nav_context["post_calib_brush_hold_off"] = False
                        self.nav_context[
                            "post_calib_recovery_blocked_straight_active"
                        ] = False
                        self.nav_context[
                            "post_calib_recovery_blocked_straight_waypoint"
                        ] = None
                        if self._is_bridge_entry_waypoint(
                            self.current_waypoint_idx - 1
                        ):
                            self.nav_context["bridge_entry_direction"] = None
                        self._persist_progress()
                        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
                        current_nav_state = NavState.WAYPOINT_MOVE
                        self.stanley_path_start = None
                        self.stanley_path_direction = None
                        if self.current_waypoint_idx - 1 >= 0 and len(self.waypoints) > self.current_waypoint_idx - 1:
                            self.last_waypoint_cache = self.waypoints[self.current_waypoint_idx - 1]
                        self.last_valid_heading = None  # 清空航向缓存，切换航点后使用实时航向
                        self.heading_history = []  # 清空航向历史
                    
                    # 检查滚刷控制
                    self.check_and_control_brush()
                    self.nav_context["angle_abnormal_count"] = 0
                    self.nav_context["calib_generator"] = None
                    self.nav_context["calibration_active"] = False
                    self.nav_context["calib_origin"] = None
                    self.nav_context["calib_edge_turn_brush_off"] = False
                    self.nav_context["retreat_enabled"] = False
                    self._clear_retreat_context()
                    self.nav_context["target_waypoint"] = None
                    self.nav_context["last_distance"] = 0.0  # 重置距离缓存
                    self.nav_context["last_target_heading"] = 0.0  # 重置航向缓存

                    if not is_recalib and not is_slip_recovery:
                        # 正常航点切换时才清零打滑计数器和方位角直行模式
                        self.nav_context["waypoint_recalib_count"] = 0
                        self.nav_context["calib_realign_count"] = 0
                        self.nav_context["calib_prebias_waypoint"] = None
                        self.nav_context["calib_slip_start"] = None
                        self.nav_context["calib_slip_compensation_active"] = False
                        self.nav_context["force_bearing_mode"] = False
                        self.nav_context["slope_recovery_active"] = False
                        self.nav_context["force_bearing_target"] = None
                        self.nav_context["force_bearing_recalib_count"] = 0
                        self.nav_context["force_bearing_min_distance"] = float('inf')
                        self.nav_context["distance_increase_count"] = 0
                        self.nav_context["waypoint_min_distance"] = float("inf")
                        self.nav_context["waypoint_distance_growth_count"] = 0
                        self.nav_context["waypoint_divergence_last_sequence"] = None
                        self.nav_context["waypoint_recovery_active"] = False
                        self.nav_context["waypoint_recovery_aligned"] = False
                        self.nav_context["waypoint_recovery_direction"] = None
                        self.nav_context["waypoint_recovery_pending"] = False
                        self.nav_context["bearing_mode_locked"] = False
                        # 仅在正常航点切换时获取新航点
                        target_waypoint = self.get_target_waypoint(self.current_waypoint_idx)
                        self.nav_context["target_waypoint"] = target_waypoint
                        if target_waypoint:
                            self.nav_context["post_calib_bearing_hold_pending"] = True
                            self.get_logger().info(f"[ROSNode] 切换到新航点{self.current_waypoint_idx}, 准备进入移动阶段")
                        else:
                            # 返仓点校准完成（return_to_loading_added=True且无更多航点）
                            # 直接走完成流程，不通过StopIteration（避免pause_reason残留导致误判）
                            self.get_logger().info("[ROSNode] 返回进仓点校准完成，导航任务全部完成")
                            self.nav_context["post_calib_bearing_hold_pending"] = False
                            self.nav_context["pause_reason"] = None  # 清除可能的残留状态
                            self.nav_context["nav_state"] = NavState.COMPLETED
                            self.publish_nav_state(NavState.COMPLETED)
                            self.finish_navigation_task()
                            yield (0.0, 0.0)
                            return
                    elif is_recalib:
                        # 航向异常重校准后清除 bearing_mode_locked 和路径缓存
                        # 让下一帧用当前位姿重新初始化 Stanley 路径段，避免
                        # t>1.0 立即触发 bearing mode 压制后续航向异常检测
                        self.nav_context["bearing_mode_locked"] = False
                        self.stanley_path_start = None
                        self.stanley_path_direction = None
                    yield (0.0, 0.0)
                    continue
                except Exception as e:
                    self.get_logger().error(f"[ROSNav] 航向校准失败：{str(e)}")
                    yield (0.0, 0.0)
                    return
            
            # # 子阶段B：移动到当前航点（核心：实时RTK角度矫正）（核心：基于上一个航点航向计算偏角）
            # if current_nav_state == NavState.WAYPOINT_MOVE:
            #     # 实时获取当前位置和目标航点经纬度
            #     current_lon, current_lat = self.current_gps
            #     target_lon, target_lat, _ = target_waypoint
                
            #     # 核心：每帧实时计算朝向角
            #     real_time_heading = self.calculate_bearing(current_lat, current_lon, target_lat, target_lon)
            #     # 新增：角度平滑（取当前与上一帧的平均值，减少波动）
            #     # real_time_heading = (real_time_heading * 0.7 + self.nav_context["last_target_heading"] * 0.3)
            #     self.nav_context["last_target_heading"] = real_time_heading
            #     # 计算实时距离
            #     distance = self.calc_distance_to_waypoint(target_waypoint)

            #     # 核心2：获取上一个航点的航向角（处理跨文件/当前文件场景）
            #     last_heading = (self.imu_yaw +180)%360 -180  # 归一化[-180,180] # 默认值，防止未定义
            #     if self.last_waypoint_cache:  # 优先使用当前文件内缓存
            #         last_heading = self.last_waypoint_cache[2]  # 上一个航点的航向角
            #     elif self.cross_file_last_waypoint:  # 跨文件场景（上一个文件中最后一个航点）
            #         last_heading = (self.cross_file_last_waypoint[2] - 180) % 360 + 180
            #     last_heading = (last_heading +180)%360 -180  # 归一化[-180,180]
            #     # 距离未达标：实时纠偏行驶
            #     last_target_heading = 0.0
            #     if distance >= RTK_WAYPOINT_TOLERANCE:
            #         target_heading = real_time_heading - last_heading
            #         # if target_heading - last_target_heading > 1.0:
            #             # self.get_logger().info(f"last_heading={last_heading:.2f}, real_time_heading={real_time_heading:.2f}, target_heading(before)={target_heading:.2f}")
            #         # self.waypoints[self.current_waypoint_idx - 1][2] # 使用实时朝向角与上一个朝向角的夹角
            #         target_heading = (target_heading + 180 ) % 360 - 180   # heading_error need -self.imu_yaw
            #         correction = self.straight_get_speed_correction(target_heading) * STRAIGHT_PID_SCALE
            #         # ========== 新增：距离<1米时线性减速 ==========
            #         if distance < LOW_DISTANCE:
            #             speed_scale = max(0.1, distance/LOW_DISTANCE * 0.5)  # 线性缩放，最低保留10%基础速度
            #             current_base_speed = LINEAR_SPEED_BASE * speed_scale
            #             correction = correction * speed_scale
            #             # self.get_logger().info(f"[ROSNode] 目标航点{self.current_waypoint_idx}：距离小，减速（当前基础速度={current_base_speed:.2f}）")
            #         else:
            #             current_base_speed = LINEAR_SPEED_BASE
            #         last_target_heading = target_heading
            #         # 核心修改：用动态基础速度current_base_speed替代固定LINEAR_SPEED_BASE
            #         last_left_speed = None
            #         last_right_speed = None
            #         left_speed = -current_base_speed + correction
            #         right_speed = current_base_speed + correction
            #         if left_speed != last_left_speed or right_speed != last_right_speed:
            #             self.get_logger().debug(f"初始移动：base_speed={current_base_speed:.2f}, correction={correction:.2f}, left_speed={left_speed:.2f}, right_speed={right_speed:.2f}")
            #         last_left_speed = left_speed
            #         last_right_speed = right_speed
            #         # 速度限制
            #         # left_speed = max(min(left_speed, SPEED_LIMIT), -SPEED_LIMIT)
            #         # right_speed = max(min(right_speed, SPEED_LIMIT), -SPEED_LIMIT)
                    
            #         # 边界触发优先
            #         if self.is_boundary_triggered:
            #             left_speed, right_speed = self.get_boundary_correct_speed()
                    
            #         yield (left_speed, right_speed)
            #     # 距离达标：切换到校准阶段
            #     else:
            #         self.get_logger().info(
            #             f"[ROSNode] 已到达航点{self.current_waypoint_idx}距离阈值（{distance:.2f}m ≤ {RTK_WAYPOINT_TOLERANCE}m）"
            #         )
            #         target_heading_1 = self.get_path_heading(target_waypoint)
            #         calib_generator = self.calibrate_heading_at_waypoint(target_heading_1)
            #         self.nav_context["calib_generator"] = calib_generator
            #         current_nav_state = NavState.WAYPOINT_CALIB
            #         self.nav_context["nav_state"] = current_nav_state
            #         yield (0.0, 0.0)
            #     # 打印日志（减少冗余）
            #     if (abs(self.nav_context["last_distance"] - distance) > 0.1 or
            #         abs(self.nav_context["last_target_heading"] - real_time_heading) > 0.1):
            #         self.nav_context["last_distance"] = distance
            #         self.nav_context["last_target_heading"] = real_time_heading
            #         self.get_logger().info(
            #             f"[ROSNode] 目标航点{self.current_waypoint_idx}：距离{distance:.2f}m, last_heading={last_heading}, 实时朝向偏差{target_heading:.2f}°"
            #         )
            if current_nav_state == NavState.WAYPOINT_MOVE:
                if self.nav_context.get("post_calib_bearing_hold_pending"):
                    self._activate_post_calib_bearing_hold()
                if self.boundary_correct_locked:
                    yield self.get_boundary_correct_speed()
                    current_nav_state = self.nav_context["nav_state"]
                    continue
                current_lon, current_lat = self.current_gps
                current_pos = (current_lon, current_lat)
                compensation_approach = (
                    getattr(self, "enable_calib_slip_compensation", False)
                    and self.nav_context.get("calib_slip_compensation_active")
                    and self.nav_context.get("calib_prebias_waypoint") is not None
                )
                approach_waypoint = (
                    self.nav_context.get("calib_prebias_waypoint")
                    if compensation_approach else target_waypoint
                )
                recovery_path_points = self.nav_context.get(
                    "geofence_recovery_path"
                ) or []
                recovery_path_index = int(
                    self.nav_context.get("geofence_recovery_path_index", 0)
                )
                recovery_path_active = (
                    self.nav_context.get("waypoint_recovery_active")
                    and 0 < recovery_path_index < len(recovery_path_points) - 1
                )
                waypoint_recovery_intermediate = (
                    recovery_path_points[recovery_path_index]
                    if recovery_path_active else None
                )
                if recovery_path_active:
                    approach_waypoint = (
                        waypoint_recovery_intermediate[0],
                        waypoint_recovery_intermediate[1],
                        target_waypoint[2],
                    )
                target_lon, target_lat, target_heading = approach_waypoint

                distance = self.calc_distance_to_waypoint(approach_waypoint)
                arrival_confirmation_waypoint = (
                    approach_waypoint if compensation_approach else target_waypoint
                )
                if waypoint_recovery_intermediate:
                    arrival_confirmation_waypoint = approach_waypoint
                arrival_tolerance = self._bridge_arrival_tolerance(distance)
                if self.nav_context.get("waypoint_recovery_active"):
                    arrival_tolerance = RTK_WAYPOINT_TOLERANCE
                    if distance < arrival_tolerance:
                        self.nav_context["waypoint_recovery_aligned"] = False
                        leg = self.nav_context.get("recovery_leg")
                        if leg:
                            leg["turn_target"] = None
                    if distance < arrival_tolerance and (
                        not self._boundary_chassis_stopped()
                        or self.last_orientation_status != 4 or self.last_gps_status != 4
                    ):
                        self._arrival_confirmation.reset()
                        self._arrival_confirmation.last_sequence = self.gps_update_sequence
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        continue
                arrival_confirmed = self._confirm_waypoint_arrival(
                    arrival_confirmation_waypoint, tolerance=arrival_tolerance
                )

                if distance < arrival_tolerance:
                    self._publish_motor_speed(
                        0.0, 0.0, stop=True, keep_brush=True
                    )
                    if not arrival_confirmed:
                        yield (0.0, 0.0)
                        continue
                    if (
                        self.nav_context.get("skip_rejoin_pending")
                        and self.nav_context.get("skip_rejoin_waypoint_idx")
                        == self.current_waypoint_idx
                    ):
                        self.nav_context["skip_rejoin_pending"] = False
                        self.nav_context["skip_rejoin_origin"] = None
                        self.nav_context["skip_rejoin_waypoint_idx"] = None
                    if recovery_path_active:
                        if not self._boundary_chassis_stopped():
                            yield (0.0, 0.0)
                            continue
                        if (recovery_path_index == len(recovery_path_points) - 2
                                and self.nav_context.get("waypoint_recovery_leg_clearances")
                                and not compensation_approach):
                            # 投影点已停稳确认，恢复原航段，不能沿临时方向直走到远端。
                            leg = self.nav_context["recovery_leg"]
                            if (not leg or leg["waypoint"] != target_waypoint
                                    or not self.geofence_payload
                                    or not segment_allowed_by_payload(
                                        self.latlon_to_utm(current_lat, current_lon),
                                        self.latlon_to_utm(target_waypoint[1], target_waypoint[0]),
                                        self.geofence_payload,
                                    )):
                                self._pause_geofence_recovery_path_blocked(
                                    "waypoint_recovery_outside_allowed_region"
                                )
                                yield (0.0, 0.0)
                                return
                            self._reset_waypoint_tracking()
                            self.nav_context["rejoin_line_start"] = leg["line_start"]
                            self.stanley_path_start = None
                            self.stanley_path_direction = None
                            self._arrival_confirmation.reset()
                            self.check_and_control_brush()
                            yield (0.0, 0.0)
                            continue
                        next_path_index = recovery_path_index + 1
                        self.nav_context["geofence_recovery_path_index"] = next_path_index
                        next_intermediate = (
                            recovery_path_points[next_path_index]
                            if next_path_index < len(recovery_path_points) - 1
                            else None
                        )
                        self.nav_context["waypoint_recovery_intermediate"] = (
                            next_intermediate
                        )
                        leg_clearances = self.nav_context.get(
                            "waypoint_recovery_leg_clearances"
                        )
                        if (leg_clearances
                                and next_path_index - 1 < len(leg_clearances)):
                            self.nav_context[
                                "waypoint_recovery_leg_clearance_m"
                            ] = leg_clearances[next_path_index - 1]
                        self.nav_context["waypoint_recovery_outside_leg"] = False
                        self.nav_context["force_bearing_recalib_count"] = 0
                        self.nav_context["force_bearing_align_last_time"] = None
                        self.nav_context["force_bearing_align_last_distance"] = None
                        if next_intermediate is not None:
                            next_lon, next_lat = next_intermediate[:2]
                        else:
                            next_lon, next_lat = target_waypoint[:2]
                        if not self._select_waypoint_recovery_leg(
                            current_lat, current_lon, next_lat, next_lon
                        ):
                            self._pause_waypoint_recovery_turn_blocked()
                            current_nav_state = NavState.PAUSE
                            yield (0.0, 0.0)
                            return
                        self.nav_context["force_bearing_min_distance"] = float("inf")
                        self.nav_context["distance_increase_count"] = 0
                        self._arrival_confirmation.reset()
                        yield (0.0, 0.0)
                        continue
                    if self.nav_context.get("waypoint_low_clearance_active"):
                        self._end_waypoint_low_clearance_recovery("到达航点", restore_brush=False)
                    self.nav_context["recovery_leg"] = None
                    self.nav_context["waypoint_recovery_intermediate"] = None
                    self.nav_context["geofence_recovery_path"] = None
                    self.nav_context["geofence_recovery_path_index"] = 0
                    self.nav_context["waypoint_recovery_active"] = False
                    self.nav_context["waypoint_recovery_aligned"] = False
                    self.nav_context["force_bearing_mode"] = False
                    self.nav_context["force_bearing_target"] = None
                    self.nav_context["waypoint_recovery_leg_clearance_m"] = None
                    self.nav_context["waypoint_recovery_leg_clearances"] = None
                    self.nav_context["waypoint_recovery_leg_target"] = None
                    self.nav_context["waypoint_recovery_outside_leg"] = False
                    self.nav_context["waypoint_recovery_overshoot"] = False
                    self._release_waypoint_recovery_brush_hold()
                    self.nav_context["waypoint_recalib_count"] = 0
                    self.heading_abnormal_start_time = None
                    self.heading_timed_out = False
                    realign_arrival = (
                        self.nav_context.get("calib_realign_count", 0) > 0
                    )
                    if (
                        (compensation_approach or realign_arrival)
                        and not self._boundary_chassis_stopped()
                    ):
                        yield (0.0, 0.0)
                        continue
                    self.get_logger().info(
                        f"[ROSNode] 已到达航点{self.current_waypoint_idx}距离阈值（{distance:.2f}m ≤ {arrival_tolerance:.2f}m）"
                    )
                    self._reset_boundary_cycle_tracking()
                    self._clear_edge_turn_brush_reverse_hold()
                    self.nav_context["angle_abnormal_count"] = 0
                    calib_target_heading = (
                        self.get_path_heading(target_waypoint)
                        if self._is_bridge_entry_waypoint()
                        else self._get_waypoint_calibration_heading(target_waypoint)
                    )
                    self.nav_context["calibration_active"] = True
                    self.nav_context["calib_origin"] = CalibOrigin.WAYPOINT_FINAL
                    self.nav_context["calib_edge_turn_brush_off"] = (
                        self._evaluate_edge_turn_brush_off(calib_target_heading)
                    )
                    self.nav_context["retreat_enabled"] = True
                    self.nav_context["retreat_anchor"] = tuple(self.current_gps)
                    self.nav_context["calib_slip_start"] = tuple(self.current_gps)
                    if compensation_approach:
                        self.nav_context["waypoint_recovery_pending"] = False
                        self.nav_context["waypoint_recovery_active"] = False
                        self.nav_context["waypoint_recovery_aligned"] = False
                        self.nav_context["waypoint_recovery_direction"] = None
                        self.nav_context["force_bearing_mode"] = False
                        self.nav_context["force_bearing_target"] = None
                    else:
                        self.nav_context["calib_prebias_waypoint"] = None
                    self.nav_context["calib_target_heading"] = calib_target_heading
                    calib_generator = self.calibrate_heading_at_waypoint(
                        calib_target_heading, target_waypoint,
                        enable_position_correction=(
                            self._use_calibration_position_correction(
                                CalibOrigin.WAYPOINT_FINAL
                            )
                        ),
                    )
                    self.nav_context["calib_generator"] = calib_generator
                    current_nav_state = NavState.WAYPOINT_CALIB
                    self.nav_context["nav_state"] = current_nav_state
                    yield (0.0, 0.0)
                    continue

                if not self._position_sample_trusted:
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    continue
                path_initialized_now = False
                if not hasattr(self, 'stanley_path_start') or self.stanley_path_start is None:
                    rejoin_start = self.nav_context.pop("rejoin_line_start", None)
                    if rejoin_start is not None:
                        path_start_lon, path_start_lat = rejoin_start
                    elif self.last_waypoint_cache:
                        path_start_lon, path_start_lat = self.last_waypoint_cache[0], self.last_waypoint_cache[1]
                    elif self.cross_file_last_waypoint:
                        path_start_lon, path_start_lat = self.cross_file_last_waypoint[0], self.cross_file_last_waypoint[1]
                    else:
                        path_start_lon, path_start_lat = current_lon, current_lat

                    self.stanley_path_start = (path_start_lon, path_start_lat)
                    self.stanley_path_direction = self.calculate_path_bearing(
                        path_start_lon, path_start_lat, *target_waypoint[:2]
                    )
                    self.nav_context["lateral_error_abs"] = 0.0
                    self.nav_context["lateral_error_growth_count"] = 0
                    self.get_logger().info(
                        f"[Stanley] 航点{self.current_waypoint_idx}路径："
                        f"({path_start_lon:.6f}, {path_start_lat:.6f}) → ({target_lon:.6f}, {target_lat:.6f}), "
                        f"方向={self.stanley_path_direction:.1f}°"
                    )
                    path_initialized_now = True

                if distance < LOW_DISTANCE:
                    speed_scale = max(0.3, distance / LOW_DISTANCE * 0.7)
                    current_base_speed = LINEAR_SPEED_BASE * speed_scale
                else:
                    speed_scale = 1.0
                    current_base_speed = LINEAR_SPEED_BASE

                path_end = (target_lon, target_lat)
                t = self._get_projection_ratio(current_pos, self.stanley_path_start, path_end)
                skip_rejoin_active = bool(
                    self.nav_context.get("skip_rejoin_pending")
                    and self.nav_context.get("skip_rejoin_waypoint_idx")
                    == self.current_waypoint_idx
                )
                if (
                    path_initialized_now
                    and not skip_rejoin_active
                    and not self.nav_context.get("waypoint_recovery_active")
                    and self._waypoint_initial_recovery_needed(
                        current_pos, self.stanley_path_start, path_end, distance
                    )
                ):
                    self.nav_context["waypoint_recovery_pending"] = True
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    continue
                if self.nav_context.get("waypoint_recovery_active"):
                    speeds = self._recovery_leg_speed(current_pos, path_end)
                    if self.nav_context.get("waypoint_low_clearance_active"):
                        now = time.monotonic()
                        if (now - self.nav_context["waypoint_low_clearance_start_time"]
                                > WAYPOINT_LOW_CLEARANCE_TIMEOUT_SEC):
                            self._abort_waypoint_low_clearance_recovery("超时")
                            yield (0.0, 0.0)
                            return
                        if speeds[0] != speeds[1]:
                            limit = WAYPOINT_LOW_CLEARANCE_SPEED_RPM
                            speeds = tuple(max(-limit, min(limit, rpm)) for rpm in speeds)
                        if (self.last_io_time is None or now - self.last_io_time > BOUNDARY_IO_MAX_AGE
                                or (any(speeds) and self._boundary_blocks_motion(
                                    self._get_motion_direction_from_speed(*speeds)
                                ))):
                            self._abort_waypoint_low_clearance_recovery("边界IO触发或断流")
                            yield (0.0, 0.0)
                            return
                    if self.nav_context["nav_state"] == NavState.PAUSE:
                        yield (0.0, 0.0)
                        return
                    if self._update_traction_watchdog(*speeds):
                        yield (0.0, 0.0)
                        return
                    yield speeds
                    continue

                # 原航段独立于临时接入点。先停车，再从停稳后的坐标规划。
                if (self.enable_geofence and not skip_rejoin_active
                        and not compensation_approach
                        and not self.nav_context.get("waypoint_recovery_pending")):
                    lateral = self.calculate_lateral_error(current_pos, self.stanley_path_start, path_end)
                    if not math.isfinite(lateral):
                        self._pause_post_calib_invalid_lateral_error()
                        yield (0.0, 0.0)
                        return
                    threshold = min(POST_CALIB_LARGE_SLIP_MIN_M,
                                    self._post_calib_lateral_recovery_effective_trigger())
                    if abs(lateral) > threshold:
                        self.publish_stop_speed()
                        if self._post_calib_trigger_confirmed(lateral, threshold):
                            self.nav_context["waypoint_recovery_pending"] = True
                            self.nav_context["waypoint_projection_pending"] = True
                        yield (0.0, 0.0)
                        continue
                    self._post_calib_trigger_confirmed(lateral, threshold)
                if (
                    not skip_rejoin_active
                    and not self.nav_context.get("waypoint_recovery_pending")
                    and self._record_waypoint_overshoot(t, distance, path_end)
                ):
                    self.nav_context["waypoint_recovery_pending"] = True
                    self.nav_context["waypoint_recovery_overshoot"] = True
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    continue
                if (
                    self.nav_context.get("waypoint_recovery_pending")
                    and not skip_rejoin_active
                ):
                    if not self._boundary_chassis_stopped():
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        continue
                    recovery_path = None
                    overshoot_recovery = bool(
                        self.nav_context.pop("waypoint_recovery_overshoot", False)
                    )
                    if self.nav_context.get("waypoint_projection_pending"):
                        start = self.latlon_to_utm(current_lat, current_lon)
                        end = self.latlon_to_utm(target_lat, target_lon)
                        recovery_path = self._segment_recovery_plan(start, end)
                        if not recovery_path:
                            self._pause_geofence_recovery_path_blocked(
                                "waypoint_recovery_outside_allowed_region"
                            )
                            yield (0.0, 0.0)
                            return
                    elif overshoot_recovery:
                        # 越点恢复不再做航段投影/候选路径搜索：直接朝当前
                        # 航点做分段转向+直线恢复，大角度偏差由现有航向
                        # 校准逐步转回，行驶中仍受逐帧围栏覆盖与 IO 保护。
                        current_point = self.latlon_to_utm(
                            current_lat, current_lon
                        )
                        target_point = self.latlon_to_utm(
                            target_lat, target_lon
                        )
                        recovery_path = [current_point, target_point]
                        if (
                            self.enable_geofence
                            and self.geofence_payload is not None
                        ):
                            self.nav_context["waypoint_recovery_outside_leg"] = (
                                not point_allowed_by_payload(
                                    current_point, self.geofence_payload
                                )
                            )
                            self._clear_geofence_path_retry()
                    elif self.enable_geofence:
                        current_point = self.latlon_to_utm(current_lat, current_lon)
                        target_point = self.latlon_to_utm(target_lat, target_lon)
                        plan_status, recovery_path = (
                            self._service_geofence_recovery_plan(
                                current_point, target_point
                            )
                        )
                        if plan_status == "blocked" or recovery_path is None:
                            if self._start_waypoint_low_clearance_recovery(
                                current_point, target_point,
                                target_lat, target_lon, distance,
                            ):
                                yield (0.0, 0.0)
                                continue
                            self._pause_geofence_recovery_path_blocked(
                                "waypoint_recovery_outside_allowed_region"
                            )
                            yield (0.0, 0.0)
                            return
                        self._clear_geofence_path_retry()
                    else:
                        recovery_path = [None, None]
                    self.nav_context["geofence_recovery_path"] = None
                    self.nav_context["geofence_recovery_path_index"] = 0
                    self.nav_context["waypoint_recovery_intermediate"] = None
                    route_target = (target_lat, target_lon)
                    if len(recovery_path) > 2:
                        try:
                            route_points_lonlat = [
                                utm_to_latlon(
                                    point,
                                    self.geofence_payload.get("utm_zone", []),
                                )[::-1]
                                for point in recovery_path
                            ]
                        except (TypeError, ValueError, IndexError, OverflowError):
                            self._pause_geofence_recovery_path_blocked(
                                "waypoint_recovery_intermediate_conversion_failed"
                            )
                            yield (0.0, 0.0)
                            return
                        self.nav_context["geofence_recovery_path"] = route_points_lonlat
                        self.nav_context["geofence_recovery_path_index"] = 1
                        route_target = (
                            route_points_lonlat[1][1],
                            route_points_lonlat[1][0],
                        )
                        self.nav_context["waypoint_recovery_intermediate"] = (
                            route_points_lonlat[1]
                        )
                    self.nav_context["waypoint_recovery_pending"] = False
                    self.nav_context["bridge_recovery_heading_guard"] = False
                    self.nav_context["bridge_recovery_straight_armed"] = False
                    self._clear_post_calib_bearing_hold()
                    self.nav_context["post_calib_bearing_hold_pending"] = False
                    self.nav_context["waypoint_projection_pending"] = False
                    self.nav_context["waypoint_recovery_brush_held_off"] = True
                    self.check_and_control_brush()
                    self.nav_context["waypoint_recovery_active"] = True
                    self.nav_context["waypoint_recovery_aligned"] = False
                    self.nav_context["force_bearing_recalib_count"] = 0
                    self.nav_context["force_bearing_mode"] = True
                    self.nav_context["waypoint_min_distance"] = distance
                    self.nav_context["waypoint_distance_growth_count"] = 0
                    self.nav_context["force_bearing_min_distance"] = distance
                    self.nav_context["distance_increase_count"] = 0
                    if not self._select_waypoint_recovery_leg(
                        current_lat, current_lon,
                        route_target[0], route_target[1],
                    ):
                        self._pause_waypoint_recovery_turn_blocked()
                        current_nav_state = NavState.PAUSE
                        yield (0.0, 0.0)
                        return
                    self._arrival_confirmation.reset()
                    self.get_logger().info(
                        f"[航段恢复] 航点{self.current_waypoint_idx}，目标={route_target}，"
                        f"方向={self.nav_context['waypoint_recovery_direction']}，"
                        f"车体航向={self.nav_context['force_bearing_target']:.1f}°"
                    )
                    yield (0.0, 0.0)
                    continue
                lateral_error = self.calculate_lateral_error(
                    current_pos, self.stanley_path_start, path_end
                )
                current_base_speed = self._speed_for_lateral_error_growth(
                    current_base_speed, lateral_error
                )
                if self.nav_context.get("force_bearing_mode"):
                    if (self.nav_context.get("slope_recovery_active")
                            and not skip_rejoin_active
                            and self.enable_geofence and (
                        self.geofence_payload is None or not segment_allowed_with_clearance(
                            self.latlon_to_utm(current_lat, current_lon),
                            self.latlon_to_utm(target_lat, target_lon),
                            self.geofence_payload,
                            self.geofence_recovery_clearance_m,
                        )
                    )):
                        self._pause_geofence_recovery_path_blocked(
                            "slope_recovery_outside_allowed_region"
                        )
                        yield (0.0, 0.0)
                        return
                    current_bearing = self._target_bearing_for_alignment(
                        current_lat, current_lon, target_lat, target_lon, distance=distance
                    )
                    self.nav_context["force_bearing_target"] = current_bearing
                    drive_direction = self._ensure_bridge_entry_direction(float(current_bearing))
                    alignment_heading = self._body_heading_for_drive_direction(
                        float(current_bearing), drive_direction
                    )
                    bearing_err = abs(self.normalize_angle(
                        alignment_heading - self.imu_yaw
                    ))
                    alignment_limit = FORCE_BEARING_ALIGN_DEG
                    align_blocked = False
                    # 进展清零与冷却对所有 force_bearing 生效：原来只在
                    # waypoint_recovery_active 内判定，普通桥架/坡面航点里
                    # 每次 15° 异常都只加计数，累计到上限就误报极限环
                    # （2026-12-11 现场：航点 91 连续报"反复触发4次/5次"，
                    # 其中多次仅 15.1°~15.6°，且从未有实际进展清零）。
                    last_align_time = self.nav_context.get(
                        "force_bearing_align_last_time"
                    )
                    last_align_distance = self.nav_context.get(
                        "force_bearing_align_last_distance"
                    )
                    if (
                        last_align_distance is not None
                        and abs(float(last_align_distance) - distance)
                        >= FORCE_BEARING_ALIGN_RESET_PROGRESS_M
                    ):
                        # 已有实际进展，清零极限环计数并允许下一次对准。
                        self.nav_context["force_bearing_recalib_count"] = 0
                        self.nav_context["force_bearing_align_last_distance"] = distance
                        self.nav_context["force_bearing_align_last_time"] = None
                    elif (
                        last_align_time is not None
                        and time.monotonic() - float(last_align_time)
                        < FORCE_BEARING_ALIGN_COOLDOWN_SEC
                        and last_align_distance is not None
                        and abs(float(last_align_distance) - distance)
                        < FORCE_BEARING_ALIGN_MIN_PROGRESS_M
                    ):
                        align_blocked = True
                    if bearing_err > alignment_limit and not align_blocked:
                        self.nav_context["force_bearing_align_last_time"] = (
                            time.monotonic()
                        )
                        self.nav_context["force_bearing_align_last_distance"] = distance
                        self.nav_context["force_bearing_recalib_count"] += 1
                        if self.nav_context["force_bearing_recalib_count"] > FORCE_BEARING_MAX_RECALIB:
                            self.get_logger().error(
                                f"[Stanley] force_bearing 原地对准反复触发{self.nav_context['force_bearing_recalib_count']}次"
                                f"（疑似极限环），暂停导航等待人工介入"
                            )
                            self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                            self.nav_context["calib_generator"] = None
                            self.nav_context["nav_state"] = NavState.PAUSE
                            self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
                            self.nav_context["pause_reason"] = "force_bearing_limit_cycle"
                            self.nav_context["manual_intervention_seen"] = False
                            self.nav_context["brush_active"] = self.brush_active
                            self.nav_running = False
                            self.publish_nav_state(NavState.PAUSE)
                            self.publish_stop_speed()
                            yield (0.0, 0.0)
                            return
                        # 航向偏差大→先原地旋转对准目标，防止追尾螺旋
                        self.get_logger().warn(
                            f"[Stanley] force_bearing 航向偏差{bearing_err:.1f}°>"
                            f"{alignment_limit:.1f}°，原地旋转对准{alignment_heading:.1f}°")
                        aligned = yield from self._calibrate_with_boundary_retreat(
                            alignment_heading, target_waypoint, "force_bearing原地对准")
                        if not aligned:
                            if self.nav_context.get("nav_state") != NavState.PAUSE:
                                self.get_logger().error(
                                    "[Stanley] force_bearing 原地对准失败"
                                    "（脱困或校准耗尽），停车等待人工处理"
                                )
                                # 航向超时未达标已单独置 2048 时不再叠加 128，保持故障码含义单一。
                                if not (getattr(self, "rtk_error_code", 0) & ERROR_CALIB_HEADING_NOT_REACHED):
                                    self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                                self.nav_context["calib_generator"] = None
                                self.nav_context["calibration_active"] = False
                                self.nav_context["nav_state"] = NavState.PAUSE
                                self.nav_context["pre_pause_state"] = (
                                    NavState.WAYPOINT_MOVE
                                )
                                self.nav_context["pause_reason"] = (
                                    "force_bearing_calib_failed"
                                )
                                self.nav_context["manual_intervention_seen"] = False
                                self.nav_context["brush_active"] = self.brush_active
                                self.nav_running = False
                                self.publish_nav_state(NavState.PAUSE)
                                self.publish_stop_speed()
                            yield (0.0, 0.0)
                            return
                        continue
                    if self._force_bearing_diverging(distance):
                        self.get_logger().error(
                            f"[Stanley] force_bearing 持续背离目标（距最近点+{FORCE_BEARING_DIVERGE_DIST}m超"
                            f"{FORCE_BEARING_DIVERGE_COUNT}帧，当前{distance:.2f}m），暂停导航等待人工介入"
                        )
                        self.set_rtk_error_bits(ERROR_CALIB_TIMEOUT)
                        self.nav_context["calib_generator"] = None
                        self.nav_context["nav_state"] = NavState.PAUSE
                        self.nav_context["pre_pause_state"] = NavState.WAYPOINT_MOVE
                        self.nav_context["pause_reason"] = "force_bearing_diverge"
                        self.nav_context["manual_intervention_seen"] = False
                        self.nav_context["brush_active"] = self.brush_active
                        self.nav_running = False
                        self.publish_nav_state(NavState.PAUSE)
                        self.publish_stop_speed()
                        yield (0.0, 0.0)
                        return
                    path_direction = current_bearing
                elif self.nav_context.get("bearing_mode_locked"):
                    path_direction = self.calculate_bearing(current_lat, current_lon, target_lat, target_lon)
                else:
                    path_direction = self.stanley_path_direction

                bridge_drive_direction = self._ensure_bridge_entry_direction(
                    path_direction
                )
                post_calib_bearing = self._update_post_calib_bearing_hold(
                    current_lat, current_lon, target_lat, target_lon,
                    distance, bridge_drive_direction,
                )
                if self.nav_context.get("nav_state") != NavState.WAYPOINT_MOVE:
                    current_nav_state = self.nav_context["nav_state"]
                    self.publish_stop_speed()
                    yield (0.0, 0.0)
                    continue
                # 回线未收敛时已置 PAUSE；必须先停车退出本帧，禁止继续用
                # Stanley 大差速纠偏。标志只消费一次，人工重新 AUTO 后可继续。
                if self.nav_context.pop(
                    "post_calib_lateral_recovery_failed", False
                ):
                    self.publish_stop_speed()
                    current_nav_state = NavState.PAUSE
                    yield (0.0, 0.0)
                    continue
                post_calib_lateral_recovery = self.nav_context.get(
                    "post_calib_lateral_recovery_active", False
                )
                post_calib_control = post_calib_bearing or post_calib_lateral_recovery
                if post_calib_control:
                    # 起步保护与回线补偿都使用 _update_post_calib_bearing_hold
                    # 给出的最终方位；回线时该方位已含有限横向补偿角。
                    path_direction = self.nav_context[
                        "post_calib_bearing_hold_target"
                    ]
                    if post_calib_lateral_recovery and self.enable_geofence:
                        # 回线只允许 FORWARD，按实际下发方位检查前视线段。
                        recovery_start_distance = self.nav_context.get(
                            "post_calib_lateral_recovery_start_distance"
                        )
                        recovery_travelled = (
                            recovery_start_distance - distance
                            if recovery_start_distance is not None else 0.0
                        )
                        recovery_lookahead = (
                            POST_CALIB_LATERAL_RECOVERY_INITIAL_LOOKAHEAD_M
                            if recovery_travelled
                            < POST_CALIB_LATERAL_RECOVERY_INITIAL_DISTANCE_M
                            else POST_CALIB_LATERAL_RECOVERY_LOOKAHEAD_M
                        )
                        (
                            decision,
                            limited_bearing,
                            limited_correction,
                            limited_lookahead,
                        ) = self._service_post_calib_lateral_recovery(
                            current_lat,
                            current_lon,
                            target_lat,
                            target_lon,
                            path_direction,
                            recovery_lookahead,
                            bridge_drive_direction,
                        )
                        if decision == "pending":
                            self.publish_stop_speed()
                            yield (0.0, 0.0)
                            continue
                        if decision == "limited":
                            path_direction = limited_bearing
                            self.nav_context[
                                "post_calib_lateral_recovery_correction_deg"
                            ] = limited_correction
                            self.nav_context[
                                "post_calib_bearing_hold_target"
                            ] = path_direction
                            if not self.nav_context.get(
                                "post_calib_lateral_recovery_limited_active",
                                False,
                            ):
                                self.nav_context[
                                    "post_calib_lateral_recovery_limited_active"
                                ] = True
                                self.get_logger().info(
                                    f"[电子围栏] 回线前视受限，改用"
                                    f"{limited_lookahead:.1f}m前视/"
                                    f"{limited_correction:+.1f}°补偿"
                                )
                        elif decision == "blocked":
                            if self._start_post_calib_restricted_entry(
                                target_waypoint
                            ):
                                # 横向补偿不可行但目标航向直线安全：
                                # 取消补偿，沿校准航向低速直行。
                                path_direction = self.normalize_angle(
                                    float(target_waypoint[2])
                                )
                            else:
                                anchor_waypoint = (
                                    self._post_calib_anchor_return_target()
                                )
                                if anchor_waypoint is not None:
                                    self._start_post_calib_anchor_return(
                                        anchor_waypoint
                                    )
                                    anchor_result = yield from (
                                        self._run_post_calib_anchor_return(
                                            anchor_waypoint
                                        )
                                    )
                                    self.nav_context[
                                        "post_calib_anchor_return_active"
                                    ] = False
                                    if anchor_result == RetreatResult.SUCCESS:
                                        self._finish_post_calib_anchor_return()
                                        self.publish_stop_speed()
                                        yield (0.0, 0.0)
                                        continue
                                    self.nav_context["retreat_enabled"] = False
                                    self._clear_retreat_context()
                                motion_start = self.nav_context.get(
                                    "post_calib_lateral_recovery_motion_start_time"
                                )
                                self._fail_post_calib_lateral_recovery(
                                    lateral_error,
                                    recovery_travelled,
                                    time.monotonic() - (motion_start or time.monotonic()),
                                    "回线候选路径被围栏阻断且无安全直线接入",
                                )
                                yield (0.0, 0.0)
                                return
                    if self.nav_context.get(
                        "post_calib_lateral_recovery_motion_start_time"
                    ) is None:
                        # 规划已返回并允许行驶，从这里开始计算6s回线运动超时。
                        self.nav_context[
                            "post_calib_lateral_recovery_motion_start_time"
                        ] = time.monotonic()
                effective_direction = self._resolve_waypoint_control_heading(
                    path_direction, distance
                )
                last_effective = self.nav_context.get(
                    "last_effective_path_direction"
                )
                if (
                    last_effective is None
                    or abs(self.normalize_angle(
                        effective_direction - float(last_effective)
                    )) > 1.0
                ):
                    self.nav_context["last_effective_path_direction"] = (
                        effective_direction
                    )
                    self.nav_context["angle_abnormal_count"] = 0
                    self.heading_abnormal_start_time = None
                    self.heading_timed_out = False
                path_direction = effective_direction
                control_heading = self.imu_yaw
                if bridge_drive_direction == "BACKWARD":
                    control_heading = self.normalize_angle(self.imu_yaw + 180.0)
                recalib_target_heading = path_direction
                if bridge_drive_direction == "BACKWARD":
                    recalib_target_heading = self.normalize_angle(
                        path_direction + 180.0
                    )
                heading_err = self.normalize_angle(path_direction - control_heading)
                # force_bearing_mode 或校准后起步保护时只按航向控制，跳过重校准
                in_bearing_mode = (
                    self.nav_context.get("force_bearing_mode", False)
                    or post_calib_control
                )
                # 回线方位已包含横向补偿角，再叠加 Stanley 横向项会重复纠偏。
                bearing_only_control = (
                    self.nav_context.get("force_bearing_mode", False)
                    or post_calib_control
                    or (
                        distance <= BRIDGE_STRAIGHT_APPROACH_DISTANCE
                        and self._is_bridge_area_name(
                            self.get_cleaning_area_for_waypoint()
                        )
                        and abs(heading_err) <= BRIDGE_STRAIGHT_HEADING_TOLERANCE_DEG
                        and abs(lateral_error) <= BRIDGE_STRAIGHT_MAX_LATERAL_ERROR_M
                        and not self.nav_context.get("waypoint_recovery_active")
                        and not post_calib_lateral_recovery
                    )
                )
                if (path_initialized_now
                        and not in_bearing_mode
                        and abs(heading_err) > HEADING_ABNORMAL_THRESHOLD):
                    handled = self._start_slope_heading_recovery(
                        lateral_error, distance, current_lat, current_lon,
                        target_lat, target_lon,
                        bridge_drive_direction,
                        "新航段首帧横向滑移，按目标方位校准",
                    )
                    if handled:
                        if handled == "blocked":
                            yield (0.0, 0.0)
                            return
                        current_nav_state = NavState.WAYPOINT_CALIB
                        yield (0.0, 0.0)
                        continue
                    self.start_heading_recalibration(
                        recalib_target_heading,
                        heading_err,
                        "新航段首帧航向差过大，先停车校准"
                    )
                    current_nav_state = NavState.WAYPOINT_CALIB
                    yield (0.0, 0.0)
                    continue
                if abs(heading_err) > HEADING_ABNORMAL_THRESHOLD:
                    if not in_bearing_mode and not self.boundary_correct_locked:
                        self.nav_context["angle_abnormal_count"] += 1
                        if self.heading_abnormal_start_time is None:
                            self.heading_abnormal_start_time = time.monotonic()
                    else:
                        self.nav_context["angle_abnormal_count"] = 0
                        self.heading_abnormal_start_time = None
                        self.heading_timed_out = False
                else:
                    self.nav_context["angle_abnormal_count"] = 0
                    self.heading_abnormal_start_time = None
                    self.heading_timed_out = False

                # 连续航向异常触发即时重校准；同航点≥2次则切换到方位角直行模式
                if self.nav_context["angle_abnormal_count"] >= ANGLE_ABNORMAL_COUNT:
                    abnormal_count = self.nav_context["angle_abnormal_count"]
                    self.get_logger().warn(
                        f"[Stanley] 航向异常持续{abnormal_count}帧："
                        f"hdg_err={heading_err:.1f}°，同航点第{self.nav_context['waypoint_recalib_count'] + 1}次校准"
                    )
                    self.nav_context["angle_abnormal_count"] = 0
                    # 横向偏差明显且确有运动时，优先用分段转向+沿航向回位，
                    # 而不是直接进入 bearing-only/force_bearing。
                    if self._should_start_waypoint_slip_recovery(
                        lateral_error, distance, bridge_drive_direction,
                        current_lat, current_lon, target_lat, target_lon,
                    ):
                        if self._start_waypoint_slip_recovery(
                            recalib_target_heading, lateral_error, distance,
                            current_lat, current_lon,
                        ):
                            current_nav_state = NavState.WAYPOINT_CALIB
                            yield (0.0, 0.0)
                            continue
                        if self.nav_context.get("nav_state") == NavState.PAUSE:
                            current_nav_state = NavState.PAUSE
                            yield (0.0, 0.0)
                            continue
                    handled = self._start_slope_heading_recovery(
                        lateral_error, distance, current_lat, current_lon,
                        target_lat, target_lon,
                        bridge_drive_direction, "横向滑移后首轮按目标方位恢复",
                    )
                    if handled:
                        if handled == "blocked":
                            yield (0.0, 0.0)
                            return
                        current_nav_state = NavState.WAYPOINT_CALIB
                        yield (0.0, 0.0)
                        continue
                    self.nav_context["waypoint_recalib_count"] += 1
                    if self.nav_context["waypoint_recalib_count"] >= 2:
                        if self._prefer_bridge_arrival_over_force_bearing(
                            distance
                        ):
                            # 桥架端点已进入放宽后的 0.20m 到点范围：
                            # 先确认到点并校准到航点航向，不再按当前位置
                            # 到航点的方位做大角度掉头，避免转向滑移越界。
                            self.nav_context["force_bearing_mode"] = False
                            self.nav_context["angle_abnormal_count"] = 0
                            self.heading_abnormal_start_time = None
                            self.heading_timed_out = False
                            self.publish_stop_speed()
                            yield (0.0, 0.0)
                            continue
                        self.nav_context["force_bearing_mode"] = True
                        self.nav_context["angle_abnormal_count"] = 0
                        self.heading_abnormal_start_time = None
                        self.heading_timed_out = False
                        # 方位角直行后旧航段方向不再代表实际控制方向，
                        # 清除缓存避免下一帧用旧方向再次触发校准。
                        segment_direction = self.stanley_path_direction
                        self.stanley_path_start = None
                        self.stanley_path_direction = None
                        target_lon, target_lat, _ = target_waypoint
                        fixed_bearing = self._target_bearing_for_alignment(
                            current_lat, current_lon, target_lat, target_lon,
                            distance=distance,
                            segment_direction=segment_direction,
                        )
                        self.nav_context["force_bearing_target"] = fixed_bearing
                        alignment_heading = self._body_heading_for_drive_direction(
                            fixed_bearing, bridge_drive_direction
                        )
                        self.get_logger().warn(
                            f"[Stanley] 同航点≥2次航向异常，先原地旋转校准到"
                            f"目标方位{fixed_bearing:.1f}°（车体{alignment_heading:.1f}°），再直行"
                        )
                        self.start_heading_recalibration(
                            alignment_heading,
                            self.normalize_angle(alignment_heading - self.imu_yaw),
                            f"同航点第{self.nav_context['waypoint_recalib_count']}次航向异常"
                        )
                        current_nav_state = NavState.WAYPOINT_CALIB
                        yield (0.0, 0.0)
                        continue
                    self.start_heading_recalibration(
                        recalib_target_heading,
                        heading_err,
                        f"航向异常持续{abnormal_count}帧"
                    )
                    current_nav_state = NavState.WAYPOINT_CALIB
                    yield (0.0, 0.0)
                    continue

                stanley_path_direction = path_direction
                stanley_base_speed = current_base_speed
                if post_calib_lateral_recovery:
                    # 回线阶段先低速直线接入：限制基础轮速和参与 Stanley 的
                    # 航向误差，避免一次性大差速画弧把车带出围栏。
                    stanley_base_speed = min(
                        current_base_speed,
                        LINEAR_SPEED_BASE
                        * POST_CALIB_LATERAL_RECOVERY_SPEED_SCALE,
                    )
                    heading_limit = (
                        POST_CALIB_LATERAL_RECOVERY_MAX_CONTROL_HEADING_DEG
                    )
                    stanley_path_direction = self.normalize_angle(
                        control_heading
                        + max(-heading_limit, min(heading_limit, heading_err))
                    )

                left_speed, right_speed = self.stanley_steering_control(
                    current_pos=current_pos,
                    current_heading=control_heading,
                    path_start=self.stanley_path_start,
                    path_end=path_end,
                    path_direction=stanley_path_direction,
                    velocity=stanley_base_speed,
                    distance_to_target=distance,
                    bearing_only=bearing_only_control,
                    drive_direction=bridge_drive_direction,
                )

                left_speed, right_speed = self.map_stanley_wheel_speeds(
                    left_speed, right_speed, bridge_drive_direction
                )

                left_speed, right_speed = self._apply_travel_boundary(left_speed, right_speed)
                if self._update_traction_watchdog(left_speed, right_speed):
                    current_nav_state = NavState.PAUSE
                    yield (0.0, 0.0)
                    continue
                if self.nav_context.get("nav_state") == NavState.PAUSE:
                    current_nav_state = NavState.PAUSE

                if abs(self.nav_context["last_distance"] - distance) > 0.5:
                    self.nav_context["last_distance"] = distance
                    lateral_err = self.calculate_lateral_error(current_pos, self.stanley_path_start, path_end)
                    self.get_logger().debug(
                        f"[Stanley] 航点{self.current_waypoint_idx}：距离{distance:.2f}m, left={left_speed:.2f}, right={right_speed:.2f}, "
                        f"base={current_base_speed:.2f}, scale={speed_scale:.2f}, "
                        f"lat_err={lateral_err:.3f}m, hdg_err={heading_err:.1f}°, path_dir={path_direction:.1f}°, imu={self.imu_yaw:.1f}°, t={t:.3f}"
                    )

                yield (left_speed, right_speed)
        # 所有航点完成
        self.get_logger().info("[ROSNode] RTK多点导航全部完成")
        self.nav_context["nav_state"] = NavState.COMPLETED
        self.finish_navigation_task()
        yield (0.0, 0.0)

    # ================== 原有RTKControlNode核心方法 ==================
    def _motion_brush_action(self, moving: bool) -> int:
        """首个 start 航点校准并推进索引后，才允许随有效清扫区间启刷。"""
        state = self.nav_context.get("nav_state")
        paused = state == NavState.PAUSE
        if paused:
            reason = self.nav_context.get("pause_reason")
            if (
                not reason
                or reason in MANUAL_INTERVENTION_PAUSE_REASONS
                or reason == "geofence_stop"
                or reason == "auto_heading_gate_timeout"
            ):
                return RtkMotionCommand.DISABLE
            state = self.nav_context.get("pre_pause_state")

        index = self.current_waypoint_idx
        route_size = len(self.waypoints) - int(self.return_to_loading_added)
        if (
            self.current_control_mode != ControlMode.AUTO_CLEANING
            or state not in (NavState.WAYPOINT_MOVE, NavState.WAYPOINT_CALIB)
            or not 0 <= index < route_size
            or not self._brush_interval_active(index)
            or index == self.brush_start_indices[0]
        ):
            return RtkMotionCommand.DISABLE
        if self.nav_context.get("waypoint_recovery_active"):
            return RtkMotionCommand.HOLD_ZERO
        if self._edge_turn_brush_off_active():
            if self._edge_turn_brush_reverse_active() and moving and not paused:
                return RtkMotionCommand.RUN
            return RtkMotionCommand.HOLD_ZERO
        return RtkMotionCommand.RUN if moving and not paused else RtkMotionCommand.HOLD_ZERO

    def _evaluate_edge_turn_brush_off(self, target_heading: float) -> bool:
        """航点转角超过阈值视为围栏边缘掉头；条带中间的加密点转角接近 0。"""
        if not getattr(self, "brush_off_on_edge_turn", True):
            return False
        index = self.current_waypoint_idx
        if 0 < index <= len(self.waypoints):
            previous = self.waypoints[index - 1]
        elif index == 0 and getattr(self, "cross_file_last_waypoint", None):
            previous = self.cross_file_last_waypoint
        else:
            return False
        turn = abs(self.normalize_angle(target_heading - self.get_path_heading(previous)))
        return turn > getattr(self, "brush_off_turn_threshold_deg", 30.0)

    def _edge_turn_brush_off_active(self) -> bool:
        """仅航点终点校准期间生效，航向恢复/越点恢复不停刷。"""
        state = self.nav_context.get("nav_state")
        if state == NavState.PAUSE:
            state = self.nav_context.get("pre_pause_state")
        return (
            state == NavState.WAYPOINT_CALIB
            and self.nav_context.get("calib_origin") == CalibOrigin.WAYPOINT_FINAL
            and bool(self.nav_context.get("calib_edge_turn_brush_off"))
        )

    def _edge_turn_brush_reverse_active(self) -> bool:
        """仅配置了 reverse 的区域在边缘转向时反向运转两路滚刷。"""
        if not self._edge_turn_brush_off_active():
            return False
        index = self.current_waypoint_idx
        areas = getattr(self, "waypoint_areas", None) or []
        if not 0 <= index < len(areas):
            return False
        area_modes = getattr(self, "edge_turn_brush_area_modes", None) or {}
        return area_modes.get(areas[index]) == "reverse"

    def _mark_edge_turn_brush_reverse_hold_pending(self):
        """反向转向帧只登记待延长，换边第一帧再启动距离/时间窗口。"""
        self.nav_context["edge_turn_brush_reverse_hold_pending"] = True

    def _activate_edge_turn_brush_reverse_hold(self):
        """换边短距离第一帧启动反向滚刷窗口。"""
        context = self.nav_context
        if context.get("edge_turn_brush_reverse_hold_active"):
            return
        if not context.get("edge_turn_brush_reverse_hold_pending"):
            return
        context["edge_turn_brush_reverse_hold_pending"] = False
        context["edge_turn_brush_reverse_hold_active"] = True
        context["edge_turn_brush_reverse_hold_start_gps"] = (
            tuple(self.current_gps) if self.current_gps else None
        )
        context["edge_turn_brush_reverse_hold_start_time"] = time.monotonic()
        context["edge_turn_brush_reverse_hold_until_waypoint"] = (
            self.current_waypoint_idx
        )
        self.get_logger().info(
            f"[RTKNav] 边缘转向反向滚刷延长至换边短距离"
            f"（最大{EDGE_TURN_BRUSH_REVERSE_EXTEND_M:.1f}m）"
        )

    def _clear_edge_turn_brush_reverse_hold(self):
        context = self.nav_context
        context["edge_turn_brush_reverse_hold_pending"] = False
        context["edge_turn_brush_reverse_hold_active"] = False
        context["edge_turn_brush_reverse_hold_start_gps"] = None
        context["edge_turn_brush_reverse_hold_start_time"] = None
        context["edge_turn_brush_reverse_hold_until_waypoint"] = None

    def _edge_turn_brush_reverse_hold_valid(self) -> bool:
        """换边短距离内保持反向滚刷；到点、超距或超时后恢复。"""
        context = self.nav_context
        if not context.get("edge_turn_brush_reverse_hold_active"):
            return False
        until = context.get("edge_turn_brush_reverse_hold_until_waypoint")
        if until is not None and self.current_waypoint_idx > int(until):
            self._clear_edge_turn_brush_reverse_hold()
            return False
        start_time = context.get("edge_turn_brush_reverse_hold_start_time")
        if (
            start_time is not None
            and time.monotonic() - start_time
            > EDGE_TURN_BRUSH_REVERSE_EXTEND_TIMEOUT
        ):
            self._clear_edge_turn_brush_reverse_hold()
            return False
        start_gps = context.get("edge_turn_brush_reverse_hold_start_gps")
        if start_gps is not None:
            drift_fn = getattr(self, "_calibration_position_drift", None)
            if callable(drift_fn):
                drift = drift_fn(start_gps)
                if drift is not None and drift > EDGE_TURN_BRUSH_REVERSE_EXTEND_M:
                    self._clear_edge_turn_brush_reverse_hold()
                    return False
        return True

    def _keep_brush_during_waypoint_stop(self) -> bool:
        return (
            self.brush_active
            and not self._edge_turn_brush_off_active()
            and not self._post_calib_brush_held_off()
            and self.current_control_mode == ControlMode.AUTO_CLEANING
            and self.nav_context.get("nav_state") == NavState.WAYPOINT_CALIB
            and self.last_gps_status == 4
            and self.last_orientation_status == 4
            and self.rtk_solution_ready
            and self._position_sample_trusted
            and not self._is_calibration_boundary_active()
        )

    def _get_motion_brush_speed(
        self, left_rpm: float, right_rpm: float, *, stop: bool = False,
    ) -> float:
        """根据最终车体运动方向返回滚刷转速，转向时保持最近一次行驶方向。"""
        if (stop or not self.brush_active or self.nav_context.get("waypoint_recovery_active")
                or getattr(self, "geofence_recovery_active", False)):
            return 0.0
        if self._edge_turn_brush_off_active():
            if (
                not self._edge_turn_brush_reverse_active()
                or not (left_rpm or right_rpm)
            ):
                return 0.0
            self._mark_edge_turn_brush_reverse_hold_pending()
            normal_speed = (
                -abs(self.brush_speed_rpm)
                if self._last_brush_drive_direction == "BACKWARD"
                else abs(self.brush_speed_rpm)
            )
            return -normal_speed

        if (
            self.nav_context.get("edge_turn_brush_reverse_hold_pending")
            and (left_rpm or right_rpm)
        ):
            self._activate_edge_turn_brush_reverse_hold()
        if self._edge_turn_brush_reverse_hold_valid():
            motion = self._get_motion_direction_from_speed(left_rpm, right_rpm)
            if motion in ("FORWARD", "BACKWARD"):
                self._last_brush_drive_direction = motion
            if not (left_rpm or right_rpm):
                return 0.0
            normal_speed = (
                -abs(self.brush_speed_rpm)
                if self._last_brush_drive_direction == "BACKWARD"
                else abs(self.brush_speed_rpm)
            )
            return -normal_speed

        motion = self._get_motion_direction_from_speed(left_rpm, right_rpm)
        if motion in ("FORWARD", "BACKWARD"):
            self._last_brush_drive_direction = motion
        if self._last_brush_drive_direction == "BACKWARD":
            return -abs(self.brush_speed_rpm)
        return abs(self.brush_speed_rpm)

    def _recovery_motion_allowed(self, left_rpm, right_rpm):
        """检查当前车心和下一控制周期的有向轨迹。只有专用回边允许从区外起步。"""
        recovery = self.geofence_recovery if self.geofence_recovery_active else None
        if (not self.current_gps or not self._position_sample_trusted
                or (recovery and recovery.get("boundary_violation"))
                or not self.geofence_payload or not math.isfinite(self.imu_yaw)):
            return False
        payload = self._geofence_recovery_safety_payload()
        start = self.latlon_to_utm(*self.current_gps[::-1])
        distance = (right_rpm - left_rpm) * 0.5 * WHEEL_RPM_TO_MPS * 0.1
        lon, lat = offset_latlon_by_heading(*self.current_gps, self.imu_yaw, distance)
        end = self.latlon_to_utm(lat, lon)
        if point_allowed_by_payload(start, payload):
            if recovery:
                recovery["entered_fence"] = True
                target = recovery.get("target")
                if (distance and (target is None or math.dist(end, target) >= math.dist(start, target)
                                  or not segment_allowed_by_payload(start, target, payload))):
                    return False
            return not distance or segment_allowed_by_payload(start, end, payload)
        if not recovery or recovery.get("entered_fence"):
            return False
        target = recovery.get("target")
        return (target is not None and self._outside_retreat_leg_allowed(start, target, payload)
                and (not distance or (math.dist(end, target) < math.dist(start, target)
                                      and self._outside_retreat_leg_allowed(end, target, payload))))

    def _publish_motor_speed(
        self, left_rpm: float, right_rpm: float, *,
        stop: bool = False, publish_legacy: bool = True,
        keep_brush: bool = False,
    ) -> None:
        """校验并发布两种底盘协议共用的安全轮速。"""
        now = self.get_clock().now()
        keep_brush = keep_brush and (
            self.brush_active
            and self.current_control_mode == ControlMode.AUTO_CLEANING
            and self.nav_context.get("nav_state") != NavState.PAUSE
            and self.last_gps_status == 4
            and self.last_orientation_status == 4
            and self.rtk_solution_ready
            and self._position_sample_trusted
            and not self._is_calibration_boundary_active()
            and not self._boundary_motion_inhibited(time.monotonic())
        )
        keep_brush = keep_brush or (
            not left_rpm and not right_rpm
            and self._keep_brush_during_waypoint_stop()
        )
        if self.nav_context.get("waypoint_recovery_active") or getattr(self, "geofence_recovery_active", False):
            keep_brush = False
        if (self.nav_context.get("nav_state") == NavState.PAUSE
                or self._rtk_motion_hold or self._rtk_motion_stale(now.nanoseconds)):
            left_rpm = right_rpm = 0.0
            stop = True
            keep_brush = False
        elif (left_rpm or right_rpm) and self.current_control_mode == ControlMode.AUTO_CLEANING:
            motion = self._get_motion_direction_from_speed(left_rpm, right_rpm)
            if self._boundary_motion_inhibited(time.monotonic()) or (
                motion and self._boundary_blocks_motion(motion)
            ):
                left_rpm = right_rpm = 0.0
                stop = True
            elif (getattr(self, "enable_geofence", False)
                  and (self.geofence_recovery_active or self.nav_context.get("waypoint_recovery_active")
                       or self.nav_context.get("post_calib_lateral_recovery_active")
                       or self.nav_context.get("waypoint_slip_recovery_active")
                       or self.nav_context.get("retreat_active")
                       or self.nav_context.get("degenerate_escape_active")
                       or self.nav_context.get("post_calib_anchor_return_active")
                       or self.nav_context.get("bridge_entry_direction") == "BACKWARD"
                       or right_rpm < left_rpm)
                  and not self._recovery_motion_allowed(left_rpm, right_rpm)):
                left_rpm = right_rpm = 0.0
                keep_brush = False
                stop = True
                if self.geofence_recovery_active:
                    self.geofence_recovery["boundary_violation"] = True
                self.get_logger().warn("[电子围栏] 当前或前视轨迹不允许，停车", throttle_duration_sec=1.0)
        brush_rpm = self._get_motion_brush_speed(
            left_rpm, right_rpm, stop=stop and not keep_brush
        )
        if publish_legacy:
            self._last_motor_left, self._last_motor_right = left_rpm, right_rpm
            if left_rpm or right_rpm:
                self._boundary_stop_stamp_ns = None
                self._boundary_stop_monotonic = None
            elif self._boundary_stop_stamp_ns is None:
                self._boundary_stop_stamp_ns = now.nanoseconds
                self._boundary_stop_monotonic = time.monotonic()
            legacy = Vector3()
            legacy.x = float(left_rpm)
            legacy.y = float(right_rpm)
            legacy.z = brush_rpm
            self.motor_speed_pub.publish(legacy)

        command = RtkMotionCommand()
        command.stamp = now.to_msg()
        command.left_rpm = float(left_rpm)
        command.right_rpm = float(right_rpm)
        command.brush_action = self._motion_brush_action(
            bool(left_rpm or right_rpm) or keep_brush
        )
        command.brush_rpm = (
            brush_rpm if command.brush_action == RtkMotionCommand.RUN else 0.0
        )
        self.motion_command_pub.publish(command)

    def publish_stop_speed(self):
        """发布零轮速；可信的普通航点校准停车期间保持滚刷运行。"""
        keep_brush = self._keep_brush_during_waypoint_stop()
        self._publish_motor_speed(0.0, 0.0, stop=True, keep_brush=keep_brush)

    def publish_brush_speed(self, speed: float):
        """发布滚刷速度指令（仅更新标志位，不单独发布）"""
        self.brush_active = (speed != 0)
        self.get_logger().info(f"[RTKNav] 设置滚刷状态: {'开启' if self.brush_active else '关闭'}")

    def _brush_interval_active(self, index: int) -> bool:
        """取航点当前位置之前或同位置的最后一个标记，同索引时停刷优先。"""
        start_count = bisect_right(self.brush_start_indices, index)
        stop_count = bisect_right(self.brush_stop_indices, index)
        return start_count > 0 and (
            stop_count == 0
            or self.brush_start_indices[start_count - 1] > self.brush_stop_indices[stop_count - 1]
        )

    def _post_calib_brush_held_off(self) -> bool:
        """回线进行中或失败后保持滚刷关闭，直到横向误差确认收敛。"""
        return bool(
            self.nav_context.get("post_calib_brush_hold_off")
            or self.nav_context.get("post_calib_lateral_recovery_active")
            or self.nav_context.get("post_calib_lateral_recovery_failed")
        )

    def check_and_control_brush(self):
        """按当前目标航点更新 AIMotor 滚刷状态，保留标记以支持双向跳转。"""
        active = (
            self._brush_interval_active(self.current_waypoint_idx)
            and not self._post_calib_brush_held_off()
            and not self.nav_context.get(
                "waypoint_recovery_brush_held_off", False
            )
        )
        if active != self.brush_active:
            self.publish_brush_speed(self.brush_speed_rpm if active else 0.0)

    def publish_nav_state(self, state: NavState):
        """发布带原因和序号的导航状态，避免底盘消费延迟的旧暂停消息。"""
        state_msg = String()
        nav_state = state if isinstance(state, str) else state.value
        pause_reason = self.nav_context.get("pause_reason") if nav_state == NavState.PAUSE else None
        if nav_state == NavState.PAUSE and not pause_reason:
            if self.nav_context.get("nav_state") != NavState.PAUSE:
                # 生成器本地状态仍停留在旧的PAUSE，共享上下文已由人工确认/
                # 航向门控等切出；丢弃这条过期PAUSE，避免底盘误切HOLD。
                return
            pause_reason = "unspecified_pause"
            self.nav_context["pause_reason"] = pause_reason
            self.get_logger().warn(
                "[RTKNav] PAUSE缺少暂停原因，按unspecified_pause发布"
            )
        recovery_terminal = bool(
            self.nav_context.get("post_calib_recovery_terminal", False)
        )
        internal_retry_pause = bool(
            pause_reason == POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON
            and not recovery_terminal
        )
        state_msg.data = json.dumps({
            "nav_state": nav_state,
            "pause_reason": pause_reason,
            "auto_resume": bool(
                nav_state == NavState.PAUSE
                and pause_reason
                and (
                    internal_retry_pause
                    or (
                        pause_reason not in MANUAL_INTERVENTION_PAUSE_REASONS
                        and pause_reason != "auto_heading_gate_timeout"
                        and (
                            pause_reason != "geofence_stop"
                            or self.nav_context.get("geofence_auto_resume_allowed", False)
                        )
                    )
                )
            ),
            "post_calib_recovery_phase": self.nav_context.get(
                "post_calib_recovery_phase", POST_CALIB_RECOVERY_PHASE_IDLE
            ),
            "post_calib_recovery_retry_count": int(self.nav_context.get(
                "post_calib_recovery_retry_count", 0
            ) or 0),
            "post_calib_recovery_terminal": recovery_terminal,
            "seq": self._nav_state_seq + 1,
        }, ensure_ascii=False, separators=(",", ":"))
        self._nav_state_seq += 1
        if nav_state in (
                NavState.PAUSE,
                NavState.IDLE,
                NavState.COMPLETED,
                NavState.INITIAL_MOVE,
        ):
            # 暂停/离开自动航段时丢弃旧屏蔽会话；重新进入 AUTO 后，
            # 只有当前区域和状态仍满足配置时才会重新建立会话。
            self._exit_ultrasonic_suppression(
                f"nav_state={nav_state}"
            )
        self.nav_state_pub.publish(state_msg)

    def publish_nav_context(self):
        """发布 nav_context 快照（JSON），便于调试定位问题"""
        now = time.monotonic()
        episode = self._fallback_episode or {}
        age_or_none = lambda stamp: (
            max(0.0, now - stamp)
            if stamp is not None and math.isfinite(float(stamp))
            else None
        )
        ctx = {
            "nav_state": self.nav_context.get("nav_state", ""),
            "current_waypoint_idx": self.current_waypoint_idx,
            "total_waypoints": len(self.waypoints),
            "nav_running": self.nav_running,
            "rtk_error_code": self.rtk_error_code,
            "pre_pause_state": self.nav_context.get("pre_pause_state"),
            "pause_reason": self.nav_context.get("pause_reason"),
            "manual_intervention_seen": self.nav_context.get("manual_intervention_seen", False),
            "force_bearing_mode": self.nav_context.get("force_bearing_mode", False),
            "force_bearing_target": self.nav_context.get("force_bearing_target"),
            "bearing_mode_locked": self.nav_context.get("bearing_mode_locked", False),
            "angle_abnormal_count": self.nav_context.get("angle_abnormal_count", 0),
            "is_angle_recalib": self.nav_context.get("is_angle_recalib", False),
            "calibration_active": self.nav_context.get("calibration_active", False),
            "calib_origin": self.nav_context.get("calib_origin"),
            "calib_target_heading": self.nav_context.get("calib_target_heading"),
            "calib_slip_compensation_enabled": getattr(
                self, "enable_calib_slip_compensation", False
            ),
            "calib_slip_compensation_active": self.nav_context.get(
                "calib_slip_compensation_active", False
            ),
            "calib_prebias_waypoint": self.nav_context.get("calib_prebias_waypoint"),
            "retreat_enabled": self.nav_context.get("retreat_enabled", False),
            "retreat_active": self.nav_context.get("retreat_active", False),
            "ultrasonic_suppression_active": self.ultrasonic_suppression_active,
            "ultrasonic_suppression_area": self.ultrasonic_suppression_area,
            "retreat_phase": self.nav_context.get("retreat_phase", RetreatPhase.IDLE),
            "retreat_anchor": self.nav_context.get("retreat_anchor"),
            "retreat_drive_mode": self.nav_context.get("retreat_drive_mode"),
            "retreat_target_heading": self.nav_context.get("retreat_target_heading"),
            "retreat_resume_pending": self.nav_context.get("retreat_resume_pending", False),
            "geofence_path_retry_count": self.nav_context.get(
                "geofence_path_retry_count", 0
            ),
            "geofence_path_blocked_reason": self.nav_context.get(
                "geofence_path_blocked_reason"
            ),
            "geofence_plan_pending": bool(
                self.nav_context.get("geofence_post_calib_plan_state")
            ),
            "geofence_outside_count": self.geofence_outside_count,
            "geofence_confirm_frames": self.geofence_confirm_frames,
            "geofence_recovery_clearance_m": self.geofence_recovery_clearance_m,
            "geofence_recovery_target_clearance_m": self.geofence_recovery_target_clearance_m,
            "geofence_auto_recovery_attempts": self.nav_context.get(
                "geofence_auto_recovery_attempts", 0
            ),
            "geofence_auto_recovery_pending": self.nav_context.get(
                "geofence_auto_recovery_pending", False
            ),
            "heading_timed_out": self.heading_timed_out,
            "rtk_data_timed_out": self.rtk_data_timed_out,
            "position_status": self.last_gps_status,
            "orientation_status": self.last_orientation_status,
            "position_data_valid": self.position_data_valid,
            "rtk_solution_ready": self.rtk_solution_ready,
            "enable_imu_odom_fallback": self.enable_imu_odom_fallback,
            "restore_progress_on_abnormal_restart": (
                self.restore_progress_on_abnormal_restart
            ),
            "localization_mode": self._fallback_localization_mode,
            "position_quality_loss_elapsed_sec": (
                max(0.0, now - self._rtk_position_loss_since)
                if self._rtk_position_loss_since is not None else 0.0
            ),
            "imu_data_age_sec": age_or_none(self.last_wtrtk_time),
            "odometry_age_sec": age_or_none(self.last_odom_time),
            "io_data_age_sec": age_or_none(self.last_io_time),
            "fallback_distance_m": episode.get("fallback_distance_m", 0.0),
            "fallback_elapsed_sec": episode.get("fallback_elapsed_sec", 0.0),
            "fallback_remaining_distance_m": max(
                0.0,
                RTK_FALLBACK_MAX_DISTANCE_M - episode.get("fallback_distance_m", 0.0),
            ),
            "fallback_remaining_time_sec": max(
                0.0,
                RTK_FALLBACK_MAX_ACTIVE_SEC - episode.get("fallback_elapsed_sec", 0.0),
            ),
            "fallback_base_wheel_rpm": (
                episode.get("base_rpm", 0.0) * RTK_FALLBACK_SPEED_SCALE
            ),
            "fallback_heading_target_deg": episode.get("heading_target_deg"),
            "fallback_heading_current_deg": self.imu_yaw,
            "fallback_heading_error_deg": self._fallback_last_heading_error,
            "fallback_heading_correction_rpm": self._fallback_last_heading_correction_rpm,
            "fallback_recovery_residual_m": episode.get("recovery_residual_m"),
            "fallback_exit_reason": (
                self._fallback_lockout_reason or self._fallback_last_exit_reason
            ),
            "rtk_orientation_degraded": self.rtk_orientation_degraded,
            "last_dual_fixed_heading_deg": self._last_dual_fixed_heading_deg,
            "control_mode": self.current_control_mode,
            "heading_stable": self._last_heading_stable,
            "auto_heading_gate_pending": self._auto_heading_gate_pending,
            "auto_heading_gate_path_alignment_pending": self._auto_heading_gate_path_alignment_pending,
            "heading_stability_samples": len(self._heading_stability_history),
            "heading_short_range": self._heading_short_range,
            "heading_settle_range": self._heading_settle_range,
            "heading_short_ready": self._heading_short_ready,
            "heading_settle_ready": self._heading_settle_ready,
            "heading_quality_gap_elapsed": self._heading_quality_gap_elapsed,
            "auto_heading_gate_elapsed": (
                time.monotonic() - self._auto_heading_gate_start_time
                if self._auto_heading_gate_pending and self._auto_heading_gate_start_time is not None
                else 0.0
            ),
            "auto_heading_gate_fixed_elapsed": (
                time.monotonic() - self._auto_heading_gate_fixed_since
                if self._auto_heading_gate_pending and self._auto_heading_gate_fixed_since is not None
                else 0.0
            ),
            "brush_active": self.brush_active,
            "post_calib_recovery_phase": self.nav_context.get(
                "post_calib_recovery_phase", POST_CALIB_RECOVERY_PHASE_IDLE
            ),
            "post_calib_recovery_retry_count": self.nav_context.get(
                "post_calib_recovery_retry_count", 0
            ),
            "post_calib_recovery_terminal": self.nav_context.get(
                "post_calib_recovery_terminal", False
            ),
            "post_calib_recovery_attempt_id": self.nav_context.get(
                "post_calib_recovery_attempt_id", 0
            ),
            "post_calib_recovery_start_position": self.nav_context.get(
                "post_calib_recovery_start_position"
            ),
            "post_calib_recovery_last_position": self.nav_context.get(
                "post_calib_recovery_last_position"
            ),
            "ts": time.strftime("%H:%M:%S"),
        }
        msg = String()
        msg.data = json.dumps(ctx, ensure_ascii=False)
        self.nav_context_pub.publish(msg)
        self._last_nav_context_publish = time.monotonic()

    def publish_visual_path_context(self):
        """发布视觉节点选择栅格运行轴所需的当前路径上下文。"""
        msg = Vector3()
        path_direction = getattr(self, "stanley_path_direction", None)
        nav_state = self.nav_context.get("nav_state")
        valid_state = nav_state in (NavState.INITIAL_MOVE, NavState.WAYPOINT_MOVE)
        valid_heading = math.isfinite(float(getattr(self, "imu_yaw", float("nan"))))
        valid = (
            self.enable_visual_correction
            and self.current_control_mode == ControlMode.AUTO_CLEANING
            and self.rtk_solution_ready
            and valid_state
            and path_direction is not None
            and math.isfinite(float(path_direction))
            and valid_heading
        )
        if valid:
            msg.x = float(path_direction)
            msg.y = float(self.imu_yaw)
            msg.z = 1.0
        else:
            msg.z = 0.0
        self.visual_path_context_pub.publish(msg)

    def publish_visual_path_reference(self):
        """发布当前活动路径段的 RTK 横向参考，供视觉结果评估。"""
        msg = Vector3()
        nav_state = self.nav_context.get("nav_state")
        path_start = getattr(self, "stanley_path_start", None)
        target_waypoint = self.nav_context.get("target_waypoint")
        path_end = None
        if isinstance(target_waypoint, (list, tuple)) and len(target_waypoint) >= 2:
            path_end = (target_waypoint[0], target_waypoint[1])

        valid = (
            self.enable_visual_correction
            and self.current_control_mode == ControlMode.AUTO_CLEANING
            and self.rtk_solution_ready
            and nav_state in (NavState.INITIAL_MOVE, NavState.WAYPOINT_MOVE)
            and self.current_gps
            and path_start is not None
            and path_end is not None
        )
        if valid:
            try:
                lateral_error = self.calculate_lateral_error(
                    tuple(self.current_gps), tuple(path_start), tuple(path_end)
                )
                projection_ratio = self._get_projection_ratio(
                    tuple(self.current_gps), tuple(path_start), tuple(path_end)
                )
                valid = all(
                    math.isfinite(float(value))
                    for value in (lateral_error, projection_ratio)
                )
            except (TypeError, ValueError, IndexError, ZeroDivisionError):
                valid = False

        if valid:
            msg.x = float(lateral_error)
            msg.y = float(projection_ratio)
            msg.z = 1.0
        else:
            msg.z = 0.0
        self.visual_path_reference_pub.publish(msg)

    def visual_sample_callback(self, msg: Float32MultiArray):
        """缓存同一检测帧的视觉误差、有效性和置信度。"""
        try:
            values = tuple(float(value) for value in msg.data)
        except (AttributeError, TypeError, ValueError):
            values = ()
        if len(values) != 6 or not all(math.isfinite(value) for value in values):
            self.last_visual_sample_time = 0.0
            return

        (
            heading_error_deg,
            lateral_error_m,
            heading_valid,
            lateral_valid,
            heading_confidence,
            lateral_confidence,
        ) = values
        self.visual_sample_heading_error_deg = heading_error_deg
        self.visual_sample_lateral_error_m = lateral_error_m
        self.visual_sample_heading_valid = heading_valid >= 0.5
        self.visual_sample_lateral_valid = lateral_valid >= 0.5
        self.visual_sample_heading_confidence = heading_confidence
        self.visual_sample_lateral_confidence = lateral_confidence
        self.last_visual_sample_time = time.monotonic()

    def get_visual_steering_correction(self) -> float:
        """返回满足安全门控时的原始视觉纠偏量，单位为轮子输出轴 r/min。"""
        self._last_visual_heading_correction = 0.0
        self._last_visual_lateral_correction = 0.0
        if not self.enable_visual_correction:
            return 0.0
        if not self.rtk_solution_ready:
            return 0.0
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            return 0.0
        if self.nav_context.get("nav_state") not in (
            NavState.INITIAL_MOVE,
            NavState.WAYPOINT_MOVE,
        ):
            return 0.0
        if (
            self.boundary_correct_locked
            or self.nav_context.get("calibration_active")
            or self.nav_context.get("retreat_active")
            or self.nav_context.get("force_bearing_mode")
        ):
            return 0.0
        now = time.monotonic()
        sample_age = now - self.last_visual_sample_time
        if (
            self.last_visual_sample_time <= 0.0
            or sample_age < 0.0
            or sample_age > self.visual_timeout_sec
        ):
            return 0.0
        heading_fresh = (
            self.visual_sample_heading_valid
            and self.visual_sample_heading_confidence
            >= self.visual_confidence_threshold
        )
        lateral_fresh = (
            self.visual_sample_lateral_valid
            and self.visual_sample_lateral_confidence
            >= self.visual_confidence_threshold
        )
        if not heading_fresh and not lateral_fresh:
            return 0.0
        if not all(
            math.isfinite(value)
            for value in (
                self.visual_sample_heading_error_deg,
                self.visual_sample_lateral_error_m,
                self.visual_sample_heading_confidence,
                self.visual_sample_lateral_confidence,
                self.visual_heading_gain,
                self.visual_lateral_gain,
            )
        ):
            return 0.0
        correction = 0.0
        # 与相机 0 度安装方向下的室内控制器保持同一视觉误差约定：
        # 正视觉误差对应负轮速纠偏量。RTK 原生 Stanley 横向项在外层
        # 单独计算，不能在这里一起取反。
        if heading_fresh:
            self._last_visual_heading_correction = (
                -self.visual_heading_gain * self.visual_sample_heading_error_deg
            )
        if lateral_fresh:
            self._last_visual_lateral_correction = (
                -self.visual_lateral_gain * self.visual_sample_lateral_error_m
            )
        correction = (
            self._last_visual_heading_correction
            + self._last_visual_lateral_correction
        )
        max_correction = getattr(
            self,
            "visual_max_correction",
            0.0,
        )
        if not math.isfinite(max_correction) or max_correction < 0.0:
            return 0.0
        return max(-max_correction, min(max_correction, correction))

    def update_rtk_error_status(self, error_code: int, force: bool = False):
        if not force and error_code == self.rtk_error_code:
            return
        self.rtk_error_code = error_code
        msg = Int16()
        msg.data = int(error_code)
        self.rtk_error_pub.publish(msg)

    def set_rtk_error_bits(self, error_bits: int):
        self.rtk_error_code = self.rtk_error_code | int(error_bits)

    def clear_rtk_error_bits(self, error_bits: int):
        self.rtk_error_code = self.rtk_error_code & ~int(error_bits)

    def _capture_hold_resume_snapshot(self) -> None:
        """记录人工HOLD时的位置和航向，用于HOLD→AUTO快速恢复判定。"""
        self._hold_resume_snapshot = None
        if (
            self.current_gps is None
            or not math.isfinite(self.imu_yaw)
            or self.nav_context.get("pause_reason") is not None
            or self.nav_context.get("nav_state") not in (
                NavState.INITIAL_MOVE,
                NavState.WAYPOINT_MOVE,
                NavState.WAYPOINT_CALIB,
            )
        ):
            return
        self._hold_resume_snapshot = {
            "position": tuple(self.current_gps),
            "heading": float(self.imu_yaw),
            "time": time.monotonic(),
        }

    def _hold_resume_gate_bypass_allowed(self, now: float) -> bool:
        """HOLD前正在执行AUTO且车辆未明显移动/转动时，跳过完整航向门控。"""
        snapshot = self._hold_resume_snapshot
        self._hold_resume_snapshot = None
        if snapshot is None or self.last_state != "HOLD":
            return False
        if not (
            self.current_gps is not None
            and self._position_sample_trusted
            and self.rtk_solution_ready
            and self.last_orientation_status == 4
            and math.isfinite(self.imu_yaw)
        ):
            return False
        if (
            self.last_wtrtk_time is None
            or now - self.last_wtrtk_time > HOLD_RESUME_GATE_MAX_DATA_AGE_SEC
        ):
            return False
        age = now - float(snapshot["time"])
        if not (0.0 <= age <= HOLD_RESUME_GATE_MAX_AGE_SEC):
            return False
        latitude = math.radians(float(self.current_gps[1]))
        moved = math.hypot(
            (self.current_gps[0] - snapshot["position"][0])
            * 111320.0 * math.cos(latitude),
            (self.current_gps[1] - snapshot["position"][1]) * 110540.0,
        )
        if moved > HOLD_RESUME_GATE_MAX_POSITION_M:
            return False
        turned = abs(self.normalize_angle(
            float(self.imu_yaw) - float(snapshot["heading"])
        ))
        return turned <= HOLD_RESUME_GATE_MAX_HEADING_DEG

    def _prepare_auto_cleaning_heading_gate(
        self, source: str, force: bool = False, preserve_heading_history: bool = False
    ):
        """准备航向门控；短时Float间隔内保留已有收敛样本。"""
        if self._auto_heading_gate_prepared and not force:
            return

        # 门控等待期间对外明确发布自动恢复型 PAUSE，避免监控端继续看到
        # WAYPOINT_MOVE 而误以为车辆正在运行。人工介入暂停必须保持原有原因，
        # 不能被航向门控覆盖，否则底盘会错误地留在 AUTO_CLEANING。
        existing_reason = self.nav_context.get("pause_reason")
        current_state = self.nav_context.get("nav_state", NavState.IDLE)
        self._auto_heading_gate_initial_direction_required = (
            current_state == NavState.IDLE and not preserve_heading_history
        )
        if existing_reason == "auto_heading_gate_timeout":
            # 人工重新进入 AUTO 后确认已处理上一次航向超时故障。
            self.clear_rtk_error_bits(ERROR_HEADING_STABILITY_TIMEOUT)
        if existing_reason not in MANUAL_INTERVENTION_PAUSE_REASONS:
            if current_state != NavState.PAUSE:
                self.nav_context["pre_pause_state"] = current_state
            self.nav_context["nav_state"] = NavState.PAUSE
            self.nav_context["pause_reason"] = "auto_heading_gate"
            self.nav_context["brush_active"] = self.brush_active
            self.multi_waypoint_generator = None
            self.nav_running = False
            self.publish_nav_state(NavState.PAUSE)
            self.publish_stop_speed()

        if not preserve_heading_history:
            self._heading_stability_history.clear()
            self._last_heading_stable = False
            self._auto_heading_gate_start_time = None
            self._auto_heading_gate_seen_fixed = False
        else:
            self._auto_heading_gate_seen_fixed = bool(self._heading_stability_history)
        self._auto_heading_gate_quality_fixed = False
        self._auto_heading_gate_fixed_since = None
        self._auto_heading_gate_quality_lost_since = time.monotonic()
        self._auto_heading_gate_quality_gap_invalidated = False
        self._auto_heading_gate_path_alignment_pending = False
        self.last_heading_check_log_time = 0.0
        self._auto_heading_gate_prepared = True
        self._auto_heading_gate_pending = True
        stable_msg = Bool()
        stable_msg.data = False
        self.heading_stable_pub.publish(stable_msg)
        self.get_logger().info(
            (
                f"[AUTO航向门控] {source}触发AUTO_CLEANING，"
                + (
                    "保留短时Float前航向样本，"
                    if preserve_heading_history
                    else "已清空旧航向样本，"
                )
                + f"重新采集{HEADING_STABILITY_WINDOW:.0f}s短窗和"
                f"{HEADING_STABILITY_SETTLE_WINDOW:.0f}s收敛窗"
            )
        )

    def _disarm_auto_cleaning_heading_gate(self):
        self._heading_stability_history.clear()
        self._last_heading_stable = False
        self._auto_heading_gate_prepared = False
        self._auto_heading_gate_pending = False
        self._auto_heading_gate_start_time = None
        self._auto_heading_gate_quality_fixed = False
        self._auto_heading_gate_fixed_since = None
        self._auto_heading_gate_quality_lost_since = None
        self._auto_heading_gate_quality_gap_invalidated = False
        self._auto_heading_gate_seen_fixed = False
        self._auto_heading_gate_path_alignment_pending = False
        self._auto_heading_gate_initial_direction_required = False

    def _start_auto_heading_gate_path_alignment(self) -> bool:
        """在门控放行后先静止对齐当前路径，避免直接进入Stanley巡迹。"""
        if not self._auto_heading_gate_path_alignment_pending:
            return True

        if (self.nav_context.get("nav_state") != NavState.WAYPOINT_MOVE
                or self.nav_context.get("waypoint_recovery_pending")
                or self.nav_context.get("waypoint_recovery_active")):
            self._auto_heading_gate_path_alignment_pending = False
            return True

        target_waypoint = self.nav_context.get("target_waypoint")
        if target_waypoint is None:
            target_waypoint = self.get_target_waypoint(self.current_waypoint_idx)
            self.nav_context["target_waypoint"] = target_waypoint
        if target_waypoint is None or not self.current_gps:
            self.get_logger().warn("[AUTO航向门控] 等待当前路径目标，保持停车")
            return False

        path_direction = self._get_effective_path_heading(
            self._get_resume_path_direction(target_waypoint)
        )

        heading_err = self.normalize_angle(path_direction - self.imu_yaw)
        self.start_heading_recalibration(
            path_direction,
            heading_err,
            "AUTO航向门控放行后先对齐路径"
        )
        self.nav_context["nav_state"] = NavState.WAYPOINT_CALIB
        self._auto_heading_gate_path_alignment_pending = False
        self.publish_nav_state(NavState.WAYPOINT_CALIB)
        self.get_logger().info(
            f"[AUTO航向门控] 收敛后先原地对齐路径："
            f"目标={path_direction:.1f}°，当前={self.imu_yaw:.1f}°，"
            f"误差={heading_err:.1f}°"
        )
        return True

    def _reset_ultrasonic_suppression_runtime(self) -> None:
        """Clear the current bridge suppression session."""
        self.ultrasonic_suppression_active = False
        self.ultrasonic_suppression_area = ""

    def _exit_ultrasonic_suppression(self, reason: str) -> None:
        if self.ultrasonic_suppression_active:
            self.get_logger().warn(
                f"[RTKNav] 退出区域超声波屏蔽: reason={reason}, "
                f"area={self.ultrasonic_suppression_area or 'unknown'}"
            )
        self._reset_ultrasonic_suppression_runtime()

    @staticmethod
    def _suppression_area_matches(area: str, configured_areas) -> bool:
        area = (area or "").strip()
        if not area:
            return False
        configured = {str(name).strip() for name in (configured_areas or set())}
        return area in configured or (
            area.endswith("_mid") and area[:-4] in configured
        )

    @staticmethod
    def _suppression_area_identity(area: str) -> str:
        area = (area or "").strip()
        return area[:-4] if area.endswith("_mid") else area

    def _rtk_ready_for_ultrasonic_suppression(self) -> bool:
        last_wtrtk_time = getattr(self, "last_wtrtk_time", None)
        data_fresh = (
            last_wtrtk_time is not None
            and not self.rtk_data_timed_out
            and time.monotonic() - last_wtrtk_time <= RTK_DATA_TIMEOUT
        )
        return bool(
            self.rtk_solution_ready
            and self.position_data_valid
            and self.last_gps_status == 4
            and self.last_orientation_status == 4
            and data_fresh
        )

    def _is_ultrasonic_suppression_allowed(self) -> bool:
        """Return whether this area/state may ignore new ultrasonic triggers.

        Raw IO and ``sensors_status`` are always updated.  This gate only
        controls creation of debounced navigation boundary events.
        """
        nav_state = self.nav_context.get("nav_state")
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            self._exit_ultrasonic_suppression("control_mode")
            return False
        if not self._rtk_ready_for_ultrasonic_suppression():
            self._exit_ultrasonic_suppression("rtk_not_fixed")
            return False
        area = self.current_cleaning_area or self.get_cleaning_area_for_waypoint()
        area_identity = self._suppression_area_identity(area)

        if self.nav_context.get("retreat_active") or self.boundary_correct_locked:
            self._exit_ultrasonic_suppression("retreat_or_boundary_action")
            return False

        # INITIAL_MOVE（起点→首航点）同样属于该区域的航段，需一并屏蔽。
        if nav_state not in (
            NavState.INITIAL_MOVE,
            NavState.WAYPOINT_MOVE,
            NavState.WAYPOINT_CALIB,
        ):
            self._exit_ultrasonic_suppression(f"nav_state={nav_state}")
            return False
        if nav_state == NavState.INITIAL_MOVE:
            # 起点离首航点过远时不屏蔽，避免长距离接入段失去超声波保护。
            limit = getattr(self, "initial_move_suppression_distance_m", 10.0)
            idx = self.current_waypoint_idx
            if not 0 <= idx < len(self.waypoints):
                self._exit_ultrasonic_suppression("initial_move_no_waypoint")
                return False
            distance = self.calc_distance_to_waypoint(self.waypoints[idx])
            if not distance <= limit:
                self._exit_ultrasonic_suppression(
                    f"initial_move_distance={distance:.2f}m>{limit:.2f}m"
                )
                return False
        if not self._suppression_area_matches(area, self.ultrasonic_suppression_areas):
            self._exit_ultrasonic_suppression(f"area={area or 'unknown'}")
            return False

        if (self.ultrasonic_suppression_active
                and self.ultrasonic_suppression_area != area):
            active_identity = self._suppression_area_identity(
                self.ultrasonic_suppression_area
            )
            if active_identity == area_identity:
                # A planner-generated ``*_mid`` label is the same physical
                # bridge area; keep the current suppression session across it.
                self.ultrasonic_suppression_area = area
            else:
                self._exit_ultrasonic_suppression("area_changed")
        if not self.ultrasonic_suppression_active:
            self.ultrasonic_suppression_active = True
            self.ultrasonic_suppression_area = area
            self.get_logger().warn(
                f"[RTKNav] 进入区域超声波屏蔽: area={area}, nav_state={nav_state}, "
                f"calibration={nav_state == NavState.WAYPOINT_CALIB}"
            )
        return True

    def get_cleaning_area_for_waypoint(self, idx: int = None) -> str:
        idx = self.current_waypoint_idx if idx is None else idx
        if 0 <= idx < len(self.waypoint_areas):
            return self.waypoint_areas[idx]
        return ""

    def update_cleaning_area(self, force: bool = False):
        area = self.get_cleaning_area_for_waypoint()
        self.current_cleaning_area = area
        if force or area != self.last_published_cleaning_area:
            area_msg = String()
            area_msg.data = area
            self.cleaning_area_pub.publish(area_msg)
            self.last_published_cleaning_area = area

    def publish_current_route_id(self):
        route_id = os.path.splitext(os.path.basename(self.rtk_path_file))[0] if self.rtk_path_file else "default"
        route_msg = String()
        route_msg.data = route_id
        self.current_route_pub.publish(route_msg)
        self.get_logger().info(f"[RTKNav] 已发布当前路径ID: {route_id}")

    def state_callback(self, msg: String):
        """电机状态回调函数：监听控制状态变化"""
        if msg.data != "AUTO_CLEANING":
            self._disarm_auto_cleaning_heading_gate()
            self._exit_ultrasonic_suppression(f"motor_state={msg.data}")
            if msg.data != "HOLD":
                self._hold_resume_snapshot = None

        if msg.data == "HOLD" and self.last_state != "HOLD":
            self._capture_hold_resume_snapshot()
            self._boundary_stop_stamp_ns = None
            self._boundary_stop_monotonic = None
            was_nav_running = self.nav_running
            if getattr(self, "geofence_recovery_active", False):
                self.geofence_recovery_active = False
                self.geofence_recovery = None
                self._publish_geofence_recovery_active(False)
                self.nav_context["nav_state"] = NavState.PAUSE
                self.nav_context["pause_reason"] = "geofence_stop"
            if (
                not self.geofence_latched
                and (self._fallback_episode or self._fallback_candidate)
                and not self._fallback_lockout_reason
            ):
                self._pause_imu_odom_fallback(
                    "imu_odom_fallback_manual_takeover", time.monotonic(), lockout=True
                )
            self.current_control_mode = ControlMode.NORMAL
            if was_nav_running:
                self.get_logger().warn("[RTKNav] 电机状态为HOLD，强制停止导航")
            else:
                self.get_logger().debug("[RTKNav] 电机状态为HOLD，导航未运行")
            self.nav_running = False
            self.heading_abnormal_start_time = None
            self.heading_timed_out = False
            self.nav_context["calib_retry_count"] = 0
            if self.nav_context.get("pause_reason") == "force_bearing_limit_cycle":
                # 该故障由导航主动切入HOLD，底盘HOLD状态本身已完成停车确认。
                # 允许下一次AUTO进入恢复门控，避免必须重复发送HOLD才能发布CONFIRM。
                self.nav_context["manual_intervention_seen"] = True
                self.get_logger().info(
                    "[RTKNav] force_bearing_limit_cycle已由底盘HOLD确认，允许AUTO恢复"
                )
            elif (
                self.nav_context.get("pause_reason")
                == POST_CALIB_LATERAL_RECOVERY_FAILED_PAUSE_REASON
            ):
                # 回线失败不再由HOLD自动放行AUTO；终态只能人工确认后解除。
                self.get_logger().info(
                    "[校准后回线] 已由底盘HOLD确认，保持终态等待人工确认"
                    if self.nav_context.get("post_calib_recovery_terminal", False)
                    else "[校准后回线] 已由底盘HOLD确认，保持PAUSE等待人工确认"
                )
            if hasattr(self, 'nav_context'):
                self.nav_context["brush_active"] = self.brush_active
            self.publish_stop_speed()
        elif msg.data == "AUTO_CLEANING" and self.last_state != "AUTO_CLEANING":
            if self.nav_context.get("post_calib_recovery_terminal", False):
                self.get_logger().error(
                    "[校准后回线] 回线内部重试已耗尽，拒绝AUTO，保持HOLD等待人工确认"
                )
                self.publish_stop_speed()
                self.publish_nav_state(NavState.PAUSE)
                return
            self.current_control_mode = ControlMode.AUTO_CLEANING
            self._exit_ultrasonic_suppression("enter_auto_cleaning")
            if self._hold_resume_gate_bypass_allowed(time.monotonic()):
                self._disarm_auto_cleaning_heading_gate()
                if self.nav_context.get("nav_state") == NavState.WAYPOINT_MOVE:
                    self._auto_heading_gate_path_alignment_pending = True
                self.get_logger().info(
                    "[AUTO航向门控] HOLD恢复且车辆未移动/转动，"
                    "跳过完整航向稳定门控，先对齐当前路径"
                )
            else:
                self._prepare_auto_cleaning_heading_gate("/motor/state")
            if self.nav_context.get("geofence_path_blocked_terminal", False):
                self._clear_geofence_path_blocked_terminal()
            self._begin_geofence_recovery()
            if self.geofence_recovery_active:
                self.publish_stop_speed()
            elif self._is_manual_intervention_pause():
                if not self._resume_manual_intervention_pause():
                    self.get_logger().error(
                        f"[RTKNav] 收到AUTO_CLEANING但人工暂停恢复未完成，保持PAUSE"
                        f"（pause_reason={self.nav_context.get('pause_reason')}）"
                    )
                    self.publish_stop_speed()
                    self.publish_nav_state(NavState.PAUSE)
                else:
                    self._clear_imu_odom_fallback_session()
            else:
                self.get_logger().info("[RTKNav] 电机状态为AUTO_CLEANING，恢复导航")
                if self.waiting_for_next_unloading:
                    self.waiting_for_next_unloading = False
                    self.multi_waypoint_generator = None
                    self.nav_running = False
                    self.get_logger().info("[RTKNav] 清除waiting_for_next_unloading标志（state_callback）")
                if hasattr(self, 'nav_context'):
                    self.brush_active = (
                        self.nav_context.get("brush_active", False)
                        and not self._post_calib_brush_held_off()
                    )
                    if self.brush_active:
                        self.publish_brush_speed(self.brush_speed_rpm)
                    else:
                        self.publish_brush_speed(0.0)
        elif msg.data == "DISABLE" and self.last_state == "LOADING":
            self.get_logger().info("[RTKNav] LOADING完成→DISABLE，重置导航上下文")
            self.reset_nav_context()
            self.multi_waypoint_generator = None
            self.nav_running = False
            self.publish_stop_speed()
        self.last_state = msg.data
        self.publish_nav_context()

    def route_change_callback(self, msg: String):
        """路径切换回调：接收新路径文件并重新加载"""
        new_path_file = msg.data.strip()
        if not new_path_file:
            self.get_logger().warn("[RTKNav] 收到空路径文件，跳过")
            return
        
        if not os.path.exists(new_path_file):
            self.get_logger().error(f"[RTKNav] 路径文件不存在: {new_path_file}")
            return
        
        self.get_logger().info(f"[RTKNav] 收到路径切换指令: {new_path_file}")
        self.pending_next_path_file = None
        self.waiting_for_next_unloading = False
        self.cross_file_last_waypoint = None
        self.waypoints = []
        self.waypoint_areas = []
        self.current_cleaning_area = ""
        self.update_cleaning_area(force=True)
        self.is_first_file_load = False
        self.rtk_path_file = new_path_file
        self.current_waypoint_idx = 0  # 重置航点索引为0
        self.geofence_entry_pending = True
        self.get_logger().info(f"[RTKNav] 路径切换时重置航点索引为0")
        self.return_to_loading_added = False  # 重置出仓点追加标志
        self.brush_start_indices.clear()
        self.brush_stop_indices.clear()
        self.brush_active = False         # 重置滚刷状态
        self.nav_context["nav_state"] = NavState.IDLE  # 重置导航状态为IDLE
        self.nav_context["pre_pause_state"] = None  # 重置暂停状态
        self.nav_context["pause_reason"] = None
        self.nav_context["manual_intervention_seen"] = False
        self.nav_context["calib_generator"] = None
        self.nav_context["calib_retry_count"] = 0
        self.nav_context["calib_realign_count"] = 0
        self.nav_context["calib_prebias_waypoint"] = None
        self.nav_context["calib_slip_start"] = None
        self.nav_context["calib_slip_compensation_active"] = False
        self.nav_context["force_bearing_mode"] = False
        self.nav_context["force_bearing_target"] = None
        self.nav_context["force_bearing_recalib_count"] = 0
        self.nav_context["force_bearing_min_distance"] = float('inf')
        self.nav_context["distance_increase_count"] = 0
        self.nav_context["bearing_mode_locked"] = False
        self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
        # 路径切换时清零航向异常状态，避免旧航向计时污染新路径首段转向
        self.heading_abnormal_start_time = None
        self.heading_timed_out = False
        self.publish_nav_state(self.nav_context["nav_state"])
        self.load_waypoints_from_file(self.rtk_path_file)
        self._clear_progress_snapshot()
        self.publish_current_route_id()
        
        # 同步滚刷状态到nav_context（加载路径后会更新brush_active）
        if hasattr(self, 'nav_context'):
            self.nav_context["brush_active"] = self.brush_active
        
        if self.waypoints:
            self._write_active_marker()
            self.get_logger().info(f"[RTKNav] 路径切换成功，共 {len(self.waypoints)} 个航点")
        else:
            self.get_logger().error(f"[RTKNav] 路径切换失败，无法加载航点")

    def skip_to_area_callback(self, msg: String):
        """跳转到指定区域名的第一个航点，用于故障后快速返回。

        接收区域名（如 "back_9A-8B"、"E10"），在 waypoint_areas 中搜索匹配项，
        设置 current_waypoint_idx 跳转，重置导航上下文，待 AUTO_CLEANING 恢复后从该航点继续。

        匹配策略（按优先级）：
        1. 精确匹配：area == target
        2. 前缀匹配：area 以 target 开头（如 target="E4" 匹配 "E4-E4out1"，但不匹配 "bridge_E4out1-E4"）
        3. 包含匹配：target 与 area 互为子串（如 target="7b" 匹配 "bridge_7bA-7A"）
        """
        target_area = msg.data.strip()
        if not target_area:
            self.get_logger().warn("[RTKNav] skip_to_area: 收到空区域名，忽略")
            return

        # /rtk/skip_to_area 是独立话题，不能只依赖 MQTT 入口的状态校验。
        # 只有已确认底盘处于 HOLD 时才能改变航点和导航上下文。
        if self.last_state != "HOLD":
            self.get_logger().warn(
                f"[RTKNav] skip_to_area: 电机状态={self.last_state or '未知'}，"
                "仅允许在HOLD状态下跳转，已拒绝"
            )
            return

        if not self.waypoints or not self.waypoint_areas:
            self.get_logger().warn("[RTKNav] skip_to_area: 无可用的航点/区域数据，忽略")
            return

        match = self._resolve_skip_area_match(target_area, self.waypoint_areas)
        if match is not None:
            idx, matched, match_type = match
            if not self._apply_skip_to_area(idx, target_area, matched, match_type):
                self.get_logger().warn(
                    f"[RTKNav] skip_to_area: 区域'{matched}'接入被电子围栏拒绝"
                )
            return

        # 区域可能是路径规划器补出的中间段，位于当前路线文件之后。
        # 先查找文件中的区域标记，确认目标存在后再切换路线，避免盲目加载默认路线。
        route_match = self._find_skip_area_route(target_area)
        if route_match is not None:
            route_path, route_area = route_match
            previous_route = self.rtk_path_file
            if self.load_waypoints_from_file(route_path):
                self.publish_current_route_id()
                match = self._resolve_skip_area_match(target_area, self.waypoint_areas)
                if match is not None:
                    idx, matched, match_type = match
                    self.get_logger().info(
                        f"[RTKNav] skip_to_area: 目标区域位于后续路线，"
                        f"已切换 {os.path.basename(previous_route)} -> "
                        f"{os.path.basename(route_path)}，解析为'{route_area}'"
                    )
                    if self._apply_skip_to_area(
                        idx, target_area, matched, f"跨路线{match_type}"
                    ):
                        return
                    self.get_logger().warn(
                        f"[RTKNav] skip_to_area: 区域'{matched}'接入被电子围栏拒绝"
                    )
            self.get_logger().error(
                f"[RTKNav] skip_to_area: 目标路线加载失败，保持当前路线: {route_path}"
            )

        unique_areas = list(dict.fromkeys(self.waypoint_areas))

        # 未匹配
        self.get_logger().error(
            f"[RTKNav] skip_to_area: 未找到匹配'{target_area}'的区域，"
            f"可用区域: {unique_areas}"
        )

    @staticmethod
    def _resolve_skip_area_match(target_area: str, areas):
        """Resolve an area label using exact, prefix, then containment matching."""
        entries = [(i, str(area).strip()) for i, area in enumerate(areas or [])]
        target_area = str(target_area).strip()
        for index, area in entries:
            if area == target_area:
                return index, area, "精确"
        prefix = [(index, area) for index, area in entries if area.startswith(target_area)]
        if prefix:
            return prefix[0][0], prefix[0][1], "前缀"
        contains = [
            (index, area) for index, area in entries
            if target_area in area or area in target_area
        ]
        if contains:
            return contains[0][0], contains[0][1], "包含"
        return None

    def _find_skip_area_route(self, target_area: str):
        """Find a later route file containing a generated or explicit area label."""
        if not self.path_dir or not os.path.isdir(self.path_dir):
            return None
        pattern = re.compile(r"^\d{3}[-_].*\.txt$")
        current = os.path.abspath(self.rtk_path_file) if self.rtk_path_file else ""
        candidates = sorted(
            os.path.join(self.path_dir, name)
            for name in os.listdir(self.path_dir)
            if pattern.match(name)
        )
        for route_path in candidates:
            if os.path.abspath(route_path) == current:
                continue
            areas = []
            current_area = ""
            try:
                with open(route_path, "r", encoding="utf-8") as route_file:
                    for raw_line in route_file.readlines()[1:]:
                        line = raw_line.strip()
                        if line.startswith("#"):
                            current_area = line[1:].strip()
                            continue
                        if line and not line.startswith("@") and len(line.split(",")) >= 4:
                            areas.append(current_area)
                match = self._resolve_skip_area_match(target_area, areas)
                if match is not None:
                    return route_path, match[1]
            except (OSError, UnicodeError, ValueError) as exc:
                self.get_logger().warn(
                    f"[RTKNav] skip_to_area: 扫描路线失败 {route_path}: {exc}"
                )
        return None

    def _apply_skip_to_area(self, index: int, target: str, matched_area: str, match_type: str):
        """执行航点跳转：重置导航上下文，设置目标航点索引。

        Args:
            index: 目标航点索引
            target: 用户查询的区域名
            matched_area: 实际匹配到的区域名
            match_type: 匹配类型（精确/前缀/包含），仅用于日志
        """
        current_rejoin_origin = None
        if (
            self.current_gps
            and len(self.current_gps) >= 2
            and all(math.isfinite(float(value)) for value in self.current_gps[:2])
            and any(abs(float(value)) > 1e-9 for value in self.current_gps[:2])
        ):
            current_rejoin_origin = (
                float(self.current_gps[0]),
                float(self.current_gps[1]),
            )
        if (
            self.enable_geofence
            and self.geofence_payload is not None
            and current_rejoin_origin is not None
        ):
            start_point = self.latlon_to_utm(
                current_rejoin_origin[1], current_rejoin_origin[0]
            )
            target_waypoint = self.waypoints[index]
            target_point = self.latlon_to_utm(
                target_waypoint[1], target_waypoint[0]
            )
            rejoin_payload = self._build_initial_approach_payload(
                self.geofence_payload,
                self.geofence_entry_payload
                if self.geofence_entry_pending else None,
            )
            segment_allowed = segment_allowed_by_payload(
                start_point, target_point, rejoin_payload
            )
            if not segment_allowed:
                self.get_logger().error(
                    "[电子围栏] 区域跳转接入拒绝 "
                    "(skip_rejoin_outside_allowed_region): "
                    f"当前位置到区域'{matched_area}'首航点的整段路径不在允许区域内"
                )
                return False

        self.current_waypoint_idx = index
        self.multi_waypoint_generator = None
        self.nav_running = False
        self.stanley_path_start = None
        # 跳转区域可能使机器人远离目标航点前一段，禁止沿用旧路径方向。
        self.stanley_path_direction = None
        self._auto_heading_gate_path_alignment_pending = False

        # 以跳转时的当前位置作为临时接入段起点，避免直接套用目标航点前一段。
        if current_rejoin_origin is not None:
            self.last_waypoint_cache = (
                current_rejoin_origin[0],
                current_rejoin_origin[1],
                float(self.imu_yaw),
            )
            self.get_logger().info(
                f"[RTKNav] 区域跳转使用当前位置接入路径："
                f"({current_rejoin_origin[0]:.8f},{current_rejoin_origin[1]:.8f})"
                f" → 目标航点{index}"
            )
        # 无有效当前位置时保留原有前置航点兜底。
        elif index > 0 and index < len(self.waypoints):
            self.last_waypoint_cache = self.waypoints[index - 1]
        elif index < len(self.waypoints):
            self.last_waypoint_cache = self.waypoints[index]
        else:
            self.last_waypoint_cache = None

        # 根据航点索引重新计算滚刷状态。跳转后 AUTO_CLEANING 会从
        # nav_context 恢复滚刷状态，因此必须同步本次计算结果，避免被旧值覆盖。
        self.check_and_control_brush()
        self.nav_context["brush_active"] = self.brush_active

        # 清除校准、力对准、边界矫正等上下文
        self.heading_abnormal_start_time = None
        self.heading_timed_out = False
        self.nav_context["nav_state"] = NavState.WAYPOINT_MOVE
        self.nav_context["target_waypoint"] = self.waypoints[index]
        self.nav_context["skip_rejoin_pending"] = current_rejoin_origin is not None
        self.nav_context["skip_rejoin_origin"] = current_rejoin_origin
        self.nav_context["skip_rejoin_waypoint_idx"] = (
            index if current_rejoin_origin is not None else None
        )
        self.nav_context["pre_pause_state"] = None
        self.nav_context["pause_reason"] = None
        self.nav_context["manual_intervention_seen"] = False
        # 区域跳转等同人工重新指定目标：清除校准后回线终态，否则 AUTO 入口
        # 会被 post_calib_recovery_terminal 直接拒绝、跳转后无法启动；同时
        # 清掉桥架倒车方向缓存，避免沿用跳转前的 BACKWARD 选向。
        self.nav_context["post_calib_recovery_terminal"] = False
        self.nav_context["post_calib_recovery_phase"] = (
            POST_CALIB_RECOVERY_PHASE_IDLE
        )
        self.nav_context["post_calib_recovery_retry_count"] = 0
        self.nav_context["post_calib_recovery_retry_due"] = 0.0
        self.nav_context["post_calib_recovery_wait_logged"] = False
        self.nav_context["post_calib_brush_resume_pending"] = False
        self.nav_context["post_calib_brush_resume_position"] = None
        self.nav_context["post_calib_brush_hold_off"] = False
        self.nav_context["bridge_entry_direction"] = None
        self.nav_context["calib_generator"] = None
        self.nav_context["calib_retry_count"] = 0
        self.nav_context["calib_realign_count"] = 0
        self.nav_context["calib_prebias_waypoint"] = None
        self.nav_context["calib_slip_start"] = None
        self.nav_context["calib_slip_compensation_active"] = False
        self.nav_context["calibration_active"] = False
        self.nav_context["force_bearing_mode"] = False
        self.nav_context["force_bearing_target"] = None
        self.nav_context["force_bearing_recalib_count"] = 0
        self.nav_context["force_bearing_min_distance"] = float('inf')
        self.nav_context["distance_increase_count"] = 0
        self.nav_context["bearing_mode_locked"] = False
        self.nav_context["angle_abnormal_count"] = 0
        self.nav_context["is_angle_recalib"] = False
        self.nav_context["waypoint_recalib_count"] = 0
        self.nav_context["waypoint_recovery_pending"] = False
        self.nav_context["waypoint_projection_pending"] = False
        self.nav_context["recovery_leg"] = None
        self.nav_context["waypoint_low_clearance_active"] = False
        self.nav_context["waypoint_recovery_active"] = False
        self.nav_context["waypoint_recovery_aligned"] = False
        self.nav_context["waypoint_recovery_direction"] = None
        self.nav_context["waypoint_recovery_intermediate"] = None
        self.nav_context["waypoint_recovery_overshoot"] = False
        self.nav_context["retreat_enabled"] = False
        self._clear_retreat_context()
        self._reset_boundary_correction()
        self._reset_boundary_cycle_tracking()
        self.clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)
        self._persist_progress()

        self.publish_nav_state(NavState.WAYPOINT_MOVE)
        self.publish_current_route_id()
        # 立即发布当前区域名，让 MQTT state 中的 "areas" 字段即时更新
        self.update_cleaning_area(force=True)

        self.get_logger().info(
            f"[RTKNav] skip_to_area ({match_type}匹配): 查询'{target}' → 区域'{matched_area}'，"
            f"航点索引{index}/{len(self.waypoints)}，"
            f"坐标({self.waypoints[index][0]:.8f},{self.waypoints[index][1]:.8f})，"
            f"滚刷={'开' if self.brush_active else '关'}，"
            f"已重置导航上下文，等待AUTO_CLEANING恢复"
        )

    def mode_callback(self, msg: String):
        """接收电机节点的控制模式, 更新自身状态"""
        previous_mode = getattr(self, '_last_mode_msg', None)
        self._last_mode_msg = msg.data
        self.current_control_mode = msg.data
        if (
            previous_mode == ControlMode.AUTO_CLEANING
            and self.current_control_mode != ControlMode.AUTO_CLEANING
            and (self._fallback_episode or self._fallback_candidate)
            and not self._fallback_lockout_reason
        ):
            self._pause_imu_odom_fallback(
                "imu_odom_fallback_manual_takeover", time.monotonic(), lockout=True
            )
        # 切换到RTK模式时, 重置IMU校准
        # if self.current_control_mode == ControlMode.AUTO_CLEANING and previous_mode != ControlMode.AUTO_CLEANING:
        #     # self.reset_imu_calibration()
        #     # 新增：强制重置导航生成器和运行状态
        #     self.multi_waypoint_generator = None
        #     self.nav_running = False
        if self.current_control_mode == ControlMode.AUTO_CLEANING and previous_mode != ControlMode.AUTO_CLEANING:
            self._exit_ultrasonic_suppression("enter_auto_cleaning")
            self._prepare_auto_cleaning_heading_gate("/control/mode")
            if self.nav_context.get("geofence_path_blocked_terminal", False):
                self._clear_geofence_path_blocked_terminal()
            self._begin_geofence_recovery()
            if self.waiting_for_next_unloading:
                self.waiting_for_next_unloading = False
                self.get_logger().info("[RTKNav] 检测到下一次UNLOADING后的AUTO_CLEANING，允许启动预加载路径")
            self.multi_waypoint_generator = None
            self.nav_running = False
            # 进入RTK模式时清零航向异常状态，避免旧计时污染新导航任务
            self.heading_abnormal_start_time = None
            self.heading_timed_out = False
            self.nav_context["calib_retry_count"] = 0  # 清零校准卡滞重试计数
            self.nav_context["calib_realign_count"] = 0  # 重新进入AUTO后恢复自动回对准预算
            self.nav_context["calib_prebias_waypoint"] = None
            self.nav_context["calib_slip_start"] = None
            self.nav_context["calib_slip_compensation_active"] = False
            # 核心修改：若之前是初始移动中断，强制保留/重置为INITIAL_MOVE
            if (not self.geofence_recovery_active and self.nav_context["nav_state"] not in [NavState.IDLE, NavState.WAYPOINT_MOVE, NavState.WAYPOINT_CALIB, NavState.COMPLETED, NavState.PAUSE]):
                self.nav_context["nav_state"] = NavState.INITIAL_MOVE
            if self._is_manual_intervention_pause():
                if not self._resume_manual_intervention_pause():
                    self.get_logger().error(
                        f"切换到RTK模式但人工暂停恢复未完成："
                        f"{self.nav_context.get('pause_reason')}，保持PAUSE"
                    )
                else:
                    self._clear_imu_odom_fallback_session()
            else:
                self.get_logger().info(f"切换到RTK模式，导航状态：{self.nav_context['nav_state']}")

        # 切换非RTK模式时, 保存导航状态, 停止导航
        if self.current_control_mode != ControlMode.AUTO_CLEANING:
            if getattr(self, "geofence_recovery_active", False):
                self.geofence_recovery_active = False
                self.geofence_recovery = None
                self._publish_geofence_recovery_active(False)
                self.nav_context["nav_state"] = NavState.PAUSE
                self.nav_context["pause_reason"] = "geofence_stop"
            self._disarm_auto_cleaning_heading_gate()
            self._exit_ultrasonic_suppression(
                f"control_mode={self.current_control_mode}"
            )
            if self.multi_waypoint_generator:
                self.multi_waypoint_generator = None
            self.nav_running = False
            self.heading_abnormal_start_time = None
            self.heading_timed_out = False
            self.nav_context["calib_retry_count"] = 0  # 清零校准卡滞重试计数
            self.publish_stop_speed()
            # 新增：无航点时强制重置导航上下文，避免恢复时保留异常状态
            if not self.waypoints and previous_mode != self.current_control_mode:
                self.reset_nav_context()
                self.get_logger().info("[ROSNode] 非RTK模式：无航点数据，重置导航上下文为IDLE")
            # 不重置导航上下文, 保存状态以便后续恢复

    def rtk_timer_callback(self):
        """10Hz定时器回调, 驱动多点导航逻辑"""
        # 周期性发布 nav_context（每2s），便于 ros2 topic echo 调试
        context_interval = 0.1 if self._fallback_diagnostics_active() else 2.0
        if time.monotonic() - self._last_nav_context_publish >= context_interval:
            self.publish_nav_context()
        touch_marker = getattr(self, "_touch_active_marker", None)
        if touch_marker is not None and time.monotonic() - getattr(
            self, "_last_active_marker_refresh", 0.0
        ) >= ACTIVE_MARKER_REFRESH_SEC:
            touch_marker()

        if (self.current_control_mode == ControlMode.AUTO_CLEANING
                and self._hold_for_rtk_motion()):
            return
        self.update_cleaning_area()
        self._process_boundary_io_sample(time.monotonic())
        self._service_geofence_auto_recovery_progress()
        if self.ultrasonic_suppression_active:
            # 即使暂时没有新的 IO 帧，也由10Hz定时器检查状态/RTK/区域变化。
            self._is_ultrasonic_suppression_allowed()
        if self.geofence_latched and self.current_control_mode != ControlMode.AUTO_CLEANING:
            self._update_geofence_recovery_ready()
            if getattr(self, "last_state", None) == "HOLD":
                self._schedule_geofence_auto_recovery(
                    self.nav_context.get("pause_reason") or "geofence_stop"
                )
            if self._service_geofence_auto_recovery(time.monotonic()):
                return
        # self.is_boundary_triggered = self.get_parameter('is_boundary_triggered').value
        # 仅在RTK导航模式下执行导航逻辑
        if self.current_control_mode == ControlMode.AUTO_CLEANING:
            if getattr(self, "geofence_recovery_active", False):
                self._service_geofence_recovery(time.monotonic())
                return
            if self._position_guard.blocked:
                self._arrival_confirmation.reset()
                self.publish_stop_speed()
                return
            if self.enforce_geofence():
                return
            if self._service_geofence_path_retry(time.monotonic()):
                return
            # 仅在RTK导航模式下上报导航错误码
            self.update_rtk_error_status(self.rtk_error_code, force=True)
            now = time.monotonic()
            io_resume_until = float(
                self.nav_context.get("io_resume_publish_until", 0.0) or 0.0
            )
            if io_resume_until > now:
                self.publish_nav_state(self.nav_context.get("nav_state", NavState.WAYPOINT_MOVE))
            elif io_resume_until:
                self.nav_context["io_resume_publish_until"] = 0.0
            if self._resume_from_boundary_io_timeout(now):
                return
            if self._resume_from_rtk_timeout(now):
                return
            if (
                self.nav_context.get("nav_state") == NavState.PAUSE
                and self.nav_context.get("pause_reason") == "auto_heading_gate_timeout"
            ):
                # 超时是人工介入类故障：保持零速，等待切出并重新进入 AUTO。
                self.multi_waypoint_generator = None
                self.nav_running = False
                self.publish_stop_speed()
                return
            if self._service_post_calib_feedback_wait(now):
                return
            if self._service_post_calib_internal_retry(now):
                return
            self._service_post_calib_brush_resume()
            if self._is_manual_intervention_pause():
                self.multi_waypoint_generator = None
                self.nav_running = False
                self.publish_stop_speed()
                self.publish_nav_state(NavState.PAUSE)
                return
            if self.waiting_for_next_unloading:
                self.publish_stop_speed()
                self.publish_nav_state(NavState.IDLE)
                return

            now = time.monotonic()
            if self._process_imu_odom_fallback(now):
                return
            if self.enable_io_timeout_protection and self._io_timeout_pending:
                # 断流在本拍前已恢复时 last_io_time 已刷新，仍需按断流处理。
                self._io_timeout_pending = False
                self._pause_for_boundary_io_timeout()
                return
            if self._boundary_io_timed_out(now):
                self._pause_for_boundary_io_timeout()
                return
            if self._boundary_motion_inhibited(now):
                self.publish_stop_speed()
                return

            if self.handle_rtk_data_timeout():
                return

            # 自动导航仅在GGA定位固定、WTRTK定向固定且数据有效时启动/继续。
            if not self.rtk_solution_ready:
                self.set_rtk_error_bits(ERROR_RTK_NOT_FIXED)
                quality_loss_debouncing = (
                    self.nav_context.get("nav_state") not in (
                        NavState.IDLE, NavState.PAUSE, NavState.COMPLETED
                    )
                    and not self._auto_heading_gate_pending
                    and not has_rtk_quality_loss_exceeded(
                        time.monotonic(), self._rtk_quality_loss_since
                    )
                )
                if not quality_loss_debouncing:
                    self.multi_waypoint_generator = None
                    self.nav_running = False
                    self.publish_stop_speed()
                    return
                if self.rtk_orientation_degraded:
                    # 定向Float但航向稳定时，持续低速运行，不启动反复航向门控。
                    self.get_logger().debug(
                        "[RTK定向降级] 航向稳定，继续当前WAYPOINT_MOVE"
                    )
                else:
                    # 短时Float在航向稳定确认前只保持零速，避免8秒去抖窗口内
                    # 使用漂移航向继续运动。质量恢复后沿原航段继续，不切换暂停状态。
                    self.get_logger().debug(
                        "[RTK质量去抖] 定向Float尚未稳定，保持零速等待恢复"
                    )
                    self.publish_stop_speed()
                    return

            # 新增：启动/恢复导航前，强制校验航点有效性
            if not self.waypoints:
                now = time.monotonic()
                last_log = getattr(self, "_last_no_waypoint_log_time", 0.0)
                if now - last_log >= 5.0:
                    self._last_no_waypoint_log_time = now
                    self.get_logger().error(
                        "[ROSNode] RTK模式启动失败：无有效航点数据，请先加载航点"
                    )
                self.nav_running = False
                self.multi_waypoint_generator = None
                if self.nav_context.get("nav_state") != NavState.IDLE:
                    self.reset_nav_context()  # 重置导航状态为IDLE
                    self.publish_nav_state(NavState.IDLE)
                return

            # 首次进入 AUTO_CLEANING 必须采集新的稳定窗口；运行中短时 Float
            # （不超过质量桥接窗口）可桥接旧窗口，超时则自动重新采集。
            # 门控覆盖首次启动及WAYPOINT_MOVE/WAYPOINT_CALIB等恢复路径。
            if self._auto_heading_gate_pending:
                now = time.monotonic()
                if (
                    self._auto_heading_gate_fixed_since is not None
                    and now - self._auto_heading_gate_fixed_since
                    < HEADING_FIXED_CONFIRM_WINDOW
                ):
                    # 短时Float恢复时，先确认连续双Fixed，避免质量抖动放行。
                    self.publish_stop_speed()
                    return
                if not self._last_heading_stable:
                    now = time.monotonic()
                    gate_start = self._auto_heading_gate_start_time or now
                    gate_elapsed = now - gate_start
                    if gate_elapsed >= AUTO_HEADING_GATE_TIMEOUT:
                        current_state = self.nav_context.get("nav_state", NavState.IDLE)
                        existing_reason = self.nav_context.get("pause_reason")
                        if (current_state == NavState.PAUSE
                                and existing_reason not in (
                                    None,
                                    "auto_heading_gate",
                                    "auto_heading_gate_timeout",
                                )):
                            # 不覆盖跌落、RTK或人工介入等更早发生的暂停原因。
                            self.publish_stop_speed()
                            self.publish_nav_state(NavState.PAUSE)
                            return

                        if self.nav_context.get("pause_reason") != "auto_heading_gate_timeout":
                            if current_state != NavState.PAUSE:
                                self.nav_context["pre_pause_state"] = current_state
                            self.nav_context["nav_state"] = NavState.PAUSE
                            self.nav_context["pause_reason"] = "auto_heading_gate_timeout"
                            self.nav_context["brush_active"] = self.brush_active
                            self.multi_waypoint_generator = None
                            self.nav_running = False
                            self.set_rtk_error_bits(ERROR_HEADING_STABILITY_TIMEOUT)
                            self.update_rtk_error_status(self.rtk_error_code, force=True)
                            self.get_logger().error(
                                f"[AUTO航向门控] 航向持续{gate_elapsed:.0f}s不稳定，"
                                "已停车，错误码=64，进入HOLD等待人工重新进入AUTO"
                            )
                            self.publish_nav_state(NavState.PAUSE)
                        self.publish_stop_speed()
                        return

                    if now - self.last_heading_check_log_time >= 10.0:
                        quality_gap = self._heading_quality_gap_elapsed
                        self.get_logger().warn(
                            f"[AUTO航向门控] 等待航向稳定：IMU={self.imu_yaw:.1f}°，"
                            f"要求{HEADING_STABILITY_WINDOW:.0f}s波动≤{HEADING_STABILITY_RANGE}°且"
                            f"{HEADING_STABILITY_SETTLE_WINDOW:.0f}s收敛≤"
                            f"{HEADING_STABILITY_SETTLE_RANGE}°，"
                            f"已等待{gate_elapsed:.0f}/{AUTO_HEADING_GATE_TIMEOUT:.0f}s，"
                            f"样本={len(self._heading_stability_history)}，"
                            f"短窗={'就绪' if self._heading_short_ready else '未就绪'}"
                            f"({self._heading_short_range:.2f}°)，"
                            f"收敛窗={'就绪' if self._heading_settle_ready else '未就绪'}"
                            f"({self._heading_settle_range:.2f}°)，"
                            f"质量=pos{self.last_gps_status}/ori{self.last_orientation_status}/"
                            f"GGA={'有效' if self.position_data_valid else '无效'}，"
                            f"失锁={quality_gap:.1f}s，保持停车"
                        )
                        self.last_heading_check_log_time = now
                    self.publish_stop_speed()
                    return

                self._auto_heading_gate_pending = False
                self._auto_heading_gate_start_time = None
                if (self.nav_context.get("nav_state") == NavState.PAUSE
                        and self.nav_context.get("pause_reason") in (
                            "auto_heading_gate",
                            "auto_heading_gate_timeout",
                        )):
                    resume_state = self.nav_context.get("pre_pause_state") or NavState.IDLE
                    self.nav_context["nav_state"] = resume_state
                    self.nav_context["pause_reason"] = None
                    self.get_logger().info(
                        f"[AUTO航向门控] 航向恢复稳定：IMU={self.imu_yaw:.1f}°，"
                        f"自动恢复到{resume_state}"
                    )
                else:
                    self.get_logger().info(
                        f"[AUTO航向门控] 航向稳定检查通过：IMU={self.imu_yaw:.1f}°，允许启动/恢复导航"
                    )

                if self.nav_context.get("nav_state") == NavState.WAYPOINT_MOVE:
                    self._auto_heading_gate_path_alignment_pending = True

            if self._auto_heading_gate_path_alignment_pending:
                if not self._start_auto_heading_gate_path_alignment():
                    self.publish_stop_speed()
                    return

            # 初始化多点导航生成器（首次进入/导航完成后重新初始化, 解决重复进入初始点）
            if not self.multi_waypoint_generator and not self.nav_running:
                # 判断是否需要恢复导航
                resume = (self.nav_context["nav_state"] != NavState.IDLE)
                self.multi_waypoint_generator = self.multi_waypoint_nav_generator(resume=resume)
                self.nav_running = True
                self.publish_nav_state(self.nav_context["nav_state"])
                if resume:
                    self.get_logger().info(
                        f"[ROSNode] RTK多点导航已恢复到{self.nav_context['nav_state']}"
                    )
                else:
                    self.get_logger().info("[ROSNode] 启动RTK多点导航")

            # 获取多点导航速度并发布
            try:
                if self.multi_waypoint_generator and self.nav_running:
                    left_speed, right_speed = next(self.multi_waypoint_generator)
                    # 构造速度消息并发布
                    left_speed = max(
                        min(float(left_speed), RTK_OUTPUT_SPEED_LIMIT),
                        -RTK_OUTPUT_SPEED_LIMIT,
                    )
                    right_speed = max(
                        min(float(right_speed), RTK_OUTPUT_SPEED_LIMIT),
                        -RTK_OUTPUT_SPEED_LIMIT,
                    )
                    if self.rtk_orientation_degraded:
                        left_speed *= ORIENTATION_FLOAT_SPEED_SCALE
                        right_speed *= ORIENTATION_FLOAT_SPEED_SCALE
                    self._publish_motor_speed(left_speed, right_speed)
                    velocity_msg = Float32()
                    velocity_msg.data = float(getattr(self, 'real_velocity', 0.0))
                    self.velocity_pub.publish(velocity_msg)
            except StopIteration:
                # 人工介入锁定导致的退出，不触发finish_navigation_task
                if self._is_manual_intervention_pause():
                    self.get_logger().info(
                        f"[ROSNode] {self.nav_context.get('pause_reason')}导致导航锁定暂停，"
                        "保持PAUSE等待人工切出并重新进入AUTO_CLEANING"
                    )
                    self.multi_waypoint_generator = None
                    self.nav_running = False
                elif self.nav_context.get("nav_state") in (
                    NavState.INITIAL_MOVE,
                    NavState.WAYPOINT_MOVE,
                    NavState.WAYPOINT_CALIB,
                ):
                    # 生成器在恢复/校准切换时主动返回，下一拍按当前航点重建；
                    # 不能当作全部航点完成，否则会 COMPLETED 并清空航点。
                    self.get_logger().info(
                        f"[ROSNode] 导航生成器在"
                        f"{self.nav_context.get('nav_state')}阶段返回，保持航点等待重建"
                    )
                    self.multi_waypoint_generator = None
                    self.nav_running = False
                    self.publish_stop_speed()
                else:
                    self.get_logger().info("[ROSNode] 多点导航生成器执行完毕")
                    self.finish_navigation_task()
            except Exception as e:
                self.get_logger().error(f"[ROSNode] RTK多点导航错误：{str(e)}")
                self.nav_context["nav_state"] = NavState.IDLE
                # 发布停止指令
                self.publish_stop_speed()
                self.brush_active = False  # 异常退出，关闭滚刷
                # 重置导航状态
                self.multi_waypoint_generator = None
                self.nav_running = False
                self.publish_nav_state(NavState.IDLE)
        else:
            # 非RTK模式：重置生成器
            if self._is_manual_intervention_pause():
                self.update_rtk_error_status(self.rtk_error_code, force=True)
            else:
                self.update_rtk_error_status(0)
            if self.multi_waypoint_generator:
                self.multi_waypoint_generator = None
                self.nav_running = False
                self.publish_stop_speed()
            pass

# -------------------------- 主函数入口 --------------------------
def main(args=None):
    rclpy.init(args=args)
    rtk_node = RTKNavControlNode()
    clean_shutdown = False
    # IO 订阅使用独立回调组；多线程执行器保证其不被航向校准等长回调饿死，
    # 其余回调仍在节点默认互斥组内串行执行。
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(rtk_node)

    try:
        executor.spin()
        clean_shutdown = True
    except KeyboardInterrupt:
        clean_shutdown = True
        rtk_node.get_logger().info("RTK控制节点收到中断信号, 即将退出")
    except ExternalShutdownException:
        clean_shutdown = True
        rtk_node.get_logger().info("RTK控制节点收到关闭请求, 即将退出")
    except Exception as e:
        rtk_node.get_logger().fatal(f"RTK控制节点异常：{str(e)}")
    finally:
        # 只有干净退出才删除活动标记；异常退出保留标记供下次启动恢复。
        if clean_shutdown:
            rtk_node.remove_active_marker()
        # 发布停止速度
        rtk_node.current_control_mode = ControlMode.NORMAL
        rtk_node.publish_stop_speed()
        rtk_node._shutdown_geofence_planner()
        executor.shutdown()
        rtk_node.destroy_node()
        rclpy.shutdown()
        print("RTK控制节点退出完成")

if __name__ == "__main__":
    main()
