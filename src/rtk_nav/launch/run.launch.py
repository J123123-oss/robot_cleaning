from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import (
    LaunchConfiguration,
    TextSubstitution,
)
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    """构建并返回 RTK 导航系统的完整 ROS 2 launch 描述。"""
    # 全局路径配置
    rtk_path_file = '/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/cleaning_path/001-3Bay-E-E.txt'
    # 固定进仓RTK航点：[经度, 纬度, 航向角]。现场标定后填写，避免使用出仓漂移后的实时点。
    loading_gps = [111.47168251297174,35.68282245312608,-86.0]
    declare_loading_approach_distance_arg = DeclareLaunchArgument(
        "loading_approach_distance_m",
        default_value=TextSubstitution(text="2.0"),
        description="RTK清扫结束后追加的进仓前置点距离，单位米",
    )

    # 两个节点共用此启动开关，避免入口门控与导航运行检查配置不一致。
    declare_enable_geofence_arg = DeclareLaunchArgument(
        "enable_geofence",
        default_value=TextSubstitution(text="true"),
        description="Enable electronic fence file checks and outside-region stops",
    )
    declare_enable_geofence_candidate_path_planning_arg = DeclareLaunchArgument(
        "enable_geofence_candidate_path_planning",
        default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description=(
            "Enable limited candidate compensation combinations for "
            "post-calibration lateral recovery. When disabled, only the "
            "full lookahead is checked."
        ),
    )
    declare_enable_wtrtk_auto_restart_arg = DeclareLaunchArgument(
        "enable_wtrtk_auto_restart", default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description="Enable automatic WTRTK reset after sustained severe attitude drift",
    )
    declare_wtrtk_auto_restart_drift_timeout_arg = DeclareLaunchArgument(
        "wtrtk_auto_restart_drift_timeout_sec",
        default_value=TextSubstitution(text="30.0"),
        description="Seconds of continuous severe WTRTK angle drift before reset",
    )
    declare_wtrtk_auto_restart_angle_limit_arg = DeclareLaunchArgument(
        "wtrtk_auto_restart_angle_limit_deg",
        default_value=TextSubstitution(text="30.0"),
        description="Absolute angle_x/angle_y threshold for WTRTK drift reset",
    )
    declare_geofence_recovery_clearance_arg = DeclareLaunchArgument(
        "geofence_recovery_clearance_m",
        default_value=TextSubstitution(text="0.15"),
        description="Minimum clearance for every segment of a recovery path (m)",
    )
    declare_geofence_recovery_target_clearance_arg = DeclareLaunchArgument(
        "geofence_recovery_target_clearance_m",
        default_value=TextSubstitution(text="0.8"),
        description="Required inward clearance before ending geofence recovery (m)",
    )
    declare_geofence_recovery_heartbeat_timeout_arg = DeclareLaunchArgument(
        "geofence_recovery_heartbeat_timeout_sec",
        default_value=TextSubstitution(text="1.0"),
        description="Stop chassis recovery if RTK heartbeat is absent this long (s)",
    )
    declare_enable_calib_slip_compensation_arg = DeclareLaunchArgument(
        "enable_calib_slip_compensation",
        default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description=(
            "Use a geofence-checked prebias staging point before the final "
            "waypoint heading turn when calibration slip is detected"
        ),
    )
    declare_enable_calib_position_correction_arg = DeclareLaunchArgument(
        "enable_calib_position_correction",
        default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description=(
            "Segment the final waypoint heading turn and translate back to "
            "the calibration start between segments to suppress slope slide"
        ),
    )
    declare_initial_move_suppression_distance_arg = DeclareLaunchArgument(
        "initial_move_suppression_distance_m",
        default_value=TextSubstitution(text="150.0"),
        description=(
            "During INITIAL_MOVE (start -> first waypoint), apply the area "
            "ultrasonic suppression only within this distance (m) of the first waypoint"
        ),
    )
    declare_boundary_cycle_reset_distance_arg = DeclareLaunchArgument(
        "boundary_cycle_reset_distance_m",
        default_value=TextSubstitution(text="1.0"),
        description=(
            "Boundary correction cycle count restarts when a new trigger is "
            "farther than this distance (m) from the first trigger of the run"
        ),
    )
    declare_boundary_clearance_distance_arg = DeclareLaunchArgument(
        "boundary_clearance_distance_m",
        default_value=TextSubstitution(text="0.5"),
        description=(
            "Minimum measured travel distance away from a boundary trigger "
            "before ordinary boundary correction can finish (m)"
        ),
    )
    declare_geofence_entry_area_path_arg = DeclareLaunchArgument(
        "geofence_entry_area_path",
        default_value=TextSubstitution(text=""),
        description=(
            "Optional pre-surveyed common entry-area fence JSON. "
            "When empty, use cleaning_path/common_entry_area.fence.json if present."
        ),
    )
    declare_enable_sensors_485_arg = DeclareLaunchArgument(
        "enable_sensors_485",
        default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description="Start the onboard /io_data publisher",
    )
    declare_enable_io_timeout_protection_arg = DeclareLaunchArgument(
        "enable_io_timeout_protection",
        default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description="Stop RTK navigation when /io_data is absent or stale (disable only for bench tests)",
    )

    # 声明robot_ID参数，默认值可自定义（比如"GF-HZ-TEST"）
    declare_robot_id_arg = DeclareLaunchArgument(
        "robot_ID",  # 参数名 和ROS1的 arg name="robot_ID" 对应
        default_value=TextSubstitution(text="QUWO_Fuyu"),  # 默认值
        description="机器人唯一标识ID，用于拼接MQTT主题"
    )

    # 滚刷配置：0表示未安装滚刷，1只控制3号，2控制3、4号。
    declare_brush_motor_count_arg = DeclareLaunchArgument(
        "brush_motor_count",
        default_value=TextSubstitution(text="2"),
        description="滚刷电机数量，只支持0、1或2",
    )
    declare_aimotor_brush_direction_mode_arg = DeclareLaunchArgument(
        "aimotor_brush_direction_mode",
        default_value=TextSubstitution(text="same"),
        description="AIMotor 双滚刷方向模式：same 或 opposite",
    )
    declare_brush_off_on_edge_turn_arg = DeclareLaunchArgument(
        "brush_off_on_edge_turn",
        default_value=TextSubstitution(text="true"),
        choices=["true", "false"],
        description="围栏边缘航点掉头校准时停刷，中间航点校准保持滚刷",
    )
    declare_brush_off_turn_threshold_deg_arg = DeclareLaunchArgument(
        "brush_off_turn_threshold_deg",
        default_value=TextSubstitution(text="30.0"),
        description="航点转角超过该值（度）视为边缘掉头",
    )
    declare_brush_use_kinco_arg = DeclareLaunchArgument(
        "brush_use_kinco",
        default_value=TextSubstitution(text="true"),
        description="滚刷3/4协议：false使用AIMotor，true使用步科iSMK",
    )
    declare_motor_auto_enable_arg = DeclareLaunchArgument(
        "motor_auto_enable",
        default_value=TextSubstitution(text="true"),
        description="初始状态设为ENABLE，零速初始化电机，磁导航确认在仓后转DISABLE",
    )
    declare_enable_brush_test_arg = DeclareLaunchArgument(
        "enable_brush_test",
        default_value=TextSubstitution(text="false"),
        description="在NORMAL/ENABLE状态下以零轮速启动滚刷测试",
    )
    kinco_parameters = (
        ("kinco_encoder_resolution", "65536", int, "步科编码器每转计数，默认取手册示例，现场需确认"),
        ("kinco_reduction_ratio", "10.0", float, "步科电机轴到滚刷输出轴的机械减速比"),
        ("kinco_acceleration_rps2", "100.0", float, "步科电机侧加速度，单位rps/s"),
        ("kinco_deceleration_rps2", "10.0", float, "步科电机侧减速度，单位rps/s"),
        ("kinco_peak_current_a", "47.9", float, "步科电机峰值电流Ipeak，单位A，用于0x6078电流换算"),
        ("kinco_brush_speed_rpm", "110.0", float, "步科滚刷输出轴转速上限，单位r/min"),
        ("kinco_guard_time_ms", "100", int, "步科节点保护RTR请求周期，单位ms，范围50至65535"),
        ("kinco_guard_life_factor", "5", int, "步科节点保护超时倍数，范围2至255"),
    )
    declare_kinco_args = tuple(
        DeclareLaunchArgument(
            name, default_value=TextSubstitution(text=default),
            description=description,
        )
        for name, default, value_type, description in kinco_parameters
    )
    # AIMotor 速度模式参数：加减速度单位为电机侧 Pul/s^2，方向取 1 或 -1。
    declare_profile_acceleration_arg = DeclareLaunchArgument(
        "profile_acceleration",
        default_value=TextSubstitution(text="60000"),
        description="AIMotor 速度模式加速度，单位 Pul/s^2",
    )
    declare_profile_deceleration_arg = DeclareLaunchArgument(
        "profile_deceleration",
        default_value=TextSubstitution(text="445000"),
        description="AIMotor 速度模式减速度，单位 Pul/s^2；启动时通过0x6084回读确认",
    )
    declare_motor_direction_args = tuple(
        DeclareLaunchArgument(
            f"motor_direction_{motor_id}",
            default_value=TextSubstitution(
                text="-1" if motor_id in (1, 2, 4) else "1"
            ),
            description=(
                f"AIMotor 电机 {motor_id} 速度指令方向，"
                f"默认{'反转' if motor_id in (1, 2, 4) else '正转'}，"
                "1 正常，-1 反向"
            ),
        )
        for motor_id in range(1, 5)
    )
    declare_kinco_motor_direction_args = tuple(
        DeclareLaunchArgument(
            f"kinco_motor_direction_{motor_id}",
            default_value=TextSubstitution(
                text="-1" if motor_id == 3 else "1"
            ),
            # default_value=TextSubstitution(text="-1"),
            choices=["1", "-1"],
            description=(
                f"Kinco 电机 {motor_id} 速度指令方向，1 正常，-1 反向"
            ),
        )
        for motor_id in (3, 4)
    )

    declare_enable_magnetic_navigation_arg = DeclareLaunchArgument(
        "enable_magnetic_navigation",
        default_value=TextSubstitution(text="true"),
        description="Use W200B magnetic correction in loading/unloading straight phases",
    )

    declare_magnetic_test_loading_arg = DeclareLaunchArgument("magnetic_test_loading_direct", default_value=TextSubstitution(text="false"), description="LOADING直接进入后退磁导航测试")
    declare_unloading_magnetic_arg = DeclareLaunchArgument(
        "unloading_use_magnetic_navigation",
        default_value=TextSubstitution(text="true"),
        description="出仓沿纵向磁条纠偏，无磁条时继续直行",
    )
    declare_unloading_duration_arg = DeclareLaunchArgument(
        "unloading_forward_duration_sec",
        default_value=TextSubstitution(text="20.0"),
        description="出仓前进总时长（秒），包含磁条段和无磁条段",
    )
    declare_cleaning_low_battery_threshold_arg = DeclareLaunchArgument("cleaning_low_battery_threshold", default_value=TextSubstitution(text="90.0"), description="清扫/出仓低电量阈值(%)")
    declare_auto_cleaning_low_battery_threshold_arg = DeclareLaunchArgument("auto_cleaning_low_battery_threshold", default_value=TextSubstitution(text="20.0"), description="AUTO_CLEANING中途低电量暂停阈值(%)")
    declare_auto_cleaning_finish_to_loading_arg = DeclareLaunchArgument("auto_cleaning_finish_to_loading", default_value=TextSubstitution(text="false"), description="AUTO_CLEANING清扫完成后是否自动进入LOADING")

    declare_imu_odom_fallback_arg = DeclareLaunchArgument(
        "enable_imu_odom_fallback",
        default_value=TextSubstitution(text="false"),
        description=(
            "Enable short RTK position-loss IMU/odometry hold on an eligible "
            "straight waypoint segment"
        ),
    )
    declare_post_calib_bearing_hold_arg = DeclareLaunchArgument(
        "enable_post_calib_bearing_hold",
        default_value=TextSubstitution(text="false"),
        description="Enable bearing-only startup protection after waypoint calibration",
    )


    declare_stanley_k_path_arg = DeclareLaunchArgument(
        "stanley_k_path",
        default_value=TextSubstitution(text="0.45"),
        description="Stanley lateral gain for normal path tracking",
    )
    declare_stanley_k_near_target_arg = DeclareLaunchArgument(
        "stanley_k_near_target",
        default_value=TextSubstitution(text="0.42"),
        description="Stanley lateral gain within 1.3 m of the target",
    )
    # 以下纠偏参数由 rtk_nav 消费：速度和纠偏量统一使用轮子减速器输出轴 r/min，
    # ratio 为无量纲比例。
    # RTK/Stanley 纠偏比例，1.0 表示使用完整纠偏量。
    declare_rtk_correction_ratio_arg = DeclareLaunchArgument(
        "rtk_correction_ratio",
        default_value=TextSubstitution(text="1.0"),
        description="RTK/Stanley correction ratio applied to wheel output-shaft r/min",
    )
    # RTK/Stanley 纠偏速度上限（轮子输出轴 r/min）。
    declare_rtk_max_correction_arg = DeclareLaunchArgument(
        "rtk_max_correction",
        default_value=TextSubstitution(text="10.026761"),
        description="Maximum RTK correction: 15% of wheel output-shaft speed",
    )

    # 定义电机控制节点
    motor_control_node = Node(
        package='motor_control',  # 对应 ROS1 的 pkg，包名不变
        executable='motor_control',  # 对应 ROS1 的 type，可执行文件名称
        # name='motor_control',  # 对应 ROS1 的 name，节点名称
        output='screen',  # 对应 ROS1 的 output，输出到终端
        arguments=['--ros-args', '--log-level', 'can_motor_driver:=info'],
        parameters=[
            # 对应 ROS1 的 param，使用键值对形式配置参数
            {'rtk_path_file': rtk_path_file},
            {'enable_geofence': ParameterValue(
                LaunchConfiguration('enable_geofence'), value_type=bool
            )},
            {'geofence_recovery_heartbeat_timeout_sec': ParameterValue(
                LaunchConfiguration('geofence_recovery_heartbeat_timeout_sec'),
                value_type=float,
            )},
            {'rtk_points_file': '/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/config/rtk_points.md'},
            {'loading_gps': loading_gps},
            {
                # 与 rtk_nav 共用同一前置点距离，手动LOADING与清扫结束返仓保持一致。
                'loading_approach_distance_m': ParameterValue(
                    LaunchConfiguration('loading_approach_distance_m'),
                    value_type=float,
                ),
                'enable_magnetic_navigation': ParameterValue(LaunchConfiguration('enable_magnetic_navigation'), value_type=bool),
                'magnetic_test_loading_direct': ParameterValue(LaunchConfiguration('magnetic_test_loading_direct'), value_type=bool),
                'unloading_use_magnetic_navigation': ParameterValue(
                    LaunchConfiguration('unloading_use_magnetic_navigation'), value_type=bool
                ),
                'unloading_forward_duration_sec': ParameterValue(
                    LaunchConfiguration('unloading_forward_duration_sec'), value_type=float
                ),
                'cleaning_low_battery_threshold': ParameterValue(LaunchConfiguration('cleaning_low_battery_threshold'), value_type=float),
                'auto_cleaning_low_battery_threshold': ParameterValue(LaunchConfiguration('auto_cleaning_low_battery_threshold'), value_type=float),
                'auto_cleaning_finish_to_loading': ParameterValue(LaunchConfiguration('auto_cleaning_finish_to_loading'), value_type=bool),
                'brush_motor_count': ParameterValue(
                    LaunchConfiguration('brush_motor_count'), value_type=int
                ),
                'aimotor_brush_direction_mode': LaunchConfiguration(
                    'aimotor_brush_direction_mode'
                ),
                'brush_use_kinco': ParameterValue(
                    LaunchConfiguration('brush_use_kinco'), value_type=bool
                ),
                'motor_auto_enable': ParameterValue(
                    LaunchConfiguration('motor_auto_enable'), value_type=bool
                ),
                'enable_brush_test': ParameterValue(
                    LaunchConfiguration('enable_brush_test'), value_type=bool
                ),
                **{
                    name: ParameterValue(
                        LaunchConfiguration(name), value_type=value_type
                    )
                    for name, default, value_type, description in kinco_parameters
                },
                'profile_acceleration': ParameterValue(
                    LaunchConfiguration('profile_acceleration'), value_type=int
                ),
                'profile_deceleration': ParameterValue(
                    LaunchConfiguration('profile_deceleration'), value_type=int
                ),
                **{
                    f'motor_direction_{motor_id}': ParameterValue(
                        LaunchConfiguration(f'motor_direction_{motor_id}'),
                        value_type=int,
                    )
                    for motor_id in range(1, 5)
                },
                **{
                    f'kinco_motor_direction_{motor_id}': ParameterValue(
                        LaunchConfiguration(f'kinco_motor_direction_{motor_id}'),
                        value_type=int,
                    )
                    for motor_id in (3, 4)
                },
            },
        ]
    )
    magnetic_navigation_node = Node(
        package='motor_control',
        executable='magnetic_navigation',
        name='magnetic_navigation',
        output='screen',
        respawn=True,
        respawn_delay=1.0,
        parameters=[
            {'serial_port': '/dev/magnetic_nav'},
            {'baud_rate': 9600},
            {'device_id': 8},
        ],
    )
    sensors_485_node = Node(
        package='motor_control',  # 对应 ROS1 的 pkg，包名不变
        executable='sensors_485',  # 对应 ROS1 的 type，可执行文件名称
        condition=IfCondition(LaunchConfiguration('enable_sensors_485')),
        respawn=True,
        respawn_delay=1.0,
        # name='sensors_485',  # 对应 ROS1 的 name，节点名称
        # output='screen',  # 对应 ROS1 的 output，输出到终端
        parameters=[
            {'gpio_chip': '/dev/gpiochip6'},
            # {'gpio_lines': [9, 8, 7, 6]},
            {'gpio_lines': [4, 5, 3, 2]},
            {'poll_interval': 0.01},
            {'gpio_use_sudo': False},
        ]
    )
        # 配置激光节点
    laser_node = Node(
        package='motor_control',
        executable='laser_distance',
        name='laser_distance_node',
        parameters=[
            {'serial_port': '/dev/laser'},    # 替换为实际串口设备路径
            {'baud_rate': 115200}
        ]
    )

    # 充电485节点
    charging_node = Node(
        package='motor_control',
        executable='charging',
        name='charging_485_node',
        respawn=True,
        respawn_delay=1.0,
        parameters=[
            {'serial_port': '/dev/battery_charging'},    # 替换为实际串口设备路径
            {'slave_addr': 2},
            {'battery_addr': 1},
            {'battery_baud_rate': 9600},
            {'battery_internal_resistance': 0.13},
            {'battery_soc_filter_time_constant': 30.0},
            {'battery_soc_max_rate': 0.2},
            {'battery_soc_max_down_rate': 0.02},
            {'battery_soc_hold_current': 5.0},
            {'battery_soc_rest_current': 1.0},
            {'battery_soc_rest_rate': 0.05},
            {'battery_soc_state_file': '~/.ros/battery_soc_state.json'},
            {'battery_soc_state_max_age': 600.0},
            {'battery_soc_save_interval': 5.0},
            {'timeout': 0.5}
        ]
    )
    rtk_navigator = Node(
        package='rtk_nav',
        executable='rtk_nav',
        name='rtk_nav',
        # output='screen',
        parameters=[
            {'rtk_path_file': rtk_path_file},
            {'enable_geofence': ParameterValue(
                LaunchConfiguration('enable_geofence'), value_type=bool
            )},
            {'enable_geofence_candidate_path_planning': ParameterValue(
                LaunchConfiguration('enable_geofence_candidate_path_planning'),
                value_type=bool,
            )},
            {'enable_post_calib_bearing_hold': ParameterValue(
                LaunchConfiguration('enable_post_calib_bearing_hold'),
                value_type=bool,
            )},
            {'enable_wtrtk_auto_restart': ParameterValue(
                LaunchConfiguration('enable_wtrtk_auto_restart'), value_type=bool
            )},
            {'wtrtk_auto_restart_drift_timeout_sec': ParameterValue(
                LaunchConfiguration('wtrtk_auto_restart_drift_timeout_sec'), value_type=float
            )},
            {'wtrtk_auto_restart_angle_limit_deg': ParameterValue(
                LaunchConfiguration('wtrtk_auto_restart_angle_limit_deg'), value_type=float
            )},
            {'geofence_recovery_clearance_m': ParameterValue(
                LaunchConfiguration('geofence_recovery_clearance_m'),
                value_type=float,
            )},
            {'geofence_recovery_target_clearance_m': ParameterValue(
                LaunchConfiguration('geofence_recovery_target_clearance_m'),
                value_type=float,
            )},
            {'enable_calib_slip_compensation': ParameterValue(
                LaunchConfiguration('enable_calib_slip_compensation'), value_type=bool
            )},
            {'enable_calib_position_correction': ParameterValue(
                LaunchConfiguration('enable_calib_position_correction'), value_type=bool
            )},
            {'geofence_entry_area_path': LaunchConfiguration(
                'geofence_entry_area_path'
            )},
            {'initial_move_suppression_distance_m': ParameterValue(
                LaunchConfiguration('initial_move_suppression_distance_m'),
                value_type=float,
            )},
            {'boundary_cycle_reset_distance_m': ParameterValue(
                LaunchConfiguration('boundary_cycle_reset_distance_m'),
                value_type=float,
            )},
            {'boundary_clearance_distance_m': ParameterValue(
                LaunchConfiguration('boundary_clearance_distance_m'),
                value_type=float,
            )},
            {'loading_gps': loading_gps},
            {
                'loading_approach_distance_m': ParameterValue(
                    LaunchConfiguration('loading_approach_distance_m'),
                    value_type=float,
                ),
                'auto_cleaning_finish_to_loading': ParameterValue(
                    LaunchConfiguration('auto_cleaning_finish_to_loading'),
                    value_type=bool,
                ),
                'enable_io_timeout_protection': ParameterValue(
                    LaunchConfiguration('enable_io_timeout_protection'), value_type=bool
                ),
                'brush_use_kinco': ParameterValue(
                    LaunchConfiguration('brush_use_kinco'), value_type=bool
                ),
                'brush_off_on_edge_turn': ParameterValue(
                    LaunchConfiguration('brush_off_on_edge_turn'), value_type=bool
                ),
                'brush_off_turn_threshold_deg': ParameterValue(
                    LaunchConfiguration('brush_off_turn_threshold_deg'),
                    value_type=float,
                ),
                'enable_imu_odom_fallback': ParameterValue(
                    LaunchConfiguration("enable_imu_odom_fallback"),
                    value_type=bool,
                ),
                'stanley_k_path': ParameterValue(
                    LaunchConfiguration("stanley_k_path"), value_type=float
                ),
                'stanley_k_near_target': ParameterValue(
                    LaunchConfiguration("stanley_k_near_target"), value_type=float
                ),
                'rtk_correction_ratio': ParameterValue(
                    LaunchConfiguration("rtk_correction_ratio"), value_type=float
                ),
                'rtk_max_correction': ParameterValue(
                    LaunchConfiguration("rtk_max_correction"), value_type=float
                ),
            },
        ]
    )
    # RTK录制的消息解析节点（原ROS1中未注释的节点）
    wtrtk_parse_txt_node = Node(
        package='rtk_nav',
        executable='wtrtk_parse_txt',
        name='wtrtk_parse_txt',
        output='screen',
        parameters=[
            # {'file_path': '/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/rtkmsgs/返回.txt'}
            # 原注释的其他参数可取消注释添加
            # {'file_path': '/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/rtkmsgs/道路边轨迹3.txt'}
            {'file_path': '/home/forlinx/robot_cleaning/src/rtk_nav/rtk_nav/rtkmsgs/道路边轨迹3.txt'}
        ]
    )

    # RTK实时消息解析节点（原ROS1中注释的节点，保留注释结构）
    wtrtk_serial_driver_node = Node(
        package='rtk_nav',
        executable='wtrtk_serial_driver',
        name='wtrtk_serial_driver',
        output='screen',
        respawn=True,
        respawn_delay=1.0,
        parameters=[
            {'port': '/dev/WTRTK'},
            {'baud': 230400}
        ]
    )

    # ===================== 2. 配置MQTT桥接节点 (对应ROS1的 <node>) =====================
    mqtt_ros_bridge_node = Node(
        package="mqtt_ros2",  # ROS2功能包名（替换为你的实际包名）
        executable="mqtt_ros2_bridge",  # 节点可执行文件名（setup.py中配置的console_scripts名称）
        name="mqtt",  # 节点名称 和ROS1的 name="mqtt_ros_bridge" 对应
        output='log',  # 不输出终端 ✅,  # 日志输出到终端（ROS1的 output="screen"）
        respawn=True,
        respawn_delay=2.0,
        arguments=['--ros-args', '--log-level', 'fatal'],  # 关闭所有日志
        # emulate_tty=True,  # 确保彩色日志、交互正常
        # 传递参数（对应ROS1的 <param>）
        parameters=[
            {
            "broker": "121.40.57.48",  # MQTT服务器地址
            "port": 1883,  # MQTT端口
            "user": "gf-mounted",  # MQTT用户名
            "password": "20230810",  # MQTT密码
            # 拼接参数：robot/$(arg robot_ID)/status → ROS2用LaunchConfiguration
            "topic_status": ["robot/", LaunchConfiguration("robot_ID"), "/status"],
            "topic_dock_status": ["dock/", LaunchConfiguration("robot_ID"), "/status"],
            "topic_cmd": ["robot/", LaunchConfiguration("robot_ID"), "/cmd"],
            "topic_command": ["robot/", LaunchConfiguration("robot_ID"), "/command"],
            "topic_result": ["robot/", LaunchConfiguration("robot_ID"), "/result"],
            "client_id": ["python-mqtt-client-a", LaunchConfiguration("robot_ID")]
            }
        ]
    )

    # 组装所有节点到 LaunchDescription
    ld = LaunchDescription()
    ld.add_action(declare_enable_geofence_arg)
    ld.add_action(declare_enable_geofence_candidate_path_planning_arg)
    ld.add_action(declare_enable_wtrtk_auto_restart_arg)
    ld.add_action(declare_wtrtk_auto_restart_drift_timeout_arg)
    ld.add_action(declare_wtrtk_auto_restart_angle_limit_arg)
    ld.add_action(declare_geofence_recovery_clearance_arg)
    ld.add_action(declare_geofence_recovery_target_clearance_arg)
    ld.add_action(declare_geofence_recovery_heartbeat_timeout_arg)
    ld.add_action(declare_enable_calib_slip_compensation_arg)
    ld.add_action(declare_enable_calib_position_correction_arg)
    ld.add_action(declare_initial_move_suppression_distance_arg)
    ld.add_action(declare_boundary_cycle_reset_distance_arg)
    ld.add_action(declare_boundary_clearance_distance_arg)
    ld.add_action(declare_geofence_entry_area_path_arg)
    ld.add_action(declare_enable_sensors_485_arg)
    ld.add_action(declare_enable_io_timeout_protection_arg)
    ld.add_action(declare_robot_id_arg)
    ld.add_action(declare_brush_motor_count_arg)
    ld.add_action(declare_aimotor_brush_direction_mode_arg)
    ld.add_action(declare_brush_use_kinco_arg)
    ld.add_action(declare_brush_off_on_edge_turn_arg)
    ld.add_action(declare_brush_off_turn_threshold_deg_arg)
    ld.add_action(declare_motor_auto_enable_arg)
    ld.add_action(declare_enable_brush_test_arg)
    for declare_kinco_arg in declare_kinco_args:
        ld.add_action(declare_kinco_arg)
    ld.add_action(declare_profile_acceleration_arg)
    ld.add_action(declare_profile_deceleration_arg)
    for declare_motor_direction_arg in declare_motor_direction_args:
        ld.add_action(declare_motor_direction_arg)
    for declare_kinco_motor_direction_arg in declare_kinco_motor_direction_args:
        ld.add_action(declare_kinco_motor_direction_arg)
    ld.add_action(declare_enable_magnetic_navigation_arg)
    ld.add_action(declare_loading_approach_distance_arg)
    ld.add_action(declare_magnetic_test_loading_arg)
    ld.add_action(declare_unloading_magnetic_arg)
    ld.add_action(declare_unloading_duration_arg)
    ld.add_action(declare_cleaning_low_battery_threshold_arg)
    ld.add_action(declare_auto_cleaning_low_battery_threshold_arg)
    ld.add_action(declare_auto_cleaning_finish_to_loading_arg)
    ld.add_action(declare_imu_odom_fallback_arg)
    ld.add_action(declare_post_calib_bearing_hold_arg)
    ld.add_action(declare_stanley_k_path_arg)
    ld.add_action(declare_stanley_k_near_target_arg)
    ld.add_action(declare_rtk_correction_ratio_arg)
    ld.add_action(declare_rtk_max_correction_arg)
    ld.add_action(mqtt_ros_bridge_node)
    ld.add_action(motor_control_node)

    ld.add_action(sensors_485_node)
    ld.add_action(magnetic_navigation_node)
    # ld.add_action(laser_node)
    ld.add_action(charging_node)
    # ld.add_action(wtrtk_parse_txt_node)
    ld.add_action(rtk_navigator)
    # # 若需要启用注释的节点，取消以下对应行的注释
    ld.add_action(wtrtk_serial_driver_node)

    return ld
