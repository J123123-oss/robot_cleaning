# AGENTS.md

This file provides guidance to Codex (Codex.ai/code) when working with code in this repository.

## 项目概述

ROS2 (jazzy) 室外机器人清扫系统，核心功能：RTK 多航点循迹导航、CAN 总线差速底盘控制、MQTT 云端桥接、485 传感器采集（电池/充电/边界 IO）、GPS 接近与后退磁导航进仓对位。

整机 Launch 的 `robot_ID` 在 `fuyu-final` 默认 `QUWO_Fuyu`，在 `AIMotor` 默认 `test`。现场启动前核对设备 ID。

## 构建、测试与运行

```bash
# 构建（ROS2 colcon）
colcon build --symlink-install

# 构建单个包
colcon build --symlink-install --packages-select motor_control

# 启动全部节点
source install/setup.bash && ros2 launch rtk_nav run.launch.py

# 启动时指定 robot_ID
ros2 launch rtk_nav run.launch.py robot_ID:=my_robot_id

# 运行测试（每个包都有 pytest）
colcon test --packages-select motor_control
colcon test --packages-select rtk_nav
colcon test --packages-select mqtt_ros2

# CAN 接口初始化（启动前执行一次）
sudo bash can_ch340_init.sh

# 自定义消息包需先构建
colcon build --symlink-install --packages-select custom_msgs
```

## 包结构与职责

```
src/
├── custom_msgs/         # 自定义 ROS2 消息和服务定义 (CMake)
│   ├── msg/WTRTK.msg    # RTK 接收机完整数据（差分距离、角度、定位状态、惯导数据等）
│   ├── msg/LatLonPoint.msg
│   └── srv/ChargeControl.srv  # 充电控制（mode + addr 列表）
├── motor_control/       # 底盘控制与传感器采集 (Python)
│   ├── motor_control.py # ★ 主控制节点：状态机核心，键盘/MQTT/遥控三模切换，进仓出仓逻辑
│   ├── motor_driver.py  # CAN 总线电机驱动（左/右轮及可选滚刷，socketcan）
│   ├── remote_control.py # SBUS 遥控器解析
│   ├── sensors_485.py   # RS485 传感器轮询（6 路 IO 边界触发 + 电池电压/温度）
│   ├── charging.py      # 485 无线充电模块（启停、电压电流查询、故障码）
│   ├── laser_distance.py # 激光测距传感器
│   ├── battery_test.py  # 电池测试工具
│   └── custom_rc_parser.py
├── rtk_nav/             # RTK 导航与路径规划 (Python)
│   ├── rtk_nav.py       # ★ RTK 导航控制节点（Stanley 控制器、航点状态机、边界矫正）
│   ├── wtrtk_serial_driver.py  # RTK 接收机串口驱动（发布 /fix 和 /wtrtk_data）
│   ├── wtrtk_parse_txt.py      # RTK 录包回放（离线测试用）
│   ├── cleaning_path_planner.py    # 区域清扫路径生成（矩形参数 → UTM 航点 + 可视化）
│   ├── three_point_planner.py      # 三点标定多区域路径规划
│   ├── full_path_planner.py / full_path_planner_dense.py  # 多区域路径拼接（稀疏/稠密）
│   ├── calucate_bearing.py  # 航向角计算
│   ├── cla_distance.py      # 距离计算工具
│   ├── gnrmc_parse.py       # NMEA RMC 帧解析
│   ├── latlon_test_point.py # 经纬度测试点生成
│   ├── navsat_key_publisher.py
│   ├── config/              # 各区域 YAML 路径配置（000~006，北/南区域）
│   └── launch/run.launch.py # ★ 唯一启动文件，编排所有节点及参数
└── mqtt_ros2/           # MQTT-ROS2 桥接 (Python)
    └── mqtt_ros2_bridge.py  # MQTT 双向桥接：MQTT → /robot_cmd，/robot_state → MQTT
                              # 注意：包含远程 shell 执行能力（topic_command），安全风险高
```

## 核心架构

### 控制模式与状态机

三种控制模式（`ControlMode`）：`NORMAL`（键盘）、`REMOTE`（遥控器）、`AUTO_CLEANING`（RTK 自动导航）。模式切换通过 `/keyboard/control` 话题发布 `r`/`n`/`m` 字符实现。

**主状态机**驱动逻辑在 `motor_control.py` 的 `MotorControlNode`：10Hz 定时器根据当前模式和键盘/MQTT 输入下发速度。`x` 进入 ENABLE，`u` 发起 START，`h` 停车保持 HOLD，`z` 进入 DISABLE。

**导航状态机**在 `rtk_nav.py` 的 `RTKNavControlNode`（10Hz）：
`IDLE → INITIAL_MOVE → WAYPOINT_MOVE → WAYPOINT_CALIB → ... → COMPLETED`
- 航点停车确认后进入 `WAYPOINT_CALIB`，常规目标精度 1°。总超时且残差 ≤2° 时允许继续，超过 2° 时置 2048。
- 清扫结束后关闭滚刷，按配置接入进仓前置点。发布 COMPLETED 后复位为 IDLE，若有下一条路线则预加载，等待下次任务。
- RTK 质量超出允许降级条件时停车暂停。可恢复暂停保持 AUTO，重新通过门控后继续。需人工介入时转 HOLD/NORMAL，结合 `/rtk/nav_state` 的 `pause_reason`、`auto_resume` 和 `seq` 排查。

### Stanley 控制器

整机默认 `stanley_k_path=0.45`、`stanley_k_near_target=0.42`，横偏限幅 `MAX_LATERAL_ERROR=1.0` m。巡航 0.35 m/s，单轮上限 0.40 m/s。倒车时航向项随运动方向取反，差速输出按实际运动方向分配。

### 边界矫正状态机

RTK 导航中，确认触边后先停车，再沿允许方向直线脱离 2 秒。回正需要原地转向时检查四路 IO。无安全脱离方向或矫正超时则停车暂停。

### 关键话题

| 话题 | 方向 | 说明 |
|------|------|------|
| `/fix` | wtrtk → rtk_nav | GPS 经纬度 (NavSatFix) |
| `/wtrtk_data` | wtrtk → rtk_nav | RTK 完整数据 (WTRTK) |
| `/rtk/motor_speed` | rtk_nav → motor_control | AIMotor 配置使用的左右轮及滚刷转速 (Vector3) |
| `/rtk/motion_command` | rtk_nav → motor_control | 混合协议使用的带时间戳轮速及滚刷三态指令 (RtkMotionCommand) |
| `/motor/drive_twist` | AIMotor 驱动 → rtk_nav | 停稳确认用线速度和角速度，时间戳取左右轮实际反馈中较早的一路 (TwistStamped) |
| `/keyboard/control` | 外部 → motor_control | 控制指令字符 (String) |
| `/robot_cmd` | mqtt → motor_control | MQTT 下发的控制指令 (String) |
| `/robot_state` | motor_control → mqtt | 机器人状态上报 (String) |
| `/charging_fault_code` | charging → * | 充电故障码 (Int16) |
| `/laser_distance` | laser → * | 激光测距数据 |

### 关键服务

| 服务 | 说明 |
|------|------|
| `/start_charging` | 开始充电 (ChargeControl) |
| `/stop_charging` | 停止充电 (ChargeControl) |
| `/query_volt_curr` | 查询电压电流 (Trigger) |

### 进仓/出仓流程

**出仓**（START）：键盘 `u` 触发 → 定时前进（`unloading_forward_duration_sec`，整机默认 20 秒，独立节点默认 14 秒）→ 停车结算 2 秒 → AUTO。独立 `UNLOADING` 完成后保持 `HOLD`。`unloading_use_magnetic_navigation` 默认打开，识别到新鲜纵向磁条时纠偏，T 型磁条满位、无磁条或样本过期时以基础轮速直行。

**进仓**（LOADING）：键盘 `l`、MQTT 或清扫完成触发。默认先用 GPS 接近前置点（偏移 2.0 m，设为 0 跳过）和真实进仓点，再对准航向并后退磁导航。满足接管条件可提前转磁导航。`magnetic_test_loading_direct` 默认关闭。

## 已知问题与注意事项

1. **MQTT 远程 shell 执行**：`mqtt_ros2_bridge.py` 中 `topic_command` 会直接 `subprocess.Popen(shell=True)` 执行任意命令。这是 P0 安全风险，生产环境应移除或加白名单。

2. **硬编码路径和参数大量存在**：`run.launch.py` 和 `motor_control.py` 中串口设备名（`/dev/ttyS2`, `/dev/laser`, `/dev/WTRTK`）、文件路径、MQTT 凭据均硬编码。换机器需逐一修改。

3. **CAN 接口依赖**：电机驱动通过 `socketcan`（can0）通信，启动前需 `can_ch340_init.sh` 初始化。还依赖 `ch341.ko` 内核模块。

4. **systemd 自启**：`can_ch340_init.service` 和 `motor_start.service` 用于开机自启，后者会等待 MQTT broker 可达后启动 ROS2 launch。

5. **路径文件格式**：航点文件为每行 `lon,lat,heading` 的纯文本，跨文件导航时按文件名数字前缀（如 `001_xxx.txt` → `002_xxx.txt`）自动切换。

6. **REVIEW.md** 记录了详细的需求确认清单和排障顺序，接手项目时应先阅读。

## MQTT 状态上报约定

- `publish_state()` 的 `state_msg` 中，除 `current_lon/current_lat` 保留原始精度外，所有层级的浮点数统一四舍五入至两位小数；保持数字类型，整数、布尔值、字符串和空值不转换，不修改内部采样数据。

## 变更记录约定

- 根目录 `FIX_SUMMARY.md` 是项目变更汇总，按日期倒序记录，写法保持精简。
- 一个提交一条记录，用一到两句话概括“做了什么、为什么、结果如何”。不列测试文件名、测试项数、具体文件或函数改动清单，也不写长段现场日志摘要。
- 每条记录以 Git 短哈希开头便于检索，例如 `- \`d249484\` 倒车时 Stanley 航向项随运动方向取反，避免倒车闭环正反馈。`；尚未提交或历史条目无哈希时不加前缀。
- 需要完整证据（日志片段、测试清单、现场复现过程）时写入 `rtklog/` 或 `docs/` 对应文件并在记录中一句带过，不堆在汇总里。

## 充电启动约定

- 进仓完成、磁导航到位和低电量恢复均通过 `_request_charge_if_docked()` 请求充电；统一入口必须检查 `DISABLE` 及 `/magnetic/mask` 最新原始样本至少 6 位触发，不能只由调用方判断到位。
- 原始 mask 与接收时间单独保存，不使用后退纠偏复用的历史 mask 或 MQTT 显示字段作为充电依据；未收到样本或样本超过 0.5 秒时禁止启动。
- 保留充电请求 pending 保护与 30 秒节流；充电异常由充电器故障码上报，不增加低电流看门狗。

## 清扫测试与导航收尾约定

- 整机 Launch 和独立底盘节点的 `auto_cleaning_finish_to_loading` 均默认 true，清扫完成后进入 LOADING。仅测试清扫时须显式传入 `auto_cleaning_finish_to_loading:=false`，完成后保持 HOLD。
- 导航 COMPLETED 仅在底盘仍处于 AUTO_CLEANING 控制模式且不在进出仓流程时触发收尾；重复或切出自动模式后到达的完成消息不得再次切换状态。
- 非 AUTO_CLEANING 的模式消息可重复发布，零速停车保留；无航点的上下文重置和对应日志仅在模式发生变化时执行，避免周期消息反复清理、刷屏。

## 导航航段缓存约定

- Stanley 路径起点和方向属于同一航段，失效时必须同时清除；切点、恢复进度、重建航段后不得使用上一航段方向。
- 暂停恢复和 AUTO 航向门控对齐共用当前航段方向选择：有效缓存优先；无有效缓存时，使用当前目标及其前置航点重算，首点使用跨文件前置点或当前位置。
- 航段缓存回归测试放在 `src/rtk_nav/test/test_segment_direction_recovery.py`，覆盖切点后立即暂停恢复和航向门控对齐。

## 导航定位与到点确认约定

- `navigation_position_safety.py` 负责定位跳变检查和到点确认；规则说明放在 `docs/navigation_position_safety.md`，测试放在 `src/rtk_nav/test/test_navigation_position_safety.py`。
- 自动导航中，普通 RTK 样本的车体中心位置距上一可信位置不得超过 `实时速度（m/s）× min(样本时间差, 1.0 s) + 0.30 m`。实时速度取 `/odom` 纵向速度的绝对值，样本缺失、无效或接收超过 0.25 秒时按 0 m/s 计算。跳变后停车、保留可信坐标，冻结触发时的位移界限。
- 跳变恢复须连续 3 个新定位样本落在原可信位置允许范围内；持续偏移不再要求人工切出 AUTO：车辆静止（`/odom` 速度 ≤0.02 m/s 且新鲜）、5 秒窗口内至少 5 个双 Fixed 新样本、时间跨度至少 2 秒且分布半径 ≤0.10 m、偏移不超过 2.0 m 且新位置位于允许围栏内时，可自动重设可信基准并继续导航。速度未确认、位置仍在漂移、偏移超限、围栏外或围栏已锁存时保持停车等待人工核实。
- 整机 `enable_imu_odom_fallback` 默认关闭。开启后，有效且新鲜的 IMU/里程计备用定位可提供恢复位置参考，沿用 0.30m 残差上限；积分及切回平滑期间不累计到点确认。
- 仅定位 Fixed、坐标有效且时间戳递增的样本可更新导航位置；到点计数另要求定位与定向均 Fixed。重复、乱序和无效帧不得累计确认。
- `WTRTK.position_stamp_ns` 保存实际 GGA 定位帧的原始 ROS 时间戳（纳秒），不能用 WTRTK 帧的 `header.stamp` 替代；串口和回放驱动都须携带该字段，缓存 GGA 不得重复计数。
- 普通航点进入 0.10m 范围先停车，连续 3 个新可信样本确认后才进入最终航向校准；首点保留连续 5 个新样本确认。越界、质量异常、暂停恢复、模式或目标变化均清除旧确认。

## 自动导航边界传感器约定

- 四路 IO 始终采集和上报。轻微差速前进查前方，后退查后方；原地、单轮支点转向、以及较慢轮速不超过较快轮速一半的急弯查四路。
- 匹配已下发动作的原始触发在 IO 回调立即下发零速，并至少保持 0.2 秒。确认后的匹配事件才启动边界矫正。反方向的已有确认不能遮蔽新触发。桥架超声波屏蔽沿用现有配置和适用条件。
- 自动导航默认在缺少 IO 或最后一帧超过 0.5 秒时停车。已开始的脱困若遇到 IO 断流，停车暂停。仅在受控台架测试时可用 `enable_io_timeout_protection:=false` 关闭该断流保护，可同时用 `enable_sensors_485:=false` 停用内置 IO 节点。收到的触边信号仍按原规则处理，备用定位仍要求新鲜 IO。两种底盘协议均拒绝继续执行超过 2.0 秒未更新的导航轮速。
- 边界矫正和几何撤退逐阶段检查当前动作。脱困起步、换向或转向前，须用停车之后的新鲜左右轮反馈确认线速度和角速度均已接近零。转向受阻时优先使用有限的安全直线脱困，无安全方向则停车暂停。备用定位的接入、IO 回调和运行检查使用同一方向规则。

## 电子围栏恢复约定

- 自动导航真实越界立即停车锁存 1024。回边等待、规划、动作和重试均保持 AUTO_CLEANING / GEOFENCE_RECOVERY，等待时禁止运动，只有心跳和安全条件有效才允许受限动作。故障、人工接管和失联保护优先。每轮最多尝试 3 次（含首次），间隔 3 秒，从首次进入起总计不超过 90 秒。耗尽转 HOLD / PAUSE，保留原航点和故障。禁止内部发送 AUTO 重入。
- 状态和模式回调不得授权重试或清零预算。底盘接受人工 HOLD 后的明确 AUTO 指令时以带序号的内部事件通知导航，无需另发确认。仅终态人工重启、安全前进至少 1 m 或新任务重置预算。虚拟机离线验证目录使用独立克隆，按提交隔离源码、构建和测试日志。
- 常规回边安全余量默认 0.15 m，目标余量默认 0.80 m，重试时按已尝试次数增加安全余量，以较小转角选择前进或后退；只能沿预先标定的公共区域或路线围栏内的安全路径回边，单次距离不超过 1 m、总恢复时间不超过 90 秒，持续检查定位、姿态及动作方向 IO，滚刷始终关闭。桥架内不再因原地转向超过 45° 拒绝回边或航点恢复；大角度按 `CALIB_SEGMENT_TURN_DEG`（45°）分段转向，每段到位后停车停稳再继续下一段，90° 掉头只在中间停一次。电机为对称安装，左右轮速度符号相反才是直行、符号相同是转向，回边 TURN/DRIVE 不得按常规差速符号改写；里程计换算必须把右轮反馈先取反再差速积分，不能直接平均左右轮反馈。回边运动确认仅使用 RTK 位移（≥0.20 m，到达目标时可放宽到 0.05 m），不依赖里程计；到点后先停车再等待 3 个新可信定位样本。停稳确认允许使用停车指令后新收到的 `/motor/drive_twist`（接收时间不超过 0.5 秒且速度为零）；静止时反馈采样时间戳可能不刷新，不能只比较采样戳。
- 回到允许区域后，须有 3 个新可信定位样本均保持规定的几何余量（常规回边默认 0.15 m）并确认停车，才清除故障并恢复原航点。回边成功后，自动恢复尝试预算要等导航朝原航点安全前进至少 1 m 才重置，避免刚恢复就再次触边形成无限循环。异常、超时或触边立即停车并重新锁定。
- 公共首点接入区域须现场标定，使用与路线相同 UTM 分带的凸多边形；仅首点到达前可扩展允许区域。启动首点直线接入前须确认全线落在公共区域与路线围栏的并集，未知或不连续时停车，不得凭端点推定整段安全。
- 首点接入方向按当前车体航向与当前位置到首点的方位比较前进/倒车转角，选择较小转角；倒车时必须按倒车运动方向变换Stanley控制输入与左右轮输出。首点到达后仍按航点指定航向校准。

## 滚刷混合协议实现约定

- `motor_driver_kinco.py` 实现步科滚刷协议适配，复用 AIMotor 驱动的 CAN 总线、线程和反馈接口；不得为滚刷创建第二个 CAN 接收线程。
- `brush_use_kinco=false` 保持现有 AIMotor 行为；为 true 时仅 ID 3、4 使用步科协议，滚刷数量仍由 `brush_motor_count` 决定。
- 上层速度统一使用输出轴 r/min。步科编码器分辨率、机械减速比、rps/s 加减速度独立配置，不复用 AIMotor 的脉冲速度或加减速单位。
- 步科 ID 3、4 的方向由 `kinco_motor_direction_3/4` 独立配置（1 正常，-1 反向）；`motor_direction_1..4` 保留给 AIMotor，混合协议只覆盖已配置的步科滚刷方向。
- `aimotor_brush_direction_mode` 仅控制 AIMotor ID 4 的额外目标转速取反，步科 ID 3、4 的方向由各自的步科极性决定。
- 驱动构造参数 `motor_directions` 中显式指定的 ID 优先于进程级 `motor_direction_*` 覆盖值；未显式指定的 ID 保留 ROS 参数配置能力，避免主节点选出的步科方向在基类构造时被 AIMotor 参数二次覆盖。
- 步科方向通过 `607E:00=0/1` 设置，不在 `60FF` 速度上重复乘方向；修改前零速并发送 `6040=0006`、实时回读 `6041` 确认退出使能，修改后必须回读 `607E` 一致，否则初始化失败并禁止使能。
- 协议依据与现场配置说明放在 `docs/kinco_brush_driver.md`，离线协议测试放在 `src/motor_control/test/test_motor_driver_kinco.py`。
- `motor_auto_enable=true` 时初始状态直接设为 ENABLE。启动、手动 ENABLE 和 START 仅使能 AIMotor，步科完成零速配置并确认失能；初始化失败转 DISABLE。ENABLE 下磁导航连续达到进仓完成条件后复用完成流程转 DISABLE。
- 滚刷 `RUN` 首次按需使能，所有已配置步科滚刷通过实时 `6041` 确认后才允许非零转速。`HOLD_ZERO` 保持当前使能状态，供可自动恢复的导航暂停使用。`DISABLE` 用于区间结束、返仓及任务退出，正常流程先零速并确认停稳，再失能。失效指令、故障和显式停机取消待执行的运行请求。
- 步科加速度默认 `100.0 rps/s`、减速度默认 `10.0 rps/s`，继续通过 `kinco_acceleration_rps2` 和 `kinco_deceleration_rps2` 配置。正常失能的停稳确认超时为 3 秒。
- 普通 `z` 失能和节点正常退出均使用步科减速停稳流程。电机故障、状态无法确认及异常退出仍允许紧急失能。
- 整机默认 `brush_use_kinco=true`，步科 ID 3、4 方向依次为 `-1`、`+1`。独立底盘节点默认 `brush_use_kinco=false`，步科方向均为 `-1`。
- 启动 ENABLE 与手动进入 ENABLE 共用状态配套设置：清除完成标记和补发计数、取消方向定时器、状态发布周期设为 0.5 秒。启动初始化成功后立即发布状态，保持轮子和滚刷零速。
- Launch 和独立底盘节点的 `enable_brush_test` 默认关闭。显式开启后，在手动待机、行驶、遥控及 MQTT 轮速 HOLD 时，滚刷使用测试转速，车轮由对应控制源控制。进入 RTK 自动模式后由导航控制滚刷。键盘 `h`、显式失能、进出仓和保护停机优先。步科沿用限时指令和使能确认流程。
- 服务正常退出时 AIMotor 发送零速并保持使能，启动时实时回读 `6041`，已使能节点不得重发 `06→07→0F`；显式 DISABLE、异常退出、初始化或零速发送失败仍失能。步科退出时仍零速失能并停止节点保护。
- ROS 上下文关闭后的 `RCLError/InvalidHandle` 按正常退出处理，不得触发 AIMotor 失能或计为 CAN 接收故障；上下文有效时的同类异常及其他运行异常仍按故障处理。重启验证须包含不注入查询或保活帧的被动 CAN 抓包，避免测试报文影响断通信行为。
- 步科断通信保护采用节点保护，启用前回读确认 `1017=0`、`100C`、`100D`、`6007=1`；RTR 必须复用现有 CAN 发送线程，停止进程后不得由独立服务继续发送。
- 初始化在零速下实时读取 `6041`，仅对故障位有效的节点执行故障复位并确认退出故障；步科先恢复节点保护，再处理遗留故障及方向配置。AIMotor/Kinco 发送使能后必须回读确认 `(6041 & 0x006F)==0x0027`，否则初始化失败转 DISABLE。
- 故障话题中的非零码须回读 `6041` 确认真正有效，已恢复的旧消息不得复位正常节点；真实故障或状态回读失败先转 DISABLE，仅向确认故障的节点发送清故障指令，运行中不得自动恢复非零速度或使能。
- 步科故障描述使用手册 9.3.3.6 表 9-24 的 `KINCO_FAULT_TABLE`，不得套用 AIMotor 故障含义；EMCY 按小端解析 Byte0-1 的 `603F`、Byte2 的 `1001`、Byte4-5 的 `2601` 和 Byte6-7 的 `2602`，Byte3 不作推测。反馈保留原始值并追加中文描述，未知码不得丢弃。

## 任务故障与电流保护

- `/robot_state.error` 是按位或合并的十进制掩码。按位检查，禁止把组合值当单一故障。电机原始码、反馈电流、充电故障分别看 `motor_fault`、`motor_current`、`charging_fault`。更改置位或清除条件时同步 [README 任务故障位](README.md#任务故障位)。
- 1 表示非零电机码经 6041 确认仍有故障或状态无法回读，紧急转 DISABLE。2 保留，激光超时不置位。
- 4 表示 RTK 质量异常，普通 START 要求双 Fixed 和有效 GGA。普通校准短时失锁先停车，持续 3 秒才中止，初始对准质量中断按可恢复暂停处理。
- 原始 GGA 超过 5 秒未刷新或接收机重启时停车。8 包括 WTRTK 断流或双角度持续为零超过 10 秒、行驶中航向误差超过 15° 持续超过 15 秒，以及底盘导航指令断流超过 2 秒。前者按导航暂停流程处理，指令断流转 HOLD。断流重启参数 `wtrtk_data_restart_timeout_sec` 为导航节点启动参数，默认 60 秒，冷却 90 秒，每次断流最多重启 3 次。
- 16 表示普通 START 电量低于 90%，拒绝出仓。512 表示自动清扫电量低于 15%，停车转 HOLD。低电量应急续扫按 DISABLE → RESUME → ENABLE → AUTO 操作，完成任务后恢复保护。
- 32 表示进仓失败，含 GPS 前置检查、接近超时（120 秒）、对准超时（60 秒）、背离、回位失败及后退累计运动 40 秒仍未检测到末端横向磁条，保持 HOLD。
- 64 表示 AUTO 航向门控超时（3 秒和 5 秒窗口波动均须 ≤1°，最多等待 600 秒）。128 包括卡滞脱困、回位、边界撤退、方位角兜底、桥架投影回线选向和回线重试等终态失败。校准总超时残差超过 2° 使用 2048。1024 按电子围栏恢复约定处理。
- 256 仅由电池总电流保护触发。非 HOLD、非 DISABLE 且任一轮或滚刷目标转速绝对值 >0.1 r/min 时，电池电流绝对值 >8 A 持续 ≥5 秒则停车锁存 HOLD。低于或等于阈值、读数无效或监测条件不满足时重置计时。排查后接受 ENABLE、DISABLE 或 AUTO_CLEANING 可清除锁存。
- 底盘节点参数为 `total_current_stall_threshold`、`total_current_stall_duration`。单刷电流仅上报，遗留单刷阈值和计时参数不参与停车。驱动器自身故障仍走电机故障处理。

## 节点异常重启约定

- `respawn` 只用于无运动状态或可安全恢复的节点；它只处理进程退出，不处理卡死。传感器/桥接节点可配置 respawn，`motor_control` 与 `rtk_nav` 不自动重启。
- `rtk_nav` 重启后固定加载默认路线并发布 IDLE，不使用上一次任务的进度；续点只能由人工下发 RESUME 触发（读 `.rtk_nav_progress.json`）。
- `restore_progress_on_abnormal_restart` 保留但默认关闭：关闭时不写 `cleaning_path/.rtk_nav_active.json`，启动时还会清掉残留标记，避免留下永不读取的文件。
- RESUME 复用 `_apply_progress_snapshot`，按当前目标从当前位置重新规划并进入 `WAYPOINT_MOVE`；底盘需人工切到 AUTO_CLEANING，仍受航向门控、电子围栏、RTK 双 Fixed 和 IO 新鲜度约束。
- 恢复失败、快照无效或路线/围栏/索引不合法时必须清空航点并发布 IDLE，禁止 AUTO 驶向默认路线。
- `motor_control` 重启后固定 ENABLE/零速并发布 NORMAL，不得自动回到 AUTO_CLEANING。

## 屋脊转向脱困

- 轮速推算角速度仅允许延长一次 3 秒观察，累计同向进展不足 2° 时进入停车复核。有效进展或新转向阶段重置观察。沿用航向质量、停稳、围栏和 IO 检查。
- 从首次判定卡滞起共用 35 秒脱困预算。单次校准中连续两次直行 RTK 净位移不足 0.10 m 时停止本轮脱困，交给现有校准失败处理。阈值待现场验证。
- 转向窗口到期及脱困期间要求 WTRTK 新帧接收间隔不超过 3.0 秒，过期按航向质量中断处理。

## 航段投影回线约定

- `enable_post_calib_bearing_hold` 整机默认关闭。`post_calib_lateral_recovery_trigger_m` 默认 0.45 m，当前区域路线元数据优先。投影回线阈值限制在 0.35～0.60 m，近点容差 0.55 m。

- 围栏开启时，大横偏在原航段上选取有完整覆盖的接入点。回边后、越点和投影回线共用独占恢复段，按每段目标选择前进或倒车，停稳后分段转向，每段最多 45°。转向后复核实际方位和剩余路径。
- 恢复段使用米制有符号投影检测越点和退偏，按真实运动方向预检下一周期。首个可信越界样本立即停车，已锁存的专用回边仅允许沿核验路径返回，进入后再越界立即中止。接入点停车并连续三个新双 Fixed 样本确认后重建原航段。禁止跨目标复用进度。
