# RTK 循迹 ROS2

ROS2 Jazzy 室外清扫系统。`motor_control` 管理底盘状态、进出仓和电机保护，`rtk_nav` 管理航点跟踪和自动清扫时的滚刷指令。整机默认使用 AIMotor 驱动左右轮，步科 Kinco iSMK 驱动两台滚刷。

## 启动与测试

先配置设备对应的路径、串口和 `robot_ID`，并初始化 CAN 接口。整机默认启用 `wtrtk_serial_driver` 接收实时 RTK。离线回放使用 `wtrtk_parse_txt`，由回放节点单独提供 RTK 数据。

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch rtk_nav run.launch.py
```

### 手动重启 WTRTK

先确认整机节点已经启动，`wtrtk_serial_driver` 会独占 `/dev/WTRTK`。通过 ROS2 服务触发重启，驱动会暂时停止读取串口，调用 4GAC 工具执行 `prepare-4ga`、`AT+CFG` 和 `AT+RESET`，完成后重新打开串口：

```bash
source install/setup.bash
ros2 service call /wtrtk/restart std_srvs/srv/Trigger "{}"
```

返回 `success: true` 表示已发送重启并重新连接串口。返回失败时先查看 `wtrtk_serial_driver` 日志和串口设备占用：

```bash
ros2 service list | grep wtrtk
ros2 node info /wtrtk_serial_driver
ros2 topic echo /wtrtk_data custom_msgs/msg/WTRTK --once
```

现场默认开启姿态漂移自动恢复，可在启动参数中关闭或调整阈值：

```bash
ros2 launch rtk_nav run.launch.py \
  enable_wtrtk_auto_restart:=true \
  wtrtk_auto_restart_drift_timeout_sec:=30.0 \
  wtrtk_auto_restart_angle_limit_deg:=30.0
```

自动重启仅在 `AUTO_CLEANING` 中生效。姿态角超过阈值且 5 秒窗口持续变化，连续 30 秒未收敛时才触发，重启后有冷却时间，避免重复复位。默认开关开启，可用 `enable_wtrtk_auto_restart:=false` 关闭。

驱动每 10 秒输出一次 `[WTRTK诊断]`，包含 GGA/WTRTK 解析失败计数、原始帧和 `/wtrtk_data` 发布的最大间隔、串口打开次数及最近打开/关闭时间。未捕获异常以退出码 1 结束，launch 的 respawn 日志会记录退出码；排查瞬断时先看该日志，再结合 `/wtrtk_data` 的实际间隔。

### 变更记录

近期行为变更、影响范围和验证结果统一记录在 [FIX_SUMMARY.md](FIX_SUMMARY.md)，本文只保留当前处理流程和参数。

### MQTT 远程重新编译并重启

向 MQTT 控制主题 `robot/{robot_ID}/cmd` 或命令主题
`robot/{robot_ID}/command` 发送精确 JSON：

```json
{"command":"RESTART"}
```

桥接节点会在设备上的 `~/robot_cleaning` 执行 `colcon build`，刷新
`install/setup.bash` 环境后执行 `sudo systemctl restart motor_start.service`。
收到请求后先向结果主题返回 `status=accepted`；重新编译失败会返回
`status=failed` 和构建输出。重启进行中重复请求会被忽略。

仅测清扫、完成后停在 `HOLD` 时使用 `auto_cleaning_finish_to_loading:=false`（整机默认值）。独立运行 `motor_control` 时，此参数默认 `true`，测试时需显式关闭。配置了 `loading_gps` 时，RTK 仍会先导航到进仓前置点，然后发出 `COMPLETED`。

室内无 RTK 时可通过 `enable_brush_test:=true` 测试手动滚刷。在其他启停条件满足时，滚刷在手动待机、行驶、遥控或 MQTT 轮速 `HOLD` 中保持测试转速。键盘 `h`、显式失能、进出仓和保护停机优先。进入 RTK 自动模式后由 `rtk_nav` 接管。

```bash
ros2 launch rtk_nav run.launch.py enable_brush_test:=true
```

键盘指令通过 `/keyboard/control` 发布。例如下面的 `r` 请求进入 RTK 导航。`n` 和兼容指令 `m` 切回 `NORMAL`，`w/s/a/d` 控制手动行驶，`x` 请求使能，`h` 停车，`z` 请求失能。

```bash
ros2 topic pub /keyboard/control std_msgs/msg/String "{data: 'r'}" -1
```

## 路径切换与区域跳转

路径标识 `route_id` 是清扫路径文件的文件名去掉 `.txt` 后缀，例如
`006-SmallWarehouse` 对应 `cleaning_path/006-SmallWarehouse.txt`。`rtk_nav` 通过
`/rtk/current_route_id` 发布当前实际加载的标识，`motor_control` 将其同步到
`/robot_state` 的 `route_id` 字段；它不是单纯的显示字段，而是当前导航文件的标识。

### 修改 `route_id`（切换整条路径）

通过 `robot_cmd` 发送下列任一 JSON；`route_id` 不带 `.txt` 后缀：

```bash
ros2 topic pub /robot_cmd std_msgs/msg/String \
  '{data: "{\"route_id\":\"006-SmallWarehouse\"}"}' -1

# 兼容写法
ros2 topic pub /robot_cmd std_msgs/msg/String \
  '{data: "{\"command\":\"CHANGE_ROUTE\",\"route_id\":\"006-SmallWarehouse\"}"}' -1
```

限制条件：

- 仅在底盘状态为 `DISABLE` 时受理；`ENABLE`、`HOLD`、`START`、`LOADING` 和 `AUTO_CLEANING` 均会拒绝。
- 文件必须存在于设备配置的 `cleaning_path/{route_id}.txt`；不存在、空 `route_id` 或带错后缀（如传入 `xxx.txt`）不会切换。
- 成功后导航节点清空旧航点、滚刷事件、校准/边界/force-bearing 上下文和航向异常计时器，将航点索引置为 `0`、导航状态置为 `IDLE`，再加载新文件并发布新的 `route_id`。
- 切换路径不自动启动清扫；标准作业流程是随后下发 `START`，出仓结算后进入 `AUTO_CLEANING` 航向门控。

### 公共首点接入区域

不同路线可共用现场标定的安全区域。将 `common_entry_area.fence.json` 放在
`cleaning_path` 路径目录，或启动时通过 `geofence_entry_area_path:=绝对路径` 指定。
文件使用与路线 `.fence.json` 相同的 UTM 分带，`areas` 包含一个或多个严格凸多边形，
每个 `boundary_utm` 按顺时针或逆时针顺序列出车体中心允许到达的边界点：

```json
{
  "utm_zone": [49, "S"],
  "areas": [
    {"name": "entry", "boundary_utm": [[1, 1], [2, 1], [2, 2], [1, 2]]}
  ]
}
```

上面的坐标仅说明格式，不是现场可使用的标定数据。应按车体尺寸、定位误差、制动距离
和障碍物留出安全余量；凹形区域可拆分为多个凸多边形，不得覆盖障碍物或禁行区域。
显式指定的文件缺失、分带不同或多边形无效时拒绝自动导航。未指定且默认文件不存在时，
保留原路线围栏行为。首点接入前检查当前位置至首点的直线全程在允许区域内，不能直达时
停车，不会自动绕行。首点接入比较前进与倒车的航向转角并选择较小者；到达首点后再按航点航向校准，且不再将公共区域作为正常清扫的围栏扩展。

自动导航中越界时先停车并锁存 `1024`，导航节点会在底盘确认停稳后自动重新进入 AUTO
执行回边，最多 3 次、累计等待 90 秒。回边要求已标定区域覆盖回边路径、双 Fixed、新鲜 IO
和停车反馈；滚刷关闭，单次最多移动 1 米。连续 3 个新可信位置在允许区域内且停稳后才
恢复当前航点；超时、次数耗尽或条件不满足时继续锁存并等待人工处理。
首次使用前须在现场复核边界并受控测试，位置和传感器无法替代障碍物检测。

路线 `.fence.json` 支持分别设置 `area_expansion_radius_m`、
`bridge_expansion_radius_m` 和 `bridge_turn_pad_radius_m`。当前路径规划器使用清扫区域
`0.6 m`、桥架直线走廊 `0.3 m`，并在桥架首尾端点生成 `0.45 m` 转向垫，给下桥原地转向
留出包络；桥架折点仍生成 `0.3 m` 圆角连接区，避免分段矩形之间出现几何缺口。旧文件只有
`expansion_radius_m` 时仍按该值同时兼容清扫区域和桥架走廊；没有
`bridge_turn_pad_radius_m` 时不生成转向垫。区域 YAML 可用
`bridge_expansion_radius_m` / `bridge_turn_pad_radius_m` 单独放宽某个桥架，
未配置的桥架继续使用上述全局值。

### `skip_to_area`（从指定区域续扫）

区域跳转仅接受如下 JSON：

```bash
ros2 topic pub /robot_cmd std_msgs/msg/String \
  '{data: "{\"skip_to_area\":\"bridge_E3out2-E3\"}"}' -1
```

限制与行为：

- 命令入口与 `rtk_nav` 接收端均要求底盘已确认处于 `HOLD`；任何一个检查发现不是 `HOLD` 都会拒绝。不要在 `AUTO_CLEANING` 行驶时直接跳转。
- 区域名不能为空，且当前路径必须已加载航点及区域标签；否则不改变索引。
- 匹配优先级为**精确匹配**、**前缀匹配**（`area.startswith(target)`）、**双向包含匹配**。匹配到多个不同区域时，按路径文件中的先后顺序选择第一个，并在日志中列出候选区域；因此应优先传完整区域名，避免依赖前缀/包含匹配。
- 跳转到匹配区域的首个航点。若当前位置有效，以当前位置建立接入航段；否则回退使用目标航点的前一航点（首航点则使用自身）。旧 Stanley 路径方向不会沿用。
- 跳转会重置校准、边界撤退和 force-bearing 上下文，清除错误码 `128`，并按目标航点索引重新计算滚刷状态；跳入 `#start` 与 `#stop` 之间时滚刷会在恢复 AUTO 后开启。
- 跳转完成时 `rtk_nav` 会发布计划恢复状态 `WAYPOINT_MOVE`，但底盘仍处于 `HOLD`，不会运动。随后重新进入 `AUTO_CLEANING`，仍必须通过 5 秒/30 秒航向门控并完成必要的路径对齐，才从目标航点开始行驶。

```mermaid
flowchart TD
    CMD["robot_cmd JSON"] --> KIND{"route_id 或 skip_to_area?"}
    KIND -- "route_id" --> DISABLED{"底盘为 DISABLE?"}
    DISABLED -- "否" --> REJECT_ROUTE["拒绝：路径切换仅限 DISABLE"]
    DISABLED -- "是" --> FILE{"cleaning_path/{route_id}.txt 存在?"}
    FILE -- "否" --> REJECT_FILE["拒绝：路径文件不存在/标识无效"]
    FILE -- "是" --> LOAD["重置索引=0与导航上下文<br/>加载新路径，nav_state=IDLE"]

    KIND -- "skip_to_area" --> HOLD{"底盘已确认 HOLD?"}
    HOLD -- "否" --> REJECT_SKIP["拒绝：区域跳转仅限 HOLD"]
    HOLD -- "是" --> AREA{"区域标签已加载且可匹配?"}
    AREA -- "否" --> REJECT_AREA["拒绝：空名称/无航点/未匹配"]
    AREA -- "是" --> REJOIN["选择首个匹配航点<br/>当前位置接入路径，重算滚刷"]
    REJOIN --> WAIT_AUTO["保持 HOLD，等待 AUTO_CLEANING"]
    WAIT_AUTO --> GATE["5秒/30秒航向门控与路径对齐"]
    GATE --> RESUME["从目标航点 WAYPOINT_MOVE 续扫"]
```


## 无线充电
### 开始充电

ros2 service call /start_charging custom_msgs/srv/ChargeControl "{}"

### 停止充电
ros2 service call /stop_charging custom_msgs/srv/ChargeControl "{}"

### 查询电压电流
ros2 service call /query_volt_curr std_srvs/srv/Trigger "{}"

### 实时订阅故障码话题
ros2 topic echo /charging_fault_code std_msgs/msg/Int16


## 底盘状态机与 RTK 作业

```mermaid
flowchart TD
    BOOT["上电<br/>零速初始化"] -->|"初始化成功且 motor_auto_enable=true"| ENABLE["ENABLE<br/>手动待机/行驶"]
    BOOT -->|"初始化失败或关闭自动使能"| DISABLE["DISABLE<br/>电机失能"]
    DISABLE -->|"ENABLE"| ENABLE
    ENABLE -->|"START 且电量达标"| START["START / UNLOADING<br/>出仓流程"]
    START -->|"出仓结算完成"| AUTO["AUTO_CLEANING<br/>航向门控与清扫"]
    START -->|"独立出仓完成"| HOLD["HOLD<br/>停车/人工接管"]

    AUTO -->|"RTK质量、航向或IO暂时异常<br/>auto_resume=true"| PAUSE["PAUSE<br/>保持AUTO，零速等待"]
    PAUSE -->|"数据恢复、重新通过门控"| AUTO
    AUTO -->|"校准后横向滑移或反馈短时断流"| RECOVER["自动恢复<br/>停车重采样或横向回线"]
    RECOVER -->|"反馈恢复、回线收敛或改善量达标"| AUTO
    RECOVER -->|"内部重试耗尽或安全条件失败"| HOLD
    AUTO -->|"1024首次越界"| GF_PAUSE["电子围栏PAUSE<br/>锁存1024，保持AUTO"]
    GF_PAUSE -->|"停稳且路径安全"| GF_RECOVER["自动回边<br/>滚刷关闭"]
    GF_RECOVER -->|"3个可信样本且余量达标"| AUTO
    GF_RECOVER -->|"真实越界恢复超时或次数耗尽"| HOLD
    AUTO -->|"128/2048等需人工处理<br/>或1024恢复失败"| HOLD
    HOLD -->|"人工确认后重新下发AUTO"| AUTO

    AUTO -->|"COMPLETED且不自动进仓"| DONE_HOLD["HOLD / NORMAL<br/>清扫结束"]
    AUTO -->|"COMPLETED且自动进仓开启"| LOAD["LOADING<br/>前置点与磁导航对位"]
    LOAD -->|"进仓完成"| DISABLE
```

- `motor_auto_enable=true` 时，底盘启动后进入 `ENABLE`，步科滚刷完成初始化并保持失能。`ENABLE` 和 `START` 仅主动使能 AIMotor，步科在接到有效运行指令后按需使能。磁导航确认已在仓时，`ENABLE` 会经进仓完成流程转为 `DISABLE`。
- `START` 和独立 `UNLOADING` 共用出仓前进流程。起步经过满位 T 型磁条时采用基础轮速，沿纵向磁条行驶时按磁偏差纠偏，驶出磁条后恢复基础轮速，直至从出仓起步计时达到 14 秒。`unloading_use_magnetic_navigation:=false` 时全程采用基础轮速。独立出仓结算后保持 `HOLD`。
- `HOLD` 用于停车、接管和续扫准备。Web `MANUAL` 是独占手动控制入口，MQTT `RC_ENABLE` 用于遥控器接管。切回自动模式后，`rtk_nav` 重新检查航向门控与接入航段。
- `rtk_nav` 经 `/rtk/nav_state` 发送带 `pause_reason`、`auto_resume`、递增 `seq` 的 JSON。底盘丢弃旧序号。`auto_resume=true` 保持 `AUTO_CLEANING` 并停车，`auto_resume=false` 切换到 `HOLD/NORMAL`，等待人工重新进入 AUTO。每条 PAUSE 都必须带原因：共享上下文已经离开 PAUSE 时，生成器滞后产生的旧 PAUSE 不再发布；原因缺失时按 `unspecified_pause` 作为人工介入处理，避免底盘记录为 unknown 后误切 HOLD。
- 底盘仅在仍为 AUTO 且未进入出仓或进仓流程时处理 `COMPLETED`。导航在完成和模式切换时清理上下文，周期重复的非 AUTO 消息只维持停车，避免反复重置和刷屏。

### RTK 执行流程

1. **进入 AUTO**。停车等待定位 Fixed、定向 Fixed 和有效 GGA，通过 3 秒短窗与 5 秒收敛窗，两者航向波动上限均为 1°。门控最长等待 600 秒，超时转人工介入。需要接入既有航段时先做航向对齐。
2. **巡迹与到点**。`INITIAL_MOVE` 接近首点，`WAYPOINT_MOVE` 跟踪后续航段。进入 0.10 m 范围后先停车，首点需要连续 5 个新可信定位样本，普通点需要 3 个。确认到点后进入 `WAYPOINT_CALIB`，达到目标航向精度再推进索引。切点、恢复和重建航段时同步清理或重算 Stanley 起点及方向。
3. **定位异常与恢复**。导航用 GGA 原始时间戳识别重复和乱序样本，定位跳变时保留可信位置，等待连续 3 个新样本满足恢复条件。运行中满足条件时可短时使用 IMU/里程计或定向 Float 降级，备用定位和平滑切回期间暂停累计到点确认。超出降级条件后进入相应暂停流程。详见[导航定位与到点确认](docs/navigation_position_safety.md)。
4. **返仓与任务结算**。到达当前文件最后一个航点后，追加进仓前置点并行驶到该点，此段关闭滚刷。前置点由 `loading_gps` 沿其航向偏移 `loading_approach_distance_m`（默认 2.0 m）得到。导航发出 `COMPLETED` 并复位到 `IDLE`，若存在下一条路径则预加载，等待下次任务。底盘按 `auto_cleaning_finish_to_loading` 决定停在 `HOLD/NORMAL` 或进入 `LOADING`。

**校准后起步与横向回线**。普通航点最终校准完成后，前往下一航点的起步阶段先按目标实时方位只做航向控制。起步保护持续 4 s、行驶 3 m 或进入近点减速范围时结束。横向偏差超过 `0.50m`（区域可用 `post_calib_lateral_recovery_trigger_m` 覆盖）且连续 2 个新鲜可信样本确认后进入分层回线。小于 `0.35m` 直接交给 Stanley，中等滑移进入横向回线，大于 `0.60m` 先停车执行一次分段航向校准和位置回正，再重新评估。回线使用 1.0m/1.5m 前视和不超过 20° 的补偿角，目标是连续 3 个可信样本达到 `0.12m` 以内，或在 2.0m/9s 预算内达到放行条件。超时或走满距离时，横向误差不超过 `0.50m`，或相对初始误差至少改善 `0.05m` 且不超过 `0.60m`，即可交给 Stanley，避免可恢复滑移进入 HOLD。反馈接收超过 `0.35s` 时立即停车重采样，最多等待 10s，不消耗内部回线重试次数；反馈恢复后重建生成器继续运行。只有回线恶化超过 `0.15m`、内部重试耗尽或安全条件失败才进入 `post_calib_lateral_recovery_failed` 终态。桥架接入、桥架前一航点和倒车航段不做普通回线。区域可在 YAML 中通过 `post_calib_lateral_recovery_trigger_m` 覆盖触发阈值，生成器写入 `#@post_calib_lateral_recovery_trigger_m` 元数据，导航优先使用当前航段区域的阈值，未配置区域回退到运行时全局参数。启用电子围栏时，按补偿后的方位检查前方 1.5m 线段；不允许时先尝试短距离回到上一航点（线段起点/转向垫中心，距离 0.15~1.0m，整段解析覆盖且锚点余量不少于 0.15m，每个航点一次，10s 上限，逐帧确认仍在允许区域），成功后续扫；回锚点也不可行时保持 `AUTO_CLEANING/PAUSE` 进行有限重试，当前位置仍在允许区域时不会上报 `1024`。起步保护期间 `[导航心跳]` 附加 `recover`、`recover_lat`、`recover_corr`、`hold_target`。

导航行驶中若航向异常持续多个控制周期，先原地重对当前航段；反复校准时可切换到目标实时方位角。航向校准总超时后，残余误差不超过 2° 时放行继续导航，超过 2° 时上报 2048 并转人工介入。门控超时、校准卡滞、边界撤退超时和实时方位角持续背离等情况转人工介入。边界传感器阻挡校准时，可按导航状态执行 GPS 撤退和重新对准。

**RTK 数据超时恢复**。`/wtrtk_data` 超过 10.0 秒未更新时，导航保持 `AUTO_CLEANING`、发布 `PAUSE/rtk_timeout` 并零速停车。断流达到 `wtrtk_data_restart_timeout_sec`（默认 60s）后，最多每 90s 自动调用一次 `/wtrtk/restart`，本次断流最多 3 次。数据恢复后不立即续跑，需连续至少 5 帧新鲜数据、帧间隔不超过 10s，且定位与定向均为 Fixed、GGA 有效、航向有效、位置样本可信，稳定 0.5s 后清除错误码 8、重建生成器，重新通过 AUTO 航向稳定门控，再恢复 `INITIAL_MOVE` 或 `WAYPOINT_MOVE`。恢复窗口内再次断流会清零计数并继续停车。

### 进仓 LOADING

手动 `l` 键、MQTT 指令和清扫结束自动进仓走同一流程：

1. **GPS 接近**。距进仓点超过 10 m 时拒绝进仓。先导航到进仓前置点，到点阈值 0.10 m。若车辆已在前置点 0.10 m 内（清扫结束自动进仓的情况），直接进入下一步。`loading_approach_distance_m:=0` 时不使用前置点。
2. **接近真实进仓点**。到达前置点后停车并重新对准，按进仓航向判断前进或后退，原地对准目标方位后直线行驶，距离小于 1.0 m 时再停车对准一次，0.03 m 内视为到点。前置点和真实进仓点两段共用 120 s 导航超时。
3. **航向校准与磁导航**。到点后转到配置的进仓航向，连续稳定后交给后退磁导航；GPS 接近阶段满足距离、后退航向和连续中心磁条样本时可提前接管。超时或背离时停车并上报 32。

## 步科滚刷

电机 ID 1、2 使用 AIMotor，ID 3、4 默认使用步科 iSMK，两种协议共用同一 CAN 接口和接收线程。混合协议下，`rtk_nav` 经 `/rtk/motion_command` 在同一带时间戳的消息中发布轮速和滚刷指令；全 AIMotor 配置使用兼容话题 `/rtk/motor_speed`。

| 滚刷指令 | 使用场景 | 步科执行 |
| --- | --- | --- |
| `RUN` | `#start` 标记航点完成校准并推进后，清扫区间内收到有效运动指令 | 按需使能，实时回读 `6041` 确认全部已配置滚刷使能后才发送非零目标转速 |
| `HOLD_ZERO` | 清扫区间内暂时零速，例如可以自动恢复的 RTK 暂停 | 按减速斜坡降到零，保持当前使能状态，恢复时可直接下发转速 |
| `DISABLE` | 清扫开始前、到达 `#stop` 标记后、返仓、结束或人工介入暂停 | 正常流程先送零速，确认停稳后失能。停稳超时或回读失败转故障失能 |

键盘 `z` 和正常关闭服务沿用先减速再失能的流程。故障和异常退出使用紧急失能。步科在速度模式 `6060:00=3` 下应用 `6083:00`、`6084:00` 的加减速。设置方向时先发零速和 `6040:00=0x0006`，实时读取 `6041` 确认失能，再写入并回读 `607E:00`。`+1` 写入 `0`，`-1` 写入 `1`。步科转向由 `kinco_motor_direction_3/4` 配置。

### 边缘转向滚刷反向助力

路线文件头部的 `#@edge_turn_brush` 元数据用于按清扫区域控制边缘转向时的滚刷方向，由 YAML 区域配置 `edge_turn_brush: "reverse"` 生成。默认 `off`：航点终点边缘转向校准期间停刷。配置为 `reverse` 的区域，在校准需要转向且轮速非零时，已配置的滚刷按正常清扫转速的相反数运行，为斜坡转向提供助力；其他区域、停车帧、暂停和保护停车仍保持停刷，转向结束或车辆停止后恢复原行为。当前 `010-Silo-Slope` 对 `bridge-16-15-mid`、`bridge-16-15-end` 和 `15-94-143-92_start` 启用 `reverse`。

正常退出服务时，AIMotor 零速并保持使能，重启实时回读确认后可沿用使能状态。步科零速失能并停止节点保护请求。协议、方向配置和 CAN 反馈见[步科滚刷驱动](docs/kinco_brush_driver.md)。

## 关键参数

### 整机启动参数

表中默认值来自 `ros2 launch rtk_nav run.launch.py`，可用 `参数名:=值` 覆盖。

| 参数 | Launch 默认值 | 用途 |
| --- | --- | --- |
| `motor_auto_enable` | `true` | 启动零速初始化后进入 `ENABLE` |
| `enable_brush_test` | `false` | 手动滚刷测试开关，步科测试目标转速为输出轴 100 r/min |
| `auto_cleaning_finish_to_loading` | `false` | 清扫结束停在 `HOLD`，设为 `true` 后进入 `LOADING` |
| `loading_approach_distance_m` | `2.0` | 进仓前置点距离，单位 m。同时传给 `rtk_nav`（清扫结束追加航点）和 `motor_control`（`LOADING` 先到前置点）；`0` 表示不使用 |
| `cleaning_low_battery_threshold` / `auto_cleaning_low_battery_threshold` | `90.0` / `15.0` | `START` 出仓最低电量与自动清扫运行中低电量阈值，单位 % |
| `enable_geofence` | `true` | 启用路线电子围栏校验与越界保护 |
| `enable_geofence_candidate_path_planning` | `true` | 校准后桥架限幅回线是否尝试候选补偿组合；候选在独立进程评估 |
| `enable_wtrtk_auto_restart` | `true` | 姿态持续漂移时自动重启 WTRTK；可用 `false` 关闭 |
| `wtrtk_auto_restart_drift_timeout_sec` | `30.0` | 姿态持续不收敛触发重启的时间，单位 s |
| `wtrtk_auto_restart_angle_limit_deg` | `30.0` | 姿态角异常阈值，单位 ° |
| `wtrtk_data_restart_timeout_sec` | `60.0` | RTK 数据连续断流达到该时间后调用 `/wtrtk/restart`，≤0 关闭 |
| `magnetic_test_loading_direct` | `true` | 允许 `LOADING` 直接进入后退磁导航测试流程 |
| `unloading_use_magnetic_navigation` | `true` | 出仓使用纵向磁条纠偏，同时需要 `enable_magnetic_navigation=true` |
| `unloading_forward_duration_sec` | `14.0` | 含磁条段及后续直行段的总前进时长，停车结算时间另计 |
| `brush_use_kinco` | `true` | 步科与 AIMotor 混合协议，设为 `false` 可使用全 AIMotor |
| `brush_motor_count` | `2` | 可配置 0、1 或 2 台，单刷使用 ID 3 |
| `aimotor_brush_direction_mode` | `same` | 仅用于 AIMotor 滚刷。设为 `opposite` 时对 ID 4 目标转速额外取反 |
| `kinco_motor_direction_3` / `kinco_motor_direction_4` | `-1` / `-1` | 各 ID 的驱动器方向极性 |
| `kinco_encoder_resolution` / `kinco_reduction_ratio` | `65536` / `10.0` | 编码器每转计数与减速比，按现场设备核对 |
| `kinco_acceleration_rps2` / `kinco_deceleration_rps2` | `100.0` / `10.0` | 电机轴加速与减速，单位 rps/s |
| `kinco_brush_speed_rpm` | `110.0` | 滚刷输出轴速度上限，单位 r/min |
| `kinco_peak_current_a` | `47.9` | 驱动器电流反馈换算用的峰值电流参数，单位 A |
| `kinco_guard_time_ms` / `kinco_guard_life_factor` | `100` / `5` | 节点保护请求间隔 100 ms，超时倍数 5 |

### `rtk_nav` 运行时参数

以下参数已经注册动态回调，可在节点运行期间使用 `ros2 param set` 修改，成功后立即更新导航成员变量并记录 `[动态参数]` 日志：

```bash
ros2 param set /rtk_nav enable_calib_position_correction true
ros2 param set /rtk_nav enable_calib_slip_compensation false
ros2 param set /rtk_nav enable_geofence_candidate_path_planning false
ros2 param set /rtk_nav stanley_k_path 0.45
ros2 param set /rtk_nav rtk_correction_ratio 0.8
ros2 param set /rtk_nav post_calib_lateral_recovery_trigger_m 0.3
```

可动态调整的参数包括：

- 校准开关：`enable_calib_position_correction`、`enable_calib_slip_compensation`
- 围栏与安全：`enable_geofence`、`enable_geofence_candidate_path_planning`、`geofence_recovery_clearance_m`、`geofence_recovery_target_clearance_m`、`initial_move_suppression_distance_m`、`boundary_cycle_reset_distance_m`、`boundary_clearance_distance_m`、`enable_io_timeout_protection`
- 跟踪控制：`stanley_k_path`、`stanley_k_near_target`、`rtk_correction_ratio`、`rtk_max_correction`
- WTRTK 恢复：`enable_wtrtk_auto_restart`、`wtrtk_auto_restart_drift_timeout_sec`、`wtrtk_auto_restart_angle_limit_deg`
- WTRTK 断流自愈：`wtrtk_data_restart_timeout_sec`（默认 `60s`，≤0 关闭）
- 校准后回线：`post_calib_lateral_recovery_trigger_m`（保留区域元数据兼容，实际分层触发从 `0.35m` 起，放行门限 `0.50m`，可按区域覆盖）

数值参数必须是有限的非负数。`geofence_recovery_target_clearance_m` 不能小于
`geofence_recovery_clearance_m`。路径文件、进仓坐标、滚刷协议和电机参数仍在启动时设置，修改这些参数后应重启节点确认完整初始化。

`enable_geofence_candidate_path_planning=false` 只适合现场对照测试。它不会关闭电子围栏，也不会放行不安全的线段；需要中间候选点或限幅组合才能通过的恢复路径会保持停车并进入围栏恢复阻断流程。

候选路径规划期间导航保持零速，RTK 和 IO 回调继续运行。相同位置、航点和围栏版本的失败规划会复用阻断结果，车辆位置变化后才重新请求规划。

独立运行 `motor_control` 时，`brush_use_kinco` 默认 `false`。启用步科后，ID 3、4 的默认方向均为 `-1`，与 Launch 一致。

### 任务与保护阈值

| 项目 | 当前值 | 用途 |
| --- | --- | --- |
| 出仓最低电量 / 结算时间 | 90% / 2 s | 标准 `START` 出仓及转入 AUTO 前的结算 |
| 清扫低电量阈值 | 15% | 清扫中触发低电量保护 |
| RTK 航向门控 | 3 s ≤ 1°、5 s ≤ 1° | 双 Fixed 且 GGA 有效时采集；等待 600 s 超时转人工介入 |
| RTK 数据超时 / 恢复 | 10.0 s / ≥5 帧且稳定 0.5 s | 超时保持 AUTO 并零速；恢复要求帧间隔 ≤10.0 s、双 Fixed、GGA/航向有效、位置可信，再通过航向门控恢复原状态；断流 60s 后按 90s 冷却最多自动重启 3 次 |
| 航点确认 / 校准 | 0.10 m / 1° | 首点 5 个、普通点 3 个新可信样本，再做目标航向校准 |
| 定位跳变 / 恢复 | `实时速度 × min(样本间隔, 1 s) + 0.30 m` / 3 个新样本 | 限制车体中心定位位移，速度取 `/odom` 纵向速度，样本缺失或过期按 0 m/s；跳变后基于可信参考位置判定恢复 |
| 自动导航巡航速度 / 单轮硬上限 | 0.35 m/s（约 66.8 r/min）/ 0.40 m/s（约 76.4 r/min） | 轮半径 0.05 m，按 `2π × 0.05 / 60` 将轮速换算为 m/s；硬上限给差速纠偏留余量，手动控制最大仍为 0.35 m/s |
| Stanley 增益 / 横向误差限幅 | 路径 `0.45`、近点 `0.42`（距目标 1.3 m 内）/ 1.0 m | 横向循迹修正 |
| force_bearing 对准与背离保护 | 普通对准 25°、倒车恢复 8°、冷却 5 s、持续背离 0.5 m/10 帧 | 有进展时清零计数；无进展超过 3 次或持续背离时暂停并上报 128 |
| 校准后横向回线 | 默认硬触发 0.50 m，区域可覆盖；小滑移 ≤0.35 m 交给 Stanley，大滑移 ≥0.60 m 先分段校准；退出 ≤0.12 m 且连续 3 个可信样本，或 2.0 m/9 s 预算内 ≤0.50 m，或改善 ≥0.05 m 且 ≤0.60 m；反馈断流最多等待 10 s | 见“校准后起步与横向回线” |
| 电子围栏自动回边 | 安全余量 0.15 m、目标余量 0.80 m、最多 3 次、最长 90 s | 回到允许区域后连续 3 个可信样本确认；无需前进 1m，恢复后前进 1m 才重置次数预算 |
| 航向校准超时放行 | 残余误差 ≤2° | 超过时上报 2048 |
| 进仓前置点 / 到点阈值 | 2.0 m / 0.10 m；真实进仓点 0.03 m | 手动与自动进仓一致 |
| 混合协议指令有效期 | 2.0 s | 底盘拒绝过期的自动运动指令，断流超时锁存故障 8 并停车 |
| 步科正常失能等待 | 3 s，停稳阈值 1 r/min | 发零速后回读输出轴速度 |
| 运行电流保护 | 总电流 8 A、单刷 4 A，持续 5 s | 持续超限触发保护停机 |
| 自动充电门控 | `DISABLE`、原始磁导航 mask 0.5 s 内至少 6 位触发 | 请求待处理时防重入，请求间隔 30 s |

### 任务故障位

| 故障位 | 含义 | 触发条件与处理 |
| ---: | --- | --- |
| 1 | 电机故障 | AIMotor 或步科回报非零故障码；停车排查后重启重试 |
| 2 | 保留 | 激光数据超时当前不计入故障上报 |
| 4 | RTK 定位或定向非 Fixed，或 GGA 无效 | 自动导航中暂停，恢复双 Fixed 后自动继续；`START` 前不满足时拒绝出仓 |
| 8 | RTK 数据异常或导航轮速指令超时 | `/wtrtk_data` 超过 10 s 未更新、`angle_x/angle_y` 持续为 0 超过 10 s、运行中航向误差 >15° 持续 15 s，或导航轮速指令超过 2 s 未更新；检查 RTK 线路与数据是否恢复 |
| 16 | `START` 电量不足 | 电量低于出仓阈值（默认 90%）时拒绝出仓，充电后重试 |
| 32 | 进仓前置条件失败或流程超时 | GPS 无效、导航到进仓点超时（120 s）、航向对准超时（60 s）、角度调整/位置恢复超时或持续背离，停车转 HOLD；确认实时位置后重试 |
| 64 | AUTO 航向门控超时 | 600 s 内未满足 3 s/5 s 窗口航向波动 ≤1°，转 HOLD，人工确认航向漂移后重新下发 AUTO |
| 128 | 校准卡滞、脱困/回位失败、边界撤退、方位角兜底失败，或校准后回线内部重试耗尽/安全条件失败 | 可恢复的反馈断流、低速残留和首次回线失败不直接置 128；仅终态失败停车转 HOLD，检查后从当前航点续扫 |
| 256 | 持续过流 | 电池总电流 >8 A 或单个滚刷 >4 A 持续 5 s，停车转 HOLD，排查机械负载与线路 |
| 512 | 清扫中低电量 | 电量低于 15% 时转 HOLD；充电后或手动应急（DISABLE → RESUME → ENABLE → AUTO）可续扫，手动应急在任务 COMPLETED 后恢复 15% 保护 |
| 1024 | 围栏持续越界 | 停车锁存并有限次数自动回边；超时或次数耗尽后人工处理 |
| 2048 | 航向校准总超时且残余航向误差 >2° | ≤2° 时放行继续导航、不报警；>2° 时停车等待人工处理 |

## 批量生成清扫路径

`batch_generate_paths.py` —— 不依赖 ROS2 环境，直接读取 YAML 配置，调用路径规划核心函数生成清扫路径 TXT 文件，并汇总 00x 路线点位。

```bash
# 生成组件路线、full.txt 和公共围栏
python batch_generate_paths.py

# 输出目录: src/rtk_nav/rtk_nav/cleaning_path/
# 读取目录: src/rtk_nav/rtk_nav/config/
```

- 遍历 `config/` 下的路线配置，`*_template.yaml` 只作为模板，不参与生成
- 每个路线配置生成一个 `{配置名}.txt` 密集点路径文件
- 区域配置 `edge_turn_brush: "reverse"` 时，在 TXT 头部写入 `#@edge_turn_brush` 元数据；`off` 或未配置不写入
- 区域配置 `post_calib_lateral_recovery_trigger_m` 时，在 TXT 头部写入 `#@post_calib_lateral_recovery_trigger_m` 元数据；未配置区域使用运行时全局阈值
- 区域配置 `bridge_expansion_radius_m` / `bridge_turn_pad_radius_m` 时，仅放宽该区域桥架的围栏走廊和转向垫；未配置桥架继续使用全局 `0.3 m` / `0.45 m`
- 以 `0` 开头的三位数字配置（例如 `001`、`005-LargeWarehouse`、`010-Silo-Slope`）按数字和文件名排序，合并为 `cleaning_path/full.txt`；`full.yaml` 不参与点位汇总
- `full.txt` 保留各组件区域标记，点位序号重新连续编号，点位内容来自组件 TXT，不重新规划
- 批处理成功后刷新 `common_entry_area.fence.json`；公共区域几何仍由 `config/full.yaml` 独立维护
- 图片绘制已注释，需要时取消注释 `plot_multi_area_path` 和 matplotlib 导入即可

任一 00x 组件路线生成失败或 full 汇总失败时，不会替换旧的 `full.txt`；公共围栏写入也采用原子替换，刷新失败时保留旧围栏。两份文件分别更新，可用 `--skip-common-entry-area` 只生成路线与 full 汇总。

## 运行日志轨迹与围栏可视化

`tools/plot_nav_log.py` —— 从运行日志生成交互式 HTML，显示路线航点、电子围栏、实车轨迹、PAUSE 和故障点；不需要 ROS2、SVG 底图或标定。现场拉取日志后可直接使用一键脚本，详见[运行日志轨迹与故障点预览教程](docs/nav_log_preview_tutorial.md)。

```bat
:: 双击默认读取 rtklog 最近 7 天；也可把日志文件拖到脚本上
启动运行日志预览.bat D:\logs\run20261206.log
```

命令行等价写法：

```bash
python tools/plot_nav_log.py --log D:\logs\run20261206.log --output tools/nav_preview/nav_track.html
```

脚本会启动本地服务并打开 `http://localhost:8767/tools/nav_preview/nav_track.html`。

- `--log` 支持一个或多个日志；不传时自动选择 `rtklog/run*.log` 中日期最新的 7 天内文件
- 默认输出 `tools/nav_preview/nav_track.html`，使用 UTM 米制坐标，只显示轨迹、期望路线和围栏，不加载底图
- 页面按日期和路线生成筛选复选框，支持全选/清空；轨迹、PAUSE、1024/越界点和路线几何随筛选同步显示
- 路线标识取自日志的状态快照 `route=`、路径切换指令和“成功加载路径文件”；每条路线独立配色，完整轨迹（含心跳采样）为深色实线，期望路线为彩色虚线，PAUSE 以编号标记显示
- 路线和围栏优先按日志中的实际路径解析，找不到时回退到 `cleaning_path/{route_id}.txt` 和 `.fence.json`；缺少文件的路线仍保留轨迹和筛选项
- 只有单条路线时可用 `--fence` / `--route` 显式覆盖；多路线时按日志自动识别
- PAUSE 按连续停车片段分日志合并，标记进入位置、原因和持续时长，编号在全部日志中连续；支持关键词搜索和按原因筛选
- 同时标记 1024 越界点和“新可信定位在允许区域外”的样本
- 地图最大缩放 12 级；手机宽度 ≤`760px` 时地图全屏、侧栏默认收起，点右上角 `☰` 展开
- 页面使用 Leaflet CDN（`unpkg.com`）加载地图库，轨迹数据内嵌在 HTML 中

### 更新公共首点接入围栏

公共首点接入围栏由 `full.yaml` 的现有稠密规划器几何生成。批处理会在 full 汇总完成后立即刷新；`rtk_nav` 启动和切换路线
时会自动检查 `full.yaml` 的修改时间。配置比围栏文件更新，或围栏文件不存在时，
节点会先原子生成默认围栏，再加载电子围栏。生成失败会拒绝加载围栏并锁定自动导航。
显式设置 `geofence_entry_area_path` 时继续使用指定文件，不会自动覆盖。

需要立即手动刷新时，在仓库根目录执行：

```bash
python3 src/rtk_nav/rtk_nav/generate_common_entry_area.py
```

脚本默认更新 `src/rtk_nav/rtk_nav/cleaning_path/common_entry_area.fence.json`。
手动刷新和节点自动刷新使用同一套生成逻辑。
也可以显式指定输入和输出路径：

```bash
python3 src/rtk_nav/rtk_nav/generate_common_entry_area.py \
  --config src/rtk_nav/rtk_nav/config/full.yaml \
  --output src/rtk_nav/rtk_nav/cleaning_path/common_entry_area.fence.json
```

ROS2 工作区构建后，也可以使用：

```bash
ros2 run rtk_nav generate_common_entry_area
```

打开 RTK 图纸预览时，`start_rtk_preview.bat` 会先运行 `batch_generate_paths.py`，再生成或打开预览页面，避免页面和路线围栏使用不同一轮数据。
