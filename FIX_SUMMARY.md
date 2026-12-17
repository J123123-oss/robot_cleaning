# 项目变更汇总

按日期记录已提交的功能、修复与现场配置。最新条目放在前面。每次更新写明影响范围、行为变化与实际验证结果。对已提交的工作可附 Git 短哈希。

## 2026-12-17

- **GGA 断流停车阈值由 0.5 秒放宽到 5.0 秒**：`RTK_MOTION_MAX_GGA_AGE_SEC` 改为 `5.0`，`_rtk_motion_stale()` 在 GGA 未更新不超过 5 秒时按上次可信定位继续行驶，超过 5 秒才持续停车，以此容忍 1 Hz 定位输出间隔导致的频繁急停。接收机重启（`_wtrtk_restart_in_progress`）仍立即停车，解除闭锁的复核条件（可信样本、双 Fixed、航向稳定、`_position_trusted_time` 新鲜）全部不变，10 秒断流故障上报也未改动。验证：`test_wtrtk_auto_restart.py` 边界用例同步改为 5.0 秒，与 `test_navigation_position_safety.py` 合计 55 项通过。未实车验证。

- **MQTT 状态上报移除 `rtk_point_seq` 字段**：`motor_control.py` 的 `publish_state()` 不再把内部 RTK 采点序号写入 `robot_state`（该行已注释），采点序号计算与 `rtk_points.md` 记录逻辑不变，仅 MQTT 载荷少一个键；状态日志摘要读到缺失值时显示 `#-`。验证：`test_motor_current_payload.py` 6 项通过。

- **桥架投影回线选向失败补报故障码 128**：`waypoint_recovery_bridge_turn_blocked` 原先只写 `pause_reason` 并切 PAUSE，未置任何错误位，底盘 `err` 一直是 0，上位机只能从 MQTT 的 `nav_status`/`rtk_pause_reason` 看出 `HOLD/PAUSE(waypoint_recovery_bridge_turn_blocked)`。同族人工介入暂停（`waypoint_recovery_diverge`、`boundary_cycle_exhausted`、校准卡滞/回位失败）都会置 128 或 2048，该分支属遗漏。现在 `_pause_waypoint_recovery_turn_blocked()` 在写暂停原因后调用 `set_rtk_error_bits(ERROR_CALIB_TIMEOUT)`；人工恢复经 `_prepare_waypoint_move_resume()` 的 `clear_rtk_error_bits(ERROR_CALIB_FAULT_MASK)` 统一清位，`skip_to_area` 原有清位路径同样生效，恢复正常后不残留。验证：新增 `test_bridge_turn_blocked_pause_reports_calibration_error_128` 契约用例，`test_nav_pause_protocol_contract.py` 20 项通过；`test_navigation_completion.py`、`test_heading_recovery_gate_contract.py`、`test_segment_direction_recovery.py`、`test_stanley_reverse_lateral.py` 61 项通过。已随 `6e31acb` 部署到 forlinxfrp：`bbe1db8..6e31acb` 增量 bundle 快进合并、`colcon build --symlink-install --packages-select rtk_nav` 8.64s 成功，`motor_start` 16:49 重启后节点正常启动（默认路线 001-3Bay-E-E 加载、围栏合并、停在坞内 DISABLE/充电 4.06A、`err=0`）。重启前上一轮 006-test 已于 16:48 自行清扫完成并进仓，未中断任务。128 位待下次触发该暂停时现场确认。
- **倒车时 Stanley 航向项与运动方向同步取反**：现场 `009-3Bay-N` 航点 96→97（`bridge-9-4-mid_stop`，路径方向 `-92.8°`、`BACKWARD`）在 10 秒内连续两次报“航向异常持续5帧”（`hdg_err` 从 `+3.54°` 涨到 `+18.0°`），每次原地对正到 `0.8°` 后又重新放大。原因是 `stanley_steering_control` 只在倒车时对横向误差取反，而 `map_stanley_wheel_speeds` 又把左右轮速整体取反（左右轮对称安装，整体取反等于翻转偏航响应），两项叠加后航向项在倒车时变成正反馈。现在航向项一并按运动方向取反（`BACKWARD` 时 `heading_term = +heading_error`），与横向项、轮速映射保持同一约定，前进行为不变。验证：新增 `test_reverse_stanley_reverses_heading_correction_sign`，`test_stanley_reverse_lateral.py` 3 项通过；`test_segment_direction_recovery.py`、`test_slope_heading_recovery.py`、`test_waypoint_slip_recovery.py` 56 项通过；`test_waypoint_tracking_recovery.py` 33 项既有失败、56 项通过，与改动前一致（含两条 `bridge_entry_reverse_*` 旧断言失败，已在 `e3a22f7` 复现）。已随 `d249484` 部署到 forlinxfrp：以 `e1f9b4e..d249484` 增量 bundle 经远端 `transfer/` 快进合并，`colcon build --symlink-install --packages-select rtk_nav` 8.24s 成功，`motor_start` 16:36 重启后节点正常起来（`RTKNav` 复位到 IDLE、AUTO 航向门控正常）。重启后按 `.rtk_nav_progress.json` 恢复到航点 43，现场复现原 `waypoint_recovery_bridge_turn_blocked`（桥架入口倒退段投影回线方向无法确定），已切 HOLD 等待人工确认，与本次改动无关。部署后实车验证：16:38 人工确认放行后 `006-test` 从航点 43 续跑，其中**航点 43 本身就是倒车段**（`bridge-8-6_stop`，`path_dir=+117.5°`、`imu≈-62°`、头-路径差≈180°，倒车约 5m），心跳样本 `hdg_err=-0.5°/-2.4°`、`lat_err=+0.224→-0.073m`，该时间窗内“航向异常持续5帧”出现 0 次；对比修复前同族倒车段（`009-3Bay-N` 航点 97：`+1.6/-7.1/+3.5/+0.3/-3.0°`，并触发两次 15° 重新对正）。判断进退不能看心跳 `cmd`，它是 `stanley_steering_control` 映射前的控制器量，须用 `|path_dir-imu|≈180°` 判定。16:49 再次重启后车辆已在坞内，启动即判进仓完成转 `DISABLE` 充电，无导航运动。仍待验证：`009-3Bay-N` 96→97 约 12m 的倒车段（原始故障路段）部署后尚未复跑，且本次倒车样本仅 2 个（心跳 10s 一次）。

- **关闭实时跟随后立即结束 MQTT 订阅**：`tools/serve_nav_preview.py` 为每条 SSE 会话增加守护线程，每 0.5 秒检查浏览器套接字是否可读且无数据，确认断开后杀掉本轮 SSH 跟随进程；`nav_track.html` 在 `pagehide` 时主动关闭 EventSource。此前只在写 SSE 失败时才发现断开，实测关页面后本地 `ssh` 与机器人端 `python3 -u -` 进程仍存活数分钟，机器人蜂窝下行持续收到 2 Hz 状态（约 1.7 KB/s、6 MB/h）。修复后注入客户端断开，1 秒内本地 SSH 消失，机器人端跟随进程同步退出；`tools` 下 15 项测试通过（含 socketpair 断连用例）。注意机器人自身的 2 Hz 上行与是否有人观看无关，仍按 ENABLE 状态持续发布。

- **实时跟随改为由 MQTT 状态直接出点**：`tools/serve_nav_preview.py` 新增 `live_events()` 统一分发跟随进程的 JSON 行，`message` 事件走 `mqtt_coordinates()` 转成路线切换、UTM 定位和车头航向，其余事件仍作为 `status` 推给页面。此前后端把所有带 `event` 的行都当状态转发，`message` 事件绕过了坐标转换，页面只看到“MQTT主题已订阅，等待状态消息…”。现场复测：机器人 `/robot_state` 稳定 2 Hz，Broker 端 8 秒收到 13 条 `robot/QUWO_Fuyu/status`，本地 8767 服务的 SSE 依次给出 `starting → configuration_loaded → connection → subscription → route/sample` 批次（含 `imu_yaw`）；浏览器勾选“实时跟随（MQTT）”后红色车头指针随定位移动，角度标签由 4.1° 连续更新到 7.7°。新增 `test_mqtt_message_event_becomes_live_map_points` 回归用例，`tools` 下 14 项测试通过。

- **轨迹预览实时层改用 MQTT 状态**：实时跟随通过既有 SSH 会话在机器人端读取 `/mqtt` 的连接参数，只订阅 `robot/QUWO_Fuyu/status` 并把每条状态转成地图定位、路线切换和车头航向；参数改为单次 `ros2 param dump`，避免连续启动 5 次 ROS CLI。历史轨迹继续读取本地 log，日志频率不变。现场发现旧 8767 服务仍从 log SSE 取点，重启后新后端已连接 Broker 且订阅成功；但观察 8 秒没有收到 MQTT 消息。机器人 `/robot_state` ROS 话题约 2 Hz，定位解析单测通过，当前阻塞在 MQTT 发布/投递链路，未确认现场消息端到端到达。

- 保持机器人日志频率不变，Windows SSH 跟随程序由 1.5 秒休眠改为每 0.05 秒检查日志追加，同时每行增量转发；浏览器收到有效批次先绘制，再后台保存游标用于刷新续接。新增低延迟和日志半行完整性测试，跟随和预览相关测试 10 项通过。

- 回线触发默认值调整为 0.45 m，路径批量生成器为各区域写入该默认值；已有区域 0.6 m 覆盖保留，历史 0.5 m 覆盖同步调整为 0.45 m。Python 语法及差异格式检查通过，尚未现场验证。

- AIMotor 近点恢复优先复用入段方向或由前置航点重算，缺少有效航段时才使用近点指定航向。最终校准跳过回位前按下一航段横偏和投影回线同一阈值复核，保留原有定位、IO 和围栏限制。离线航段与校准两组 34 项通过，跨套件定向 22 项通过（含重叠用例），包含 009 路线航点 32 和跨文件首点。未实车验证。

- 航点 32 恢复越过目标截面后立即停车，停稳并取得新可信定位后重选进退方向，每段最多追加两次，沿用原 90 秒预算。分段转向后重建投影基准，保留退偏、围栏和到点确认保护。定向离线测试 19 项通过，010 路线一项直连预期失败，在 8fbec46 同样复现。尚未实车验证恢复动作。

- 运行日志预览的实时跟随改用玫红箭头，随地图每级缩放增减 4 像素，限制在 24 至 56 像素，事件引线同步调整，中心白点标出定位坐标，箭头和侧栏角度使用底盘 yaw 或导航 imu。缺少航向的旧记录显示圆点，实时 PAUSE 编号和 1024 标签用引线避让。离线验证通过 tools 下 11 项测试，浏览器验证了 13 个缩放级别的尺寸与中心对齐、转向、图层切换及刷新续读。全仓 pytest 因缺少 rclpy 和 ament 依赖出现 11 个收集错误。已在本机 8767 服务用 SSH 日志验证 009-3Bay-N 的 112 个航点、围栏和实时指针，刷新后恢复 290 条定位及航向。未改动机器人控制程序。

- AIMotor 按序迁移测试分支 b8ab2e5、9df29d6、b6d12c2、bd02c4e、606b771、1fd321b、82fb967。覆盖屋脊脱困、校准计时、区域回线阈值、恢复段方向、围栏重试与人工续扫、回边心跳。保留普通航段 0.15 m 越点停车和 GGA 断流保护。离线定向回归 249 项通过、1 项失败，0.30 m 横偏要求进入校准后方位保持的旧断言在测试分支 db1b3fa 同样失败。两个节点语法检查通过，未做实车验证。同步前远端已将 cdf86e1 备份至 backup/AIMotor-20261217-cdf86e1 并校验完整 bundle。

- AIMotor 定位断流停车保护。AUTO 下原始 GGA 超过 0.5 秒未刷新或 WTRTK 重启时持续下发零轮速，保留原有 10 秒数据超时故障上报。恢复前重新检查可信双 Fixed 和航向稳定窗口，原暂停、围栏与 IO 检查继续生效。离线断流、重启恢复与双轮速接口 3 项新增测试通过，未做实车验证。

- 普通航段纵向越点停车门限统一使用 WAYPOINT_OVERSHOOT_STOP_M = 0.15 m。普通航段改用可信新样本的纵向投影距离，恢复阶段保留连续背离判定。专项 4 项通过，航点恢复测试 28 通过、62 失败，失败数量与修改前相同。尚未实车验证。

## 2026-12-16 航向重新校准后误报超时

- RTK 导航进入航向重新校准和校准成功返回行驶时清除旧航向异常计时、计数及超时标记，避免校准和脱困耗时引发 heading_timeout 误报故障 8。保留行驶超时阈值和 MQTT 上报协议。
- 离线运行 6 个相关测试文件，同一组 186 项用例对照 b8ab2e5 的导航源码，修复前 150 通过、36 失败，修复后 152 通过、34 失败。两项新增回归通过，其余失败集合不变。未实车验证。

## 2026-12-16 屋脊转向卡滞复核与脱困计时

- RTK 航向校准中，轮速角速度达到 0.08 rad/s 仅延长一次 3 秒观察。两窗口累计沿期望方向进展不足 2° 时按疑似空转停车复核，保留近目标放行。窗口到期及脱困期间 WTRTK 超过 0.5 秒未更新按质量中断处理。
- 35 秒预算从首次卡滞开始，重复尝试不续期。记录转向进展、轮速和直行净位移。连续两次直行净位移不足 0.10 m 时结束本轮，沿用校准失败处理。
- 离线验证通过 Python 编译及差异检查。屋脊与校准相关测试 63 通过、8 失败，失败均为滑移补偿测试，基线 ad0fc3f 同样复现。未实车验证，直行位移阈值待现场标定。

## 2026-12-16

- Windows 日志预览统一通过 8767 提供静态页面与实时跟随，支持局域网 HTTP 会话恢复。已通过启动脚本验证远端路线与日志流。

- 实时跟随启用后切换到远端数据，暂停本地筛选和历史图层。通过 SSH 加载当前路线航点和围栏，显示导航及底盘心跳、PAUSE、1024 与越界标记。实际读取 009-test 的 47 个远端航点和围栏，并用模拟事件验证地图标记和切回本地视图。5 项预览及续读测试通过。

- 实时轨迹预览在同一标签页刷新时恢复已显示定位点和跟随开关，从已保存的日志字节位置继续接收。浏览器模拟增量日志验证了跟随中刷新续读和暂停时刷新回显，5 项预览及续读测试通过。

- 本地轨迹预览新增实时跟随开关。运行 `python tools/serve_nav_preview.py --port 8767` 后，页面通过本地服务和 SSH 读取 forlinxfrp 新增定位，按 1.5 秒轮询，按文件名和字节偏移续读。已验证远端日志读取、浏览器绘点、分卷和跨日续读，5 项测试通过。

- **`bridge-15-16-mid_stop` 围栏放宽改为按连接段配置（010 与 010-test 同步）**：`010-Silo-Slope.yaml` 把该区域级 `bridge_expansion_radius_m` / `bridge_turn_pad_radius_m` 0.6 改为 `bridge_connector_fence_overrides` 下的 `bridge-15-16-mid_stop_to_bridge-15-16-end` 0.6 m；`010-test.yaml` 做同样调整，并按 `010-Silo-Slope.yaml` 把 `bridge-16-15-mid_start` 的区域级 0.6 也改为连接段覆盖 `bridge-16-15-mid_start_to_bridge-16-15-end`。区域自身退回默认 0.3 m 走廊、0.45 m 转向垫，只有进入下一区域的连接段放宽，避免整片区域围栏过宽。重跑 `batch_generate_paths.py` 后 `010-Silo-Slope.fence.json` 与 `010-test.fence.json` 中两段连接走廊及转向垫为 0.6 m，对应区域桥架为 0.3 m / 0.45 m，`010-Silo-Slope.txt`、`010-test.txt` 点位不变；`011-Silo.yaml` 未改动。验证：YAML 解析通过，围栏 JSON 逐桥架半径核验一致；未实车验证。

## 2026-12-15 回边阶段改为导航心跳显示

- MQTT 状态移除 recovery_phase，保留 recovery_count 和 recovery_limit。内部 ROS 状态协议不变。
- 普通循迹心跳无回边阶段时显示 recovery_phase=-。回边期间单独按 10 秒周期记录实际阶段和航点，保持 GEOFENCE_RECOVERY 状态。
- 本地两节点语法检查通过，状态组包、围栏锁存及恢复行为测试 75 项通过。未实车验证。

## 2026-12-15 电子围栏回边与人工续扫

- 导航与底盘在真实越界后的等待、受限回边和重试期间保持 AUTO_CLEANING / GEOFENCE_RECOVERY。统一三次尝试和 90 秒总时限，耗尽后 HOLD / PAUSE。停稳等待超时和方向阻断共用尝试次数，人工接管和危险条件优先停车。
- 移除内部 HOLD 自动重入请求。底盘接受人工从 HOLD 切回 AUTO 时发送带序号的事件，状态同步不再重置预算。保留 1024 和原航点，校准回线终态也支持一次人工 AUTO。
- Ubuntu Jazzy 虚拟机首轮已构建 custom_msgs、motor_control、rtk_nav。对照 f448dd1 修正废弃字段断言与底盘测试替身，补测两种回调顺序、MQTT 重复 AUTO 和内部切换。虚拟机 606b771 定向 241 项通过。模拟航点 34 连续三次停稳等待超时，50 轮重复状态不解锁，一次人工 AUTO 后模拟安全区连续三帧确认，恢复原航点。导航扩展回归与 f448dd1 相同的 113 项失败。底盘扩展回归发现普通控制指令参数和精简状态对象兼容问题，已修复，本地三组底盘用例 81 项通过，3 项失败与基线一致。未实车验证。

## 2026-12-13

- **更新本地轨迹预览的内嵌数据**：日志覆盖至 12 月 12 日 17:04:32，页面包含 12,240 个轨迹样本、250 条 PAUSE 记录及 1,494 个路线航点。已解析内嵌 JSON 并核对各项统计。

- **仅放宽 bridge-16-15 两端之间的自动连接围栏**：新增按连接段 ID 指定桥架走廊与转向垫半径的配置，`010-Silo-Slope.yaml` 只将 `bridge-16-15-mid_start_to_bridge-16-15-end` 设为 0.6 m。`batch_generate_paths.py` 与 ROS 路径规划器均读取该配置，其他自动连接和端点关联走廊继续使用默认半径。重新运行批量脚本后，`010-Silo-Slope.fence.json` 中目标段为 0.6 m，附近其他桥架走廊为 0.3 m、转向垫为 0.45 m。验证：Python 编译、YAML 解析通过，批量生成 16/16 成功，生成围栏 JSON 核验通过；未实车验证。

- **修复应用时间筛选后期望轨迹和围栏消失**：轨迹预览将运行时段应用到实际轨迹和运行事件，期望轨迹、航点编号和围栏按勾选路线显示。PAUSE 列表与地图标记共用时间数据，结束时间包含所选秒内的样本。Playwright 验证默认时段、缩短时段、空时段及五个图层的反复开关。预览脚本的 4 项测试和 Python 编译检查通过。

## 2026-12-12

- **桥架与清扫区回线、倒车越点和围栏停车**（RTK 导航）
  - 复核 16:00–17:05 的 010-test 日志。航点 10 倒车从 0.99 m 接近至 0.29 m 后报背离，航点 34 的倒车目标航向从 65.9° 切到 -10.8°。原流程混用了临时目标与原航点，普通航向控制和恢复轮速会互相覆盖。切点清除桥架直行起算信息，避免跨航点出现 -13.24 m。
  - 保留现有路线、围栏、区域触发配置和校准后起步宽限。围栏开启时连续两帧超限先停稳，选择 1 m 内的原航段接入点，额外检查 ±8° 两条射线。投影线过于贴边时只接受同样通过覆盖检查且有目标余量的近端原航点。无可行路线停车。
  - 越点、低余量及投影回线共用独立运动段。选择较小转角的前进或倒车，单段转向最多 45°，停车后重测。以有符号投影监测越点和退偏，接入点停稳并连续三个新双 Fixed 样本确认后恢复原航段。人工处理后的越点判据改用米制距离。修复低余量直行轮速符号及打滑前视经纬度顺序。
  - 可信越界样本在定位回调立即停车，保留原锁存计数。两种底盘输出前检查恢复及倒车下一周期车心轨迹。已锁存回边从区外起步时只允许朝核验目标接近，进入后再次越界中止，横向滑移不能代替向目标的有效位移。
  - 离线验证分批通过 283 项相关测试和 19 项定向测试。以日志位置、010-test 路线和围栏做理想无滑移步进，航点 22、28、34 大偏移样本到接入点距离降到 0.10 m 以内。开发期间导航套件（排除三个 ament 检查）934 通过、113 失败、4 跳过，其中 112 个失败在原提交复现，另一个旧源码断言已改为长短段行为测试并复测通过。后续只重跑相关测试。未部署、未实车验证，前视不含制动距离或车身扫掠范围。

- **本地轨迹预览支持按运行时段筛选**：`tools/plot_nav_log.py` 为完整轨迹、PAUSE、越界点和 1024 故障点补充时间字段，并在 `nav_track.html` 增加起止时间控件。默认时间范围覆盖当前全部数据，应用较窄时间段后仅显示该时段的运行轨迹与事件，期望路线作为静态参考继续叠加。同步重新生成 `tools/nav_preview/nav_track.html`，更新日志标题和内嵌轨迹数据。验证：脚本 `py_compile` 通过，`git diff --check` 通过，Playwright 默认样本数 10514，缩短到最近 30 分钟后为 907；pytest 未运行通过，环境的 pytest cache 路径配置报错，未部署。

- **修复航向校准垂直残差导致的生成器停滞**：当分段航向校准已达到 `≤1°`，且剩余位置偏差主要垂直于当前航向、无法通过沿航向平移继续改善时，校准现在直接清除校准故障并返回成功，把残差交给后续航段处理。保留正常的分段转向流程，不改变航点换向目标；避免持续打印“留待后续航段处理”后重复初始化转向、最终超时上报 `2048`。新增校准垂直残差退出契约测试。验证：新增测试与校准超时测试共 10 项通过，`rtk_nav.py` 编译通过，`git diff --check` 通过；未部署、未实车验证。

- **005/009 边距调整并新增 001-test、005-test、009-test 稀疏测试路线**：`005-LargeWarehouse.yaml` 把 `bridge-4-6-end` 的 `edge_distance_lat` 由 `[0, -1.0]` 改为 `[0, -7.5]`，并给反向段 `bridge-6-4-mid_stop` 补 `[-1.0, 0]`；`009-3Bay-N.yaml` 的 `edge_distance_lat` 由标量 `0.5` 改为 `[0.0, 0.5]`。新增三条测试配置：`001-test.yaml`（`001-3Bay-E-E` 蓝本，`interval` 25.0）、`005-test.yaml`（`005-LargeWarehouse` 蓝本，`interval` 10.0）、`009-test.yaml`（`009-3Bay-N` 蓝本，`interval` 10.0，去掉 `reverse_end_point`）。重跑 `batch_generate_paths.py` 16/16 成功：`005-LargeWarehouse.txt` 与 `009-3Bay-N.txt` 点数不变（108 / 112，端点按新边距移动），新增 `001-test.txt`（11 点）、`005-test.txt`（48 点）、`009-test.txt`（47 点），`full.txt` 由 1399 增至 **1505 点**（16 个组件汇总，测试路线与对应主路线各出现一次）。未编译、未实车验证。

- **清扫完成默认自动进入 LOADING**：`rtk_nav`、`motor_control` 和 `run.launch.py` 的 `auto_cleaning_finish_to_loading` 默认值统一改为 `true`。清扫任务通过 `START` 或 `AUTO_CLEANING` 完成后默认进入进仓流程，测试清扫并保持 `HOLD` 时显式设置为 `false`。

- **修正 ROS 2 launch UTF-8 补丁未注入实际入口**：远端核对发现 `PYTHONPATH` 已包含 `tools`，但 `ros2` 入口未可靠执行 `sitecustomize`，`execute_local.py` 仍按块 `errors='replace'` 解码。新增 `ros2_utf8_wrapper.py`，显式安装增量解码补丁后再运行官方 ROS 2 CLI；`motor_start.sh` 改用该 wrapper，避免继续产生跨块中文乱码。仅本地修复，未部署、未重启。

- **修复 `waypoint_recovery_diverge` 人工恢复的目标点前后分流**：人工确认恢复时，当前位置投影仍在当前目标点之前，重建上一航点到当前目标航点的 Stanley 航段基准并保留进入跟踪；投影已超过目标点时不再直接套用原航段方向，而是标记越点恢复，交给现有前进/倒车选择、围栏和 IO 保护流程。新增恢复投影与分流契约测试。验证：新增恢复测试、`test_post_calib_lateral_recovery.py`、`test_stanley_reverse_lateral.py` 共 68 项通过，`rtk_nav.py` 编译通过，`git diff --check` 通过；未部署、未实车验证。

- **新增 `010-test` 稀疏测试路线并重跑批量生成**：以 `010-Silo-Slope.yaml` 为蓝本新建 `config/010-test.yaml`，仅把 `default.interval` 由 `0.9` 改为 `10.0`，其余桥架、边距、回线与转向滚刷配置保持一致，生成 `010-test.txt`（**44 点**）与 `010-test.fence.json`。因文件名匹配 `0\d{2}` 组件规则，它同时作为第 13 个组件并入 `full.txt`：`full.txt` 由 1355 增至 **1399 点**，010 段在汇总路线中出现两次。同时本次重跑把 `010-Silo-Slope.txt` 的手工裁剪（110 点、从航点 7 开始）覆盖回 batch 产物 **116 点**，`bridge-1-2`、`bridge-2-16-149-148-mid`、`bridge-2-16-128-129-end` 起始段重新生成。13/13 路线生成成功。未编译、未实车验证。

- **桥架近点回线统一交接判据并增加回线滞回**：桥架航点 99→100 在航向校准后残留约 0.57m 横向误差时，近点分支仍使用 0.55m 独立失败门限，导致回线尚未产生有效位移就进入 `post_calib_lateral_recovery_failed` 并锁存 128。现在近点回线统一复用 `POST_CALIB_HANDOFF_MAX_LATERAL_M=0.60m` 交接判据，误差不超过 0.60m 时交给 Stanley，超过 0.60m 才失败；保留航点交接滞回，交接后的残差未额外恶化 0.05m 时不重新触发回线。新增 `0.566m` 可交接与 `0.61m` 进入暂停的回归测试。验证：`test_post_calib_lateral_recovery.py`、`test_stanley_reverse_lateral.py` 共 65 项通过，`rtk_nav.py` 编译通过，`git diff --check` 通过；未部署、未实车验证。

- **修复 ROS 2 launch 增量 UTF-8 解码乱码**：新增 `tools/ros2_launch_utf8.py`，通过 `sitecustomize.py` 在本地启动时为 ROS 2 `ExecuteLocal` 的 stdout/stderr 分别安装增量 UTF-8 解码器，跨输出块保留未完成的多字节字符；进程结束时刷新尾部。`motor_start.sh` 仅增加本地 `tools` 到 `PYTHONPATH`，不修改远端 `/opt/ros` 文件。新增分块中文解码回归测试。验证：2 项增量解码测试、WTRTK 日志测试共 8 项通过，Python 编译通过；Windows 本地未执行 Bash 语法检查，未部署、未重启、未实车验证。

- **`010-Silo-Slope.txt` 手工裁剪起点，从 `bridge-2-16-128-129-end` 附近开始**：现场把前 6 个航点（`bridge-1-2` 3 点、`bridge-2-16-149-148-mid` 2 点、`bridge-2-16-128-129-end` 1 点）删除，路线由 116 点变为 **110 点**，序号从 7 开始、其余点位与区域注释不变，三条 `#@` 元数据保持原样。该文件是手工裁剪结果，**不是 `batch_generate_paths.py` 的产物**，后续重跑 batch 会覆盖回 116 点。未编译、未实车验证。

- **`bridge-16-15-mid_start` 桥架围栏与转向垫放宽到 0.6m**：`010-Silo-Slope.yaml` 给该门架段加 `bridge_expansion_radius_m: 0.6`、`bridge_turn_pad_radius_m: 0.6`，与相邻 `bridge-16-15-end`、`bridge-15-16-mid_stop` 一致，给窄走廊内的转向和回边留出余量。重跑 `batch_generate_paths.py` 12/12 成功：`010-Silo-Slope.txt` 与 `full.txt` 点位不变（116 / 1355 点），仅 `010-Silo-Slope.fence.json` 中该桥架 `radius/pad` 变为 0.6。未编译、未部署、未实车验证。

- **优化本地轨迹预览筛选响应**：`tools/nav_preview/nav_track.html` 与其生成器 `tools/plot_nav_log.py` 的图层筛选由“清空后重建全部 Leaflet 图层”改为增量增删；图层总开关改用独立 Leaflet pane 的 `display` 切换，避免重新挂载带永久航点标签的上千个对象。页面选项卡/图层勾选不再长时间阻塞主线程。验证：本地静态服务器加载页面无脚本错误（仅缺少 favicon 的 404），Playwright 实测图层开关约 0–1.1ms，路线筛选约 1.1ms；未部署。

- **修复期望轨迹开关未隐藏航点编号**：性能优化将路线对象移入独立 pane，但 Leaflet 永久航点 tooltip 仍留在全局 pane，关闭期望轨迹后编号继续显示。将航点 tooltip 指定到路线 pane，现在线、航点和编号随同一开关显隐。验证：Playwright 确认 1231 个航点编号位于路线 pane，关闭时 pane 设为 `display:none`，重开恢复；开关耗时低于 2ms。

- **修复期望轨迹线条仍显示**：仅修改图层对象的 `options.pane` 不会迁移已经创建的 SVG，路线线条仍被 Leaflet 渲染到默认 `overlayPane`。现在在线、围栏、标记和航点创建时直接指定目标 pane，关闭期望轨迹后路线线条和编号一起隐藏。验证：Playwright 确认路线 pane 包含 1253 个路径、默认 overlay pane 为 0 个路线路径，开关状态切换正常。

## 2026-12-11

- **1024 回边确认不再要求前进 1m**：真实越界回边回到安全路线接入区后，连续 3 个新可信定位样本并满足安全余量即可完成本次恢复。自动恢复次数保护、路径安全检查、超时和异常锁存保持不变，适配清扫区域边界无法继续前进 1m 的场景。

- **可恢复回线残差交接 Stanley**：校准后回线超时或达到距离上限时，只要横向误差已进入 `0.50m` 放行门限且初始误差属于大滑移，允许直接交给 Stanley。此前要求残差相对初始值继续改善，导致 `+0.367m/+0.373m` 等可恢复回线进入 `post_calib_lateral_recovery_failed` 并锁存 128。新增回归测试覆盖门限内无继续改善的交接。

- **人工恢复补齐航点目标上下文**：回线终态人工确认后，若状态切换清空了 `target_waypoint`，恢复门控会因目标缺失持续 `blocked`。人工恢复现在按当前航点索引补回目标，并仅要求底盘保持 `HOLD`，不再要求停稳轮速反馈。

- **修复逆行 Stanley 最终轮速映射**：桥架入口选择 `BACKWARD` 时，控制器内部以正向运动坐标计算 Stanley 轮速，原实现只交换左右轮，导致共模纠偏量未随倒车方向反向，现场横向误差由 `-0.285m` 扩大到 `-0.666m`。现在统一对最终控制器轮速整体取反，保留差速纠偏方向，避免逆行驶离路径。新增最终轮速映射回归测试。验证：`test_stanley_reverse_lateral.py` 2 项通过，`rtk_nav.py` 编译和 `git diff --check` 通过；未部署、未实车验证。

- **`7-Small-W-141-138-139` 起点侧边距由 0.5m 放宽到 0.8m（006 与 006-test 同步）**：`006-SmallWarehouse.yaml` 与 `006-test.yaml` 的该区域 `edge_distance_lat` 均由 `[0.5, 0]` 改为 `[0.8, 0]`。重跑 `batch_generate_paths.py` 12/12 成功：两条 006 路线点数不变（110 / 59 点），该区域首尾航点沿边距方向移动约 0.3m、航向随接点重算，`full.txt` 仍 1355 点，`.txt` 与围栏同步刷新。未编译、未部署、未实车验证。

- **反馈等待恢复后续发运动指令**：校准后回线反馈恢复时清空了导航生成器，若同时把 `nav_running` 置为 `true`，主循环不会重建生成器，导航状态显示 `WAYPOINT_MOVE` 但不再发布非零轮速。恢复阶段现在保持 `nav_running=false`，由下一拍主循环重建生成器并续发运动指令。回归测试覆盖该状态契约。

- **修复 WTRTK 诊断日志偶发乱码**：`rtk_nav.py` 的接收间隔诊断改用 ASCII 字段分隔，避免 ROS 2 launch 按输出块解码时把中文逗号拆成 `��`；`wtrtk_serial_driver.py` 对串口非 UTF-8 字节改用 `backslashreplace`，保留为 `\\xNN` 可追踪文本，不再生成不可定位的替换字符。根因由 `forlinxfrp` 远端 `run20261205.log`（3 行）和 `run20261207.log`（1 行）原始字节核对确认。验证：日志回归测试与 `rtk_nav` Python 编译通过；仅本地验证，未部署、未重启、未实车验证。

- **AUTO_CLEANING 低电量暂停阈值默认值由 20% 降到 15%**：`run.launch.py` 的 `auto_cleaning_low_battery_threshold` 默认值改为 `15.0`，`motor_control.py` 的 `AUTO_CLEANING_LOW_BATTERY_THRESHOLD` 同步改为 `15.0`，两处一致；`charging.py` 的 SOC 曲线注释同步更新为 15% 对应约 `45.70 V`（3.52 V/cell，表内 44.85 V=10%、46.54 V=20% 的中点）。低电量应急续扫门控（`_low_battery_still_active`）与故障码 `512` 逻辑不变，仍按同一参数判定。验证：三个文件 `py_compile` 通过；未部署、未实车验证。

- **放宽手动进仓 GPS 距离上限**：`motor_control` 的 `LOADING_GPS_MAX_DIST` 由 10.0m 调整为 25.0m，允许当前位置距固定进仓点不超过 25m 时进入 LOADING 导航；`initial_move_suppression_distance_m` 仍只作用于 RTK 首点接入阶段，未改变。验证：Python 编译与定向参数检查通过；未部署、未实车验证。

- **`001-3Bay-E-E` 关闭 `reverse_end_point`，路线不再反向补收尾段**：`reverse_end_point` 由 `True` 改为 `False`。重跑 `batch_generate_paths.py` 12/12 成功：`001-3Bay-E-E` 由 124 点减为 **120 点**，末尾原先反向回补的 4 个点（航向 4.91°，南向北）不再生成，航点 120 航向改为 184.91°；`full.txt` 1359→1355 点。未编译、未部署、未实车验证。

- **新增 `006-test` 测试路线并重跑批量生成**：以 `006-SmallWarehouse` 为蓝本新建 `config/006-test.yaml`（`interval: 15.0`、`7-Small-W-141-138-139` 设 `reverse_end_point`，并对 `bridge-6-8` / `bridge-8-6_stop` 做超声波屏蔽），生成 `006-test.txt`（59 点）与 `006-test.fence.json`。因文件名匹配 `0\d{2}` 组件规则，它同时作为第 12 个组件并入 `full.txt`：`full.txt` 由 1300 增至 **1359 点**，小仓库段 `#8-Small-E-140-137-136_start`、`#7-Small-W-141-138-139` 各出现两次（现场确认按此提交，用于测试汇总路线）。12/12 路线生成成功。未编译、未实车验证。

- **校准后横向回线反馈断流**：轮速反馈接收超过 0.35 秒时立即停车并进入最多 10 秒的反馈重采样等待。反馈恢复后继续当前回线，不消耗内部重试次数，也不因该可恢复故障切入 HOLD；等待超时保持 PAUSE 并记录原因。新增回归测试覆盖恢复、超时和重试计数保持。
- **人工接管确认**：底盘进入 HOLD 后，`motor_control` 不再等待新鲜零速轮速反馈才发送 `CONFIRM`。静止停发和低速残留不会阻塞人工放行；电子围栏自动恢复仍保留独立停稳安全检查。
- **回线内部重试**：失败后的重试等待只在新鲜反馈明确显示底盘仍在运动时保持暂停。反馈停发或低速残留不再阻塞重新规划，和人工恢复门控保持同一判定口径。

- **`007-3Bay-S` 的 15m 桥架外扩由 `bridge-13-12_stop` 移到 `bridge-11-10`**：撤销 `bridge-13-12_stop` 的 `edge_distance_lat: [0, -15.0]`，改为给 `bridge-11-10` 加 `[-15.0, 0]`，桥架段改为向北延伸 15m。重跑 `batch_generate_paths.py` 11/11 成功：`007-3Bay-S` 仍 119 点，航点 100 回到标定点、101/102 改为 `bridge-11-10` 方向，`full.txt` 仍 1300 点，围栏同步刷新。未编译、未部署、未实车验证。

- **`007-3Bay-S` 给 `bridge-10-11` 和 `bridge-13-12_stop` 加 15m 桥架外扩，重跑批量生成**：两段都是南北向短桥架，各加 `edge_distance_lat: [0, -15.0]`，让桥架段越过标定点向南延伸 15m。重跑 `batch_generate_paths.py` 11/11 成功：`007-3Bay-S` 仍 119 点，航点 18/19 与 100/101 按新端点重算（不再生成 `_mid` 分段点），`full.txt` 仍 1300 点，围栏同步刷新。未编译、未部署、未实车验证。

- **电池 SOC 直接反映电压查表值，移除滤波滞后与 5A 放电冻结**：现场带载 `46.06V/-4A` 时显示 `32%`，而按内阻补偿后的 `46.58V` 查表只有 `20.4%`，偏差 11.6 个点，实际已贴到 20% 低电量保护线。根因是三处平滑叠加：`battery_soc_filter_time_constant=30s` 一阶滤波、`battery_soc_max_down_rate=0.02%/s`（约 1.2%/min，11 个点要 9 分钟才追上）、`battery_soc_hold_current=5.0A` 放电冻结（-4A 附近频繁停更）。现在 `battery_soc_filter_time_constant=0.0`（不滤波）、`battery_soc_max_down_rate=20.0`（一个采样周期内跟平）、`battery_soc_hold_current=0.0`（关闭冻结，负载压降已由 0.13Ω 内阻补偿抵消）；`should_hold_soc_for_discharge()` 增加 `hold_current<=0` 即不冻结的判定。向上速率仍保持 `0.2%/s`，避免充电极化瞬间把读数抬高。`run.launch.py` 同步三个默认值。验证：`test_charging_bms.py` 16 项通过（新增“hold_current=0 关闭冻结”“32%→20.4% 一个周期跟平”“默认参数契约”3 项，原滤波/速率函数用例保持通过）；`charging.py`、`run.launch.py` `py_compile` 通过。本地提交，未部署、未实车验证。

- **重启后不再自动恢复进度，续点统一走人工 RESUME**：新增参数 `restore_progress_on_abnormal_restart`（默认 `false`）。关闭时节点启动不读取 `.rtk_nav_active.json`，只清理残留标记并保持 launch 配置的默认路线（`001-3Bay-E-E`）；`_write_active_marker()` 同时停止写活动标记，避免留下永不读取的文件。`.rtk_nav_progress.json` 仍持续更新，人工 `RESUME`（`DISABLE`/`ENABLE` 下）仍可恢复路线与航点。这样消除了同一 `systemctl restart` 因 SIGTERM 到达时序不同而“有时自动续点、有时回默认路线”的不确定性。`/rtk/nav_context` 增加 `restore_progress_on_abnormal_restart` 便于现场确认。验证：`test_progress_restore` 18 项通过（新增默认关闭用例，恢复实现本身仍以开启态覆盖）；`test_resume_gate_feedback_stale`、`test_nav_pause_protocol_contract`、`test_navigation_completion`、`test_post_calib_lateral_recovery` 合计 124 项通过；`py_compile` 通过。已随 `58f5420` 部署、编译并重启验证：11:32 重启后加载默认 `001-3Bay-E-E`（124 点），无 `[RTK重启] 检测到异常退出`、无 `.rtk_nav_active.json`，`.rtk_nav_progress.json` 仍保留（`007-3Bay-S` 航点 66）供人工 RESUME。

- **校准后回线的运动证据改用接收时间，反馈停发不再判失败**：现场 11:00 与 11:04 两次 `[校准后回线] 失败（回线指令非零但轮速反馈无有效运动）`，其中一次实测 `v=+0.314m/s`、`cmd=(-62.4,+57.9)rpm` 明确在动，却被 `_post_calib_recovery_motion_stalled` 以“反馈过期0.42s/1.21s”直接判无运动并进入内部重试/终态；根因与人工放行死锁同源——用 `/motor/drive_twist` 的 header 采样戳（取左右轮较早一路，正常也比接收时刻旧 0.3~0.4s）判新鲜度。现在新增 `_post_calib_feedback_fresh()` 按接收时间判定，`_accumulate_post_calib_recovery_odom` 同样按接收时间累计；停顿判据改为“接收新鲜 + 线速度≤`BOUNDARY_STOP_LINEAR_MPS` + 回线里程增量<0.10m 持续 `POST_CALIB_LATERAL_RECOVERY_STALL_SEC`”，反馈停发或采样戳过期只表示无法证明在动，交给回线超时与距离上限兜底。失败日志中的“反馈过期”同步改为接收年龄。验证：`test_post_calib_lateral_recovery`、`test_post_calib_handoff_hysteresis` 共 69 项通过（原“过期即无运动”用例改为采样戳旧但接收新鲜仍算运动、停发不再判失败）；`test_waypoint_slip_recovery`、`test_geofence_recovery_behavior`、`test_degenerate_escape` 共 76 项通过；`py_compile` 通过。已随 `c2673bb` 增量部署并完成编译，未重启、未实车验证。

- **导航恢复修复已增量部署到 forlinxfrp**：以 `98a630f..d6735dd` 增量 bundle 经远端 `transfer/` 快进合并（远端 HEAD 现为 `d6735dd`），`colcon build --packages-select rtk_nav` 成功（7.06s），`install/rtk_nav/lib/python3.12/site-packages/rtk_nav/rtk_nav.py` 已更新为含 `_resume_feedback_still_moving()` 与 `FORCE_BEARING_ALIGN_DEG=25.0` 的新版本。运行中的 launch 仍是 10:26 启动的旧进程，需重启 `rtk_nav` 后生效。未实车验证。

- **修复桥架倒车航向矛盾、force_bearing 极限环误判与人工确认被停稳判据永久拒绝**：现场 08:43–10:32（航点 91/`bridge-11-10_stop`）出现三段互相放大的问题。
  ① 桥架段以 `BACKWARD` 倒车行驶时，`_motion_resume_gate`、`_gate_resume_or_start_calibration`、「同航点≥2次航向异常」与 force_bearing 原地对准都直接用“路径方位/到点方位”作为车体航向目标，与倒车姿态相差 180°：日志 10:04 车头从 `-133°` 被校准到 `+55°`，随后仍按倒车下发轮速（`cmd=(-56.8,+76.4)`），距离从 5.80m 涨到 6.44m，10 帧后判 `force_bearing_diverge`。现新增 `_body_heading_for_drive_direction()`，上述四处统一换算为车体目标航向，恢复门控、AUTO 门控对齐、force_bearing 对齐与「同航点≥2次」全部使用换算后的车头方向。
  ② force_bearing 的“对准计数有进展清零 / 冷却”原来只在 `waypoint_recovery_active` 内执行，普通桥架航点每次航向异常都只累加计数，10:07 与 10:31 分别报“反复触发4次/5次”，其中多次偏差仅 15.1°~15.6°。现在进展清零与 `FORCE_BEARING_ALIGN_COOLDOWN_SEC` 冷却对所有 force_bearing 生效，普通模式对准门限由硬编码 15° 提到 `FORCE_BEARING_ALIGN_DEG=25°`，接近阈值不再触发整轮原地转向。
  ③ 人工确认要求 `_boundary_chassis_stopped()`，静止后电机停发反馈、残留采样在 0.01~0.05m/s 抖动，10:09–10:19 连续 6 次“人工确认被拒绝：请保持HOLD并等待底盘停稳反馈”，`manual_intervention_seen` 始终为 False，点清扫只能走 `_motion_resume_gate` 的 `blocked` 分支再被切回 HOLD，人工无法放行，最终只能 10:25 重启服务靠保存进度继续。现在确认只要求底盘 HOLD、非 AUTO、无围栏锁存；恢复门控改为 `_resume_feedback_still_moving()`，仅“0.5s 内收到且线速度>0.05m/s 或角速度>0.2rad/s”才阻塞，反馈停发、从未收到、低速残留（0.02m/s）一律按 HOLD 已停车放行。脱困/回边仍保留原有 `_boundary_chassis_stopped()` 停稳判据。
  ④ RESUME 与异常重启恢复（`_apply_progress_snapshot`）补调 `_reset_waypoint_tracking()` 并清空 `bridge_entry_direction`：逐航点瞬时状态（force_bearing 计数、越点/打滑恢复、桥架倒车方向）不再跨人工暂停复用，避免恢复首拍即命中 `force_bearing_limit_cycle`。
  验证：`test_resume_gate_feedback_stale.py`（重写为 11 项）、`test_waypoint_slip_recovery.py`、`test_navigation_completion.py` 共 48 项通过；`test_nav_pause_protocol_contract`、`test_post_calib_lateral_recovery`、`test_geofence_latch_behavior`、`test_geofence_recovery_behavior`、`test_segment_direction_recovery` 合计 162 项通过、1 项失败（`test_completed_turn_invalidates_both_path_cache_fields_before_next_tick` 的 `CalibrationResult` 桩缺失，与 HEAD 一致）；`rtk_nav.py` `py_compile` 通过。已随 `d6735dd` 部署到 forlinxfrp 并完成编译（见上一条），未实车验证。

- **008 补齐 `bridge-2-3` / `bridge-3-2` 的 1m 桥架入口外扩，重跑批量生成**：008 是上一轮 003–009 统一外扩时唯一漏掉这两个桥架段的配置，现补 `bridge-2-3: [-1.0, -5.0]`、`bridge-3-2: [-5.0, -1.0]`，与 007/009 一致。重跑 `batch_generate_paths.py` 11/11 成功：`008-3Bay-M` 仍 109 点，`full.txt` 仍 1300 点，`.txt` 与围栏同步刷新。未编译、未部署、未实车验证。

- **恢复 forlinxfrp 旧版 4G 看门狗并核对增量 bundle**：`2026-12-11` 远端重新上电恢复可达；检查远端 `transfer/*.bundle`，最晚 bundle 指向 `89c293f`，相关提交均已在本地 `AIMotor` 历史中，未重复导入或重新添加已删除的 bundle 二进制。远端 `network_watchdog_wwan.sh` 与 `network_watchdog_wwan.service` 已恢复到 `68ac690` 父版本（`MAX_FAIL=3`、单包探测、路由变化重建 `frpc`），重载并重启服务后保持 `active/running`；`frpc` 于 `08:33:07` 登录成功并启动 `ssh-forlinx-fuyu`。远端其他导航工作区改动仍保留，未将不完整现场路径文件误同步到本地。

## 2026-12-10

- **001/002/003 路线首尾收口、003–009 桥架入口统一外扩、011 放宽 130-131 桥架围栏，重跑批量生成**：001 删除 `bridge-2-1_stop` 区域和 `# hangzhou001` 注释，路线在 `2Bay-E-E` 边缘收尾（130→124 点）；002、003 的 `reverse_end_point` 改回 `False`（123→117 点、131→124 点）；003–006 给 `bridge-2-3` 与 `bridge-3-2_stop`/`bridge-3-2` 加 `edge_distance_lat: [-1.0, -1.0]`，007/009 对应改为 `[-1.0, -5.0]` / `[-5.0, -1.0]`，007 另给 `bridge-12-13` 加 `[0, -15.0]`；011 给 `bridge-16-2-130-131-end` 加 `bridge_expansion_radius_m: 0.6`、`bridge_turn_pad_radius_m: 0.6`（只影响围栏，142 点不变）；008 仅把注释改为使用全局 0.30m 触发。重跑 `batch_generate_paths.py` 11/11 成功：`full.txt` 1319→1300 点，004–007、009–011 点数不变，对应 `.txt`/`.fence.json` 同步刷新。未编译、未部署、未实车验证。

- **修复大滑移绕过分段校准及无效误差未暂停**：复核 15:28 桥架入口日志，航向校准分 3 段进行，段间位置回正连续超时，最终保留约 `0.88m` 位置偏差仍启动回线；前向候选路径被围栏拒绝后锚点回退导致连续越界并锁存 `1024`。现对校准后 `>0.60m` 大滑移先下发零速，再按当前航点最多一次进入既有 `WAYPOINT_FINAL` 分段校准与 `POSITION_CORRECTION`，完成后重新采样决定回线；不默认盲目倒车，倒车/锚点路径仍需围栏验证。缺失、NaN、无穷横向误差在近点与回线逻辑前立即停车进入 `PAUSE`。新增先红后绿状态转移及主入口测试。验证：回线与交接测试 63 项、围栏与规划测试 45 项通过；`py_compile` 通过。未部署、未实车验证。

- **校准后滑移按幅度分层并保留段间位置回正**：新增 `0.35m` 小滑移分界和 `0.60m` 大滑移标记，非有限横向误差归入安全暂停分类；小滑移不创建回线任务并交给 Stanley，中滑移进入原有安全回线，大滑移沿用原分段航向校准及 `POSITION_CORRECTION` 后再重新评估。区域级旧触发门槛不再阻挡中滑移进入回线。新增分类边界、非有限值和实际回线入口测试，设计文档同步标记实施状态并更新流程图。验证：回线及交接测试 60 项、围栏与规划测试 45 项通过；`py_compile`、`git diff --check` 通过。未部署、未实车验证。

- **桥架倒车 Stanley 横向纠偏**：倒车桥架航段和首点倒车接入继续使用 Stanley，但横向误差基准随实际运动方向反向，避免倒车时纠偏方向与车辆运动方向相反并连续触发 15° 航向异常重校准。新增独立回归测试验证同一横向误差下前进/倒车差速修正符号相反。验证：`test_stanley_reverse_lateral.py` 1 项通过；相关专项文件合跑为 74 项通过、58 项失败，失败为现有测试夹具未适配当前工作区代码（缺失方法、AST 目标不匹配和旧速度期望），未修改无关测试；源码与新测试 `py_compile` 通过。

- **修复电子围栏启用后的区域跳转**：`skip_to_area` 现在在修改导航状态前，使用路线围栏与仍有效公共接入区域的并集，完整检查当前位置到目标区域首航点的接入线段；检查不通过时保持原导航上下文不变。检查通过后记录一次性 `skip_rejoin` 接入状态，跳转后的 `WAYPOINT_MOVE` 不再触发普通初始越点、overshoot 或候选恢复路线规划，到达目标航点并完成到点确认后清除授权，路线切换和导航上下文重置也会清除残留状态。新增区域跳转围栏回归契约测试。验证：`test_nav_pause_protocol_contract.py` 18 项通过；`rtk_nav.py` `py_compile` 与 `git diff --check` 通过。完整 `src/rtk_nav/test` 因缺少 `ament_copyright`、`ament_flake8`、`ament_pep257` 无法收集；排除三项 ament lint 后为 `866 passed, 139 failed, 4 skipped`，失败集中在现有缺失路线配置、测试桩缺方法及既有契约不一致，未据此修改无关代码。未部署、未实车验证。

- **非 010 区域恢复 0.30m 回线触发并修复回线规划抖动**：008 的区域级 0.60m 覆盖已移除，恢复全局 0.30m；转向后横向偏差连续 2 个新鲜可信定位样本大于 0.30m 才启动回线，误差回到阈值内会清零确认计数。回线围栏规划起点改按 0.30m 分桶，已提交的规划任务在位置进入新分桶时继续运行，期间复用最近一次通过围栏检查的结果，避免每前进约 0.1m 取消规划并停车等待。010 保留现有按区域覆盖。验证：回线、交接滞回、路线同步专项测试 66 项通过；008/010 路线元数据已核对；尚未编译、部署或实车验证。

- **校准后回线统一默认触发阈值并拒绝过期反馈继续运动**：现场航点 30 日志在横向误差约 `0.30m` 时触发回线，9 秒后横向误差仍为 `-0.349m`，且 `/motor/drive_twist` 已过期 `0.47s`。代码原默认触发阈值为 `0.30m`，与项目约定的校准后回线 `0.50m` 触发/放行规则不一致；同时过期反馈会被停滞检测忽略，导致回线继续下发并耗尽超时。现将全局默认阈值改为 `0.50m`，保留区域显式覆盖；过期反馈直接判定运动证据无效，进入既有停车和一次内部重试路径。新增回归覆盖默认阈值、过期/新鲜零速反馈及异步规划跨分桶复用。待运行 `pytest` 与现场重启后验证。

- **恢复 008 首段 0.60m 回线触发覆盖，并让回线规划在途时不再停车等待**：16:34 删掉 `12-3Bay-M-S-117-127-84_start` 的 `post_calib_lateral_recovery_trigger_m: 0.60` 后，16:35 现场在同一段航点 26→27 立刻复现失败。链条：航点 26 航向校准以 0.36m 偏差走 `_can_continue_after_calibration()`"跳过最终回位"（`CALIB_POSITION_DRIFT_TOLERANCE=1.0`，横向分量本来就"留待后续航段"），进入航点 27 后横向 0.385m 直接越过 0.30 默认阈值；回线 9.1s 只前进 0.92m、横向 0.399→0.401，内部重试再 9.1s 前进 1.09m、横向 0.399→0.422（恶化），两次都够不到交接条件（≤0.60m 且改善 ≥0.05m），最终 `post_calib_lateral_recovery_failed` → 底盘 HOLD + 锁存 128。根因是"回线自己走不动"：围栏候选校验的缓存 key 按起点 0.1m 分桶（`_geofence_post_calib_plan_key`），车每前进 0.1m 就换 key 重新提交规划，pending 期间 `_service_post_calib_lateral_recovery` 一律 `publish_stop_speed()`，实测平均不足 0.12m/s，9s 内走不完 2.0m 的预算。改动两处：① `008-3Bay-M.yaml`/`.txt` 恢复该段 `0.60` 触发覆盖，并把本段 0.9m 换行短段 + 坡面（tilt −6~−10°）的现场数据写进注释，说明在回线能收敛前该覆盖不能删；② 新增 `POST_CALIB_PLAN_REUSE_MAX_AGE_SEC=0.5` 与 `_pending_post_calib_plan_fallback()`，规划在途时复用上一拍已通过校验且未过期的方位，只有从未成功过或结果已过期才停车；复用窗口按 `geofence_recovery_clearance_m=0.15m` 折算（0.5s 内位移不足 0.2m）。验证：`py_compile` 通过；现场 `test_post_calib_lateral_recovery.py`、`test_post_calib_handoff_hysteresis.py`、`test_route_sync.py`、`test_geofence_candidate_path_switch.py`、`test_geofence_recovery_behavior.py`、`test_geofence_planner_worker.py` 合计 90 项通过、16 项失败；对照未打补丁的 HEAD 基线同为 16 项失败（全部是桩缺 `_post_calib_trigger_confirmed` 的既有缺陷），无回归。补丁脚本 `tools/_patch_post_calib_plan_reuse.py` 支持 `--revert` 幂等回滚，现场原件备份于 `/tmp/rtkbak/*.bak-20261210`。未重启、未实车验证，需重启 launch 并重载路线后复跑该段。

- **回滚 4G 看门狗的抗抖动探测与分级恢复改动（68ac690），未部署状态待现场核对**：12-10 17:23:48 `ssh-forlinx-fuyu` 断开后设备再未上线，frps 面板此后无新的 `Last Start`，远程与 4G 同时不可达，原因待现场日志确认。为避免未验证的恢复分级与退避逻辑继续留在仓库里，`network_watchdog_wwan.sh` 与 `network_watchdog_wwan.service` 恢复到 68ac690 之前（单包探测、`MAX_FAIL=3`、45s 一轮、`nmcli up` 失败即 `mmcli --reset`、启动删除 `/32` 路由、路由变化即重建 frpc）。**注意仓库与设备暂不一致**：设备上实际运行的仍是 12-10 16:35 部署的改动版本（`max_fail=5, ping=2/3, tcp_tries=2, grace=120s`），远端原件备份为 `network_watchdog_wwan.sh.bak-20261210` 与 `/etc/systemd/system/network_watchdog_wwan.service.bak-20261210`，恢复可达后需按现场日志决定重新部署或继续用回滚版本。本次仅回滚仓库文件，未编译、未部署、未验证。

- **007/008/009 的 4-9 / 9-4 桥架腿外扩量由 30m 收到 20m，重跑批量生成**：`bridge-4-9-mid` 的 `edge_distance_lat` 由 `[-30.0, 0]` 改为 `[-20.0, 0]`，`bridge-9-4-end` 由 `[0, -30.0]` 改为 `[0, -20.0]`，三份配置同步。重跑 `batch_generate_paths.py` 11/11 成功：`007-3Bay-S` 121→119 点、`008-3Bay-M` 111→109 点、`009-3Bay-N` 114→112 点，`full.txt` 1325→1319 点，对应 `.txt`/`.fence.json` 与汇总同步刷新。未编译、未部署、未实车验证。

- **`008-3Bay-M` 撤回首段 0.60 回线触发覆盖，第二段底部外扩 0.8m，重跑批量生成**：删除 `12-3Bay-M-S-117-127-84_start` 的 `post_calib_lateral_recovery_trigger_m: 0.60`，恢复默认 0.30（交接滞回 `1be287a`、按改善量交接 `c638408` 已随 `b37a28d` 部署并重启）；`11-3Bay-M-N-115-114-113` 新增 `edge_distance_lat: [0.0, 0.8]`，该区域底部外扩 0.8m，四条清扫道整体北移约 0.4m。重跑 `batch_generate_paths.py` 11/11 成功：`008-3Bay-M` 仍 111 点，`#@post_calib_lateral_recovery_trigger_m` 元数据行移除，`full.txt` 仍 1325 点，围栏同步刷新。未编译、未部署、未实车验证。

- **`bridge-16-2-130-131-end` 放宽桥架围栏与转向垫 0.3/0.45→0.6，并让桥架回边后先转半程再沿廊直行**：15:38 现场该区域反复报 1024（`outside_allowed_region`）三轮后转 HOLD。用 A→B 中心线投影核算（廊长 4.75m、方位 12.03°，原围栏 ±0.30m、转向垫 0.45m）：回边把车横向拉回 0.115m（廊内余量 0.18m），紧接着"桥架回边后分段航向校准"原地掉头 88.4~89.5°，在窄廊里侧移 **+0.188/+0.202/+0.203m**，横向到 **0.308/0.316/0.319m**——只越界 **0.8~1.9cm** 就锁存 1024；三轮回边挣来的 0.21m 全被这次掉头抵消，最终 3/3 耗尽转 HOLD。失败与端点坐标无关（越界时距航点 113 尚有 0.59~0.61m），是"回边平移 + 原地掉头"耦合的结果。改动两处：① `010-Silo-Slope.yaml` 给该桥架加 `bridge_expansion_radius_m: 0.6`、`bridge_turn_pad_radius_m: 0.6`（与 `bridge-16-15-end` 完全一致的现成做法），重跑批量后 `010-Silo-Slope.fence.json` 中该桥架 `radius=0.6 pad=0.6`，0.316m 横向留出 0.284m 余量；② `rtk_nav.py` 回边后航向差超 45° 时不再一次转完：新增 `BRIDGE_RECOVERY_STRAIGHT_FIRST_TURN_DEG=45.0`、`BRIDGE_RECOVERY_STRAIGHT_M=0.40`、`BRIDGE_RECOVERY_STRAIGHT_TIMEOUT_SEC=8.0`，先转到 `path_direction ∓ 45°` 并武装直行窗口，沿廊直行 0.40m（或航向差回到 15° 内、或 8s 超时）后才补剩余校准，窗口内不因航向偏差停车校准；每轮新回边开始时清零该窗口状态。验证：新增 `test_bridge_recovery_straight_first.py` 6 项通过（三个常量、半程转向与直行窗口的源码契约、窗口内抑制航向异常校准、回边重置、围栏半径 0.6/垫 0.6、现场横向 0.308~0.319 在旧围栏越界而在新围栏留 ≥0.25m）；`test_geofence_recovery_behavior`、`test_geofence_latch_behavior`、`test_waypoint_tracking_recovery` 合计 111 项通过（后者维持既有 52 failed/37 passed）；`py_compile` 通过。未部署、未编译。

- **主服务增加 RTK 断流自愈：长时间收不到有效数据自动调用 `/wtrtk/restart`**：现场 14:51 重启服务后 RTK 起不来——模块改发非标准 GGA（`$GNGGA,time,3,0,lat,lon,E,quality,E,hdop,…`，缺纬度半球 `N`、多两个字段），驱动 `int(fields[6])` 拿到 `'E'` 只能整帧丢弃，`/wtrtk_data` 停发 282s，导航一直 `[RTK数据超时]` 停车；而 `motor_start.sh` 启动前不跑 `--prepare-4ga`、驱动遇坏帧也不重建配置，重启服务无法自愈，只能人工调 `/wtrtk/restart` 才恢复。现在 `rtk_nav` 在既有 `RTK_DATA_TIMEOUT` 分支里按 `timeout_elapsed` 调用新增的 `_service_wtrtk_data_restart()`：断流超过 `wtrtk_data_restart_timeout_sec`（新参数，默认 **60s**，≤0 关闭）时调用现成的 `/wtrtk/restart`（`wtrtk_ntrip_config_4gac.py --prepare-4ga --reset-only`），两次之间至少间隔 `WTRTK_DATA_RESTART_COOLDOWN_SEC`（**90s**），本次断流最多 `WTRTK_DATA_RESTART_MAX_ATTEMPTS`（**3**）次，超限只报一次 error 等人工处理；收到有效 `/wtrtk_data` 后（`heading_callback` 里原 `[RTK数据恢复]` 分支）清零计数并复位超限标记，避免一次真实遮挡吃光重试预算。日志标记 `[RTK自愈]`。验证：新增 `test_wtrtk_data_restart.py` 10 项通过（关闭开关不动手、未到阈值不动手、到阈值触发一次、冷却期内不重复、冷却后第 2 次、3 次后超限只报一次、重启进行中不重复请求、NaN 断流忽略、超时分支挂载与恢复清零的源码契约）；`test_rtk_timeout_recovery`、`test_wtrtk_data_restart`、`test_navigation_position_safety` 合计 66 项通过，其中 `test_navigation_position_safety` 的 2 项失败在 HEAD 上同样失败（非本次引入）。`py_compile` 通过。未部署、未编译。

- **force_bearing 原地对准加短基线保护，避免目标附近来回转成极限环**：现场 14:35 在 `010-Silo-Slope` 航点 3（车距航点仅 0.4m）连续三次用"当前位置→航点"的方位做原地对准，目标依次是 −125.2° / −104.0° / −78.1°，第 4 次触发 `force_bearing_limit_cycle` → HOLD 并锁存 128，停机待人工。0.4m 基线上 0.1m 横向偏差就是 14°，方位由横向偏移和 RTK 噪声主导。新增 `FORCE_BEARING_MIN_BASE_M = 0.70` 与 `_target_bearing_for_alignment()`：距离小于该值时改用当前航段方向（`stanley_path_direction`，无缓存则用目标航点航向字段），否则维持原"当前位置→航点"方位。接入两处：force_bearing 每帧重算方位、同航点≥2次切换方位角直行；后者在清空 `stanley_path_start/stanley_path_direction` 之前先保存航段方向，避免拿到清空后的 None。**坡度恢复 `_start_slope_heading_recovery` 刻意不改**——它必须对准目标点才能收敛横向滑移，替换成航段方向会破坏该收敛（改后 `test_slope_heading_recovery` 3 项失败，已回退）。首点路径已有 `near_first_waypoint = distance < 0.30` 的同类保护，本次只补航点路径。验证：新增 `test_force_bearing_short_baseline.py` 8 项通过（远距用点方位、0.4m 用航段方向、显式航段方向优先、无缓存退回航点航向、全无则回退点方位、缺失距离用点方位、三处调用契约）；`test_force_bearing_reset_contract`、`test_slope_heading_recovery`、`test_post_calib_lateral_recovery`、`test_post_calib_handoff_hysteresis`、`test_segment_direction_recovery` 合计 93 项通过；`test_waypoint_tracking_recovery.py` 维持既有 52 failed/37 passed（与 HEAD 一致，方法表已补入新方法）。`test_segment_direction_recovery.py` 中 `test_completed_turn_invalidates_both_path_cache_fields_before_next_tick` 的 `NameError: CalibrationResult` 为 HEAD 上已存在的桩缺失，非本次引入。`py_compile` 通过。未部署、未编译。

- **`010-Silo-Slope` 门架桥架腿内收量由 0.3m 减半到 0.15m，重跑批量生成**：`bridge-16-15-mid_start` 的 `edge_distance_lat` 改为 `[0.0, 0.15]`、`bridge-15-16-end` 改为 `[0.15, 0.0]`，两条桥架腿端点与 T 型路口之间保留 0.15m。重跑 `batch_generate_paths.py` 11/11 成功：`010-Silo-Slope` 仍为 116 点，航点 9、108 沿桥架移动 0.15m、航向随接点重算（283.16°→279.25°、103.16°→99.25°），`full.txt` 仍 1325 点，围栏同步刷新（168 行）。未编译、未部署、未实车验证。

- **删除未参与汇总的 `111` / `back6-4-home` / `test` 路线配置及其生成文件**：三个配置不以 `00x` 开头，不进 `full.txt` 汇总也不在现场使用；删除 `config/111.yaml`、`config/back6-4-home.yaml`、`config/test.yaml` 及对应的 `cleaning_path/111.txt`/`111.fence.json`、`back6-4-home.txt`/`back6-4-home.fence.json`、`test.txt`/`test.fence.json`/`test.png`。重跑 `batch_generate_paths.py`：路线配置由 14 降到 11，11/11 成功，`full.txt` 仍 1325 点、`common_entry_area.fence.json` 无变化，已删除的输出不会被重新生成。未编译、未部署、未实车验证。

- **修复正常 RESUME 被低电量应急门控误拦**：现场未触发低电量，`HOLD` 下发 `RESUME` 被导航拒绝（需 `DISABLE`/`ENABLE`），但底盘仍无条件置位 `_manual_resume_pending`，随后的正常 `AUTO_CLEANING` 被 `_prepare_manual_resume_auto_entry` 以“先手动 ENABLE”拒绝。现在只有底盘在 `DISABLE`/`ENABLE` 且 `_low_battery_still_active()` 时才置位 pending；`HOLD` 下 RESUME 只告警、不置位，普通恢复可直接 `AUTO_CLEANING`（或先 `DISABLE`/`ENABLE` 再 RESUME）。低电量应急仍要求 `DISABLE → RESUME → ENABLE → AUTO`，无自动使能。验证：`motor_control.py` `py_compile` 通过、`git diff --check` 通过；现场日志复核。本地提交，未部署、未实车验证。

- **`010-Silo-Slope.yaml` 一对门架桥架腿端点各内收 0.3m，重跑批量生成**：`bridge-16-15-mid_start` 加 `edge_distance_lat: [0.0, 0.3]`、`bridge-15-16-end` 加 `[0.3, 0.0]`，把这两段靠近 T 型路口的端点各缩回 0.3m，与已有的 `edge_distance_lon: [0.2, -0.2]` / `[-0.2, 0.2]` 横向避让配合。重跑 `batch_generate_paths.py` 14/14 成功：`010-Silo-Slope` 仍为 116 点，航点 9、107、108 位移 ≤0.3m、航向随接点重算（275.29°→283.16°、95.29°→103.16°），`full.txt` 仍 1325 点，围栏文件同步收短（168 行）。未编译、未部署、未实车验证。

- **007/008/009 桥架段按区域外扩，009 首段改反向收尾，重跑批量生成**：三份配置统一给桥架段加负值 `edge_distance_lat`（负值即越过标定点向外延伸）：`bridge-4-9-mid` `[-30.0, 0]`、`bridge-4-9-end` `[0, -15.0]`、`bridge-9-4-end` `[0, -30.0]`；007、008 另有 `bridge-9-4-mid` `[-15.0, 0]`，008 另有 `bridge-10-11` `[0, -15.0]`。009 把首段 `10-3Bay-N-S-116-112-111_start` 设为 `reverse_end_point: True`（并删掉注释掉的 edge_distance 两行），清扫收尾点改到对侧。重跑 `batch_generate_paths.py` 14/14 成功：`007-3Bay-S` 119→121 点、`008-3Bay-M` 109→111 点、`009-3Bay-N` 110→114 点，`full.txt` 1317→1325 点，对应 `.txt`/`.fence.json` 与汇总同步刷新（桥架走廊变长、相邻段航向随接点重算）。未编译、未部署、未实车验证。

- **复核"收紧 `CALIB_POSITION_DRIFT_TOLERANCE`"提议：结论保持 1.0m，改为锁定注释与回归用例**：提议来自 008 现场"校准以 drift 0.28m 跳过最终回位、进段横向 0.30m 立刻触发回线"。查历史：12 月记录里该常量曾被专门保留 1.0m，理由是"仅用于原地转向滑移后的航点回对准，实际放行改由 `POST_CALIB_RELEASE_LATERAL_M=0.15m` 横向硬门限控制，避免只收紧漂移容差导致斜坡上无限重转却仍修不掉"；同期 `CALIB_POSITION_CORRECTION_TRIGGER_M` 也一度试到 0.25m 后恢复 0.12m。代码复核：该常量同时是**两个**门限——`_can_continue_after_calibration()` 判断能否跳过最终回位，校准收尾判断"回位后仍超差 → 报 128 停车"；而平移回位只沿航向纠偏，横向分量本来就"留待后续航段处理"，收紧不会改善横向精度。量化（2026-12-10 11:15–11:45 现场 49 次放行，drift 0.00~0.34m）：收到 0.25m 会让 11 次（22%）、0.30m 会让 9 次（18%）从"放行"变成"先回位、仍超差则报 128 停车"；收到 0.35m 起对当日数据无影响。因此本次不改阈值，只在常量处补写上述历史与量化结论，并新增 `test_calib_drift_tolerance_stays_loose_and_guards_both_gates` 锁定"保持 1.0m 且被两处共用"，避免以后再次把它当成"把残差带进下一段"的解法。同一时段的横向回线自激仍由已提交的 `1be287a`（交接滞回）与 `c638408`（按改善量交接、超时 9s、收敛 0.12m、速度 0.9）覆盖，等部署验证。验证：`test_post_calib_lateral_recovery.py` 40 项通过；`py_compile` 通过。未部署、未编译。

- **校准后回线的收敛阈值、超时与交接判据按现场数据重调**：12-09 全天 7 次触发里**没有一次**真正收敛到 `POST_CALIB_LATERAL_RECOVERY_EXIT_M=0.06`——6s 只走 0.60~1.00m、横向改善 0.03~0.08m（12-09 15:36 甚至从 −0.34 恶化到 −0.496），走的是"失败→内部重试→(≤0.50)交接"或"(>0.50)重试耗尽→HOLD+128"（15:39:58 就是后者）。改动三项：① `EXIT_M` 0.06→**0.12**，让"接近收敛"能判定成功；② `TIMEOUT` 6.0→**9.0s**、`SPEED_SCALE` 0.7→**0.9**，给"先转蟹行角再走"的回线留出实际位移；③ 交接新增第二条通道：原来只认 `|err| ≤ POST_CALIB_RELEASE_LATERAL_M(0.50)` 且优于初始误差，现在补充"改善量 ≥ `POST_CALIB_HANDOFF_MIN_IMPROVE_M(0.05)` 且 `|err| ≤ POST_CALIB_HANDOFF_MAX_LATERAL_M(0.60)`"，避免从 0.60m 起步、已改善到 0.55m 的滑移被"必须降到 0.50 以下"憋成 HOLD。调整后三档关系为 `exit 0.12 < release 0.50 < handoff 上限 0.60`，各区域的 `post_calib_lateral_recovery_trigger_m` 仍可独立配置（>0.60 才触发）。验证：`test_post_calib_lateral_recovery.py` 39 项通过（交接用例改按新契约断言 0.60/0.90 放行、0.61 与改善 0.03 不放行；两个超时用例改为按 `POST_CALIB_LATERAL_RECOVERY_TIMEOUT` 常量推算，不再硬编码 7s）；`test_post_calib_handoff_hysteresis`、`test_resume_gate_feedback_stale`、`test_degenerate_escape`、`test_geofence_latch_behavior`、`test_geofence_recovery_behavior` 合计 106 项通过；`test_waypoint_tracking_recovery.py` 维持既有 52 failed/37 passed；`py_compile` 通过。**008 的 0.60 暂不撤回**：必须与本代码一起部署并重启（运行进程仍是不含这些改动的旧映像），否则路线重载后自激会复现；重启验证通过后再把 `008-3Bay-M.yaml` 的 `post_calib_lateral_recovery_trigger_m` 删掉回默认 0.30。未部署、未编译。

- **校准后回线交接加滞回，断开"回线↔放行"自激（下次发版）**：交接放行门限 `POST_CALIB_RELEASE_LATERAL_M=0.50` 可能高于按区域配置的触发阈值（如默认 0.30），交接后的残差仍在触发带内，下一拍必然重新启动回线——10:19 现场就是这样连续两轮、每轮 6 s 只走 0.7~0.8 m，误差 −0.30→−0.332→−0.327，而交给 Stanley 后 5 s 收敛到 −0.061 m。新增 `POST_CALIB_RECOVERY_RETRIGGER_MARGIN_M=0.05` 与 `_post_calib_retrigger_allowed()`：交接时记录 `post_calib_handoff_waypoint_idx` / `post_calib_handoff_lateral_abs`，同一航点内必须比交接时的误差再恶化 0.05 m 以上才允许重新触发；换航点或精确收敛（`|err| ≤ POST_CALIB_LATERAL_RECOVERY_EXIT_M` 且样本达标）时清除记录。触发分支追加该判定，`current_waypoint_idx` 用 `getattr` 取以兼容只桩测试。验证：新增 `test_post_calib_handoff_hysteresis.py` 10 项通过（含现场工况 −0.327→−0.330 必须抑制、恶化 0.06 m 放行、换航点放行、误差不可用放行、触发分支与交接记录的源码契约）；`test_post_calib_lateral_recovery.py`、`test_post_calib_handoff_hysteresis.py`、`test_resume_gate_feedback_stale.py`、`test_degenerate_escape.py`、`test_geofence_latch_behavior.py` 共 **107 项通过**（`test_post_calib_lateral_recovery.py` 的方法表补入 `_post_calib_retrigger_allowed` 后由 17 项失败转为全通过）；`test_waypoint_tracking_recovery.py` 维持既有 52 failed/37 passed。`py_compile` 通过。未部署、未编译、未实车验证。

- **`12-3Bay-M-S-117-127-84_start` 校准后回线触发阈值抬到 0.60m，断开"回线↔放行"自激**：10:19 现场在 `008-3Bay-M` 航点 22→23 段反复启停。链条：航点 22 校准 `跳过最终回位，偏差0.28m`（`CALIB_POSITION_DRIFT_TOLERANCE=1.0` 放行）→ 进段首拍 `recover_lat=-0.296m` → 1 s 后 `-0.30m > 触发阈值0.30m` 启动回线 → 6.0s 只走 0.78m、误差反而从 −0.30 变到 −0.332，超时失败并 PAUSE → 内部重试立刻再次触发（−0.33 > 0.30）→ 第二个 6s 走 0.69m、误差 −0.327，因 `|err| ≤ POST_CALIB_RELEASE_LATERAL_M(0.50)` 且优于初始而"交接成功"→ 但 0.327m 仍大于触发阈值 0.30m，下一拍必然再触发，形成启停循环。回线 6s 只够把车摆到 18° 蟹行角（`recover_corr=+18.4°`，v=0.12m/s，w=−0.079rad/s），而交接给 Stanley 后 5s 即收敛到 `lat_err=-0.061m`，说明该段回线为负收益。根因是阈值关系不成立：交接放行 0.50m > 触发 0.30m，放行后的残差仍在触发带内。现按区域把 `post_calib_lateral_recovery_trigger_m` 设为 **0.60**（大于放行阈值，断开自激），让 0.30~0.33m 的残差直接由 Stanley 收敛；该段与 010 的 `bridge-16-15-end` 处理一致。通用防自激（交接后滞回）作为下次发版的代码修复，不在本次配置改动内。验证：`008-3Bay-M.yaml` 12 个区域 `yaml.safe_load` 通过，重跑 `batch_generate_paths.py` 14/14 成功，`008-3Bay-M.txt` 第 3 行生成 `#@post_calib_lateral_recovery_trigger_m={"areas":{"12-3Bay-M-S-117-127-84_start":0.6}}` 且第 32 行区域注释与之一致，路线仍为 109 点、序号连续。未编译、未实车验证。

- **`008-3Bay-M.yaml` 把 `_start` 后缀改到路线首段并重跑批量生成**：`008-3Bay-M` 的实际串联顺序是 `bridge-10-11 → 12-3Bay-M-S-117-127-84 → 11-3Bay-M-N-115-114-113 → bridge-11-10_stop`，原配置把后缀标在第二个区域上，现改为首段 `12-3Bay-M-S-117-127-84_start`、末段 `11-3Bay-M-N-115-114-113`，与其他 `00x` 路线「首个清扫区域带 `_start`」的命名一致。重跑 `batch_generate_paths.py` 14/14 成功：`008-3Bay-M.txt` 与 `full.txt` 各 2 行区域注释改名，`008-3Bay-M.fence.json` 18 行 `name`/`from_area`/`to_area` 改名；航点坐标、航向、点数及其他路线均无变化。本地提交，未编译、未部署、未实车验证。


## 2026-12-09

- **`010-Silo-Slope.yaml` 保留标定点侧移并重跑批量生成，010 路线恢复 116 点**：`bridge-16-15-mid_start` / `bridge-15-16-end` 增加 `edge_distance_lon: [0.2, -0.2]` / `[-0.2, 0.2]`，把两个门架的标定点沿横向各让 0.2 m；`bridge-15-16-mid_stop` 保持 `post_calib_lateral_recovery_trigger_m: 0.6`，并把当天「按区域收到 0.15 后 0.22 m 残差触发回线、1.20 m 走廊内前向回线被围栏阻断、退回锚点超时、最终 `post_calib_lateral_recovery_failed → geofence_recovery_path_blocked` 死锁」的结论写成注释留在配置里，避免再被当成参数问题反复调。重跑 `batch_generate_paths.py` 14/14 成功：`010-Silo-Slope.txt` 由 36 点恢复为 **116 点、序号 1–116 无缺失**（16:46 那次只生成 36 点、缺 23–102），航点 7/8/9/107/108/109 因侧移各变化 ≤0.2 m、航向微调 0.03°，`#@post_calib_lateral_recovery_trigger_m` 生成为 `{"bridge-16-15-end":0.6,"15-94-143-92":0.5,"bridge-15-16-mid_stop":0.6}`。同时刷新 `full.txt` 与 `tools/nav_preview/nav_track.html`（日志预览内嵌 DATA 随路线/围栏重算）。验证：按 0.25 m 步长逐段判定，**115 段全部落在允许区内（0 段越界）**；各航点出向方位与航向字段的最大偏差 **0.36°**（航点 109→110），无此前 22→103 那种 21.7° 失配。未编译、未部署。

- **围栏阻断增加"退化退让"：起点已在余量带内时先短距离退出再重新规划**：15:36 现场 `bridge-16-15-end_mid` 停机点的围栏余量只有 **0.082 m**（要求 `geofence_recovery_clearance_m=0.15`），而 `segment_allowed_with_clearance()` 的采样包含起点，任何候选段在第一个采样点就失败——用真实围栏实算 **24 个方向 × 2 m 全部被拒**，与朝向无关；节点因此在 `geofence_recovery_path_blocked` 里空转 83 秒（`路径阻断几何变化重试未通过（blocked）` 20 条、`阻断几何未变化` 0 条，`retry_count` 停在 1/3 永远不升级）。新增退化退让：当 `pause_reason=geofence_recovery_path_blocked` 且当前点余量 < 要求值时，先规划一段 **0.30~0.50 m** 的短退让，**该段单独用 `DEGENERATE_ESCAPE_CLEARANCE_M=0.05` 判定**，但**终点必须恢复到 0.15 m 余量**，完成后清除阻断态重新规划。方向候选优先沿航段反向，再按 ±30° 展开；现场该处边界与航段平行（沿 185°/5° 退让余量恒为 0.094 m），因此会退化为横移——实算选中 **205°/0.30 m**，终点余量 **0.188 m**，退让后同样 24 个方向有 12 个可行。执行：`_service_degenerate_escape()` 用航向 P 控制（先原地转到退让方位再低速直行），退让期间把 `nav_state` 暂时切出 `PAUSE`（`_publish_motor_speed` 在 PAUSE 下强制清零，否则轮速发不出去），每拍由 `_service_geofence_path_retry()` 提前 return，主循迹生成器不推进；任一 IO 触发立即中止回 PAUSE，超时 12 s，最多 2 次，定位/定向非 Fixed、IO 断流或次数耗尽都不发起。挂在 `_service_geofence_path_retry()` 最前，并用 `getattr` 取方法保持既有只桩测试可用。验证：新增 `src/rtk_nav/test/test_degenerate_escape.py` 18 项通过（现场点余量、方案存在性与终点余量、最短距离优先、方向候选顺序与纯倒车兜底、准入四类拦截、start/finish/abort 状态、旋转/直行/到点完成/边界中止/超时中止）；围栏与门控相关 `test_geofence_recovery_behavior`、`test_geofence_latch_behavior`、`test_geofence_segment_recovery`、`test_resume_gate_feedback_stale`、`test_boundary_io_timeout`、`test_rtk_timeout_recovery`、`test_waypoint_slip_recovery` 共 148 项通过，仅 `test_resume_gate_requires_heading_and_lateral_convergence` 失败（§上文已记录：HEAD 同样失败）。配图：`docs/images/geofence_block_1537.png`（退让前 0/24）、`docs/images/degenerate_escape_1537.png`（退让 0.30 m 后 12/24），脚本 `tools/plot_geofence_block.py`、`tools/plot_degenerate_escape.py`。未部署、未编译、未实车验证。

- **低电量应急续扫改为严格手动 RESUME → ENABLE → AUTO**：上一版（`744056d`）在 AUTO 处理内从 `DISABLE` 自动 `ENABLE`，现场认为不安全。现要求现场手动依次执行 `RESUME`、`ENABLE`、`AUTO_CLEANING`：`_prepare_manual_resume_auto_entry` 在 RESUME 后若底盘不是 `ENABLE` 直接拒绝 AUTO 并提示先手动 ENABLE；只有 `ENABLE` 状态下才放行 AUTO 并置位低电量 override。`RESUME` 仍要求底盘 `DISABLE`/`ENABLE`，`HOLD` 下先切 `DISABLE`；其他 `DISABLE→AUTO` 守卫不变，代码中不再有自动使能。验证：`motor_control.py`、`test_low_battery_cleaning.py` `py_compile` 通过；`git diff --check` 通过；`test_low_battery_cleaning.py` 的 manual_override 用例需在机器人环境运行（本机缺 rclpy）。本地提交，未部署、未实车验证。

- **低电量报警后支持手动 RESUME + AUTO 应急续扫**：`should_pause_auto_cleaning_for_low_battery` 增加 `manual_override`；`RESUME` 命令置位 `_manual_resume_pending`，随后的 `AUTO_CLEANING` 由 `_prepare_manual_resume_auto_entry` 在底盘 `DISABLE` 时自动 `ENABLE`（常规 `DISABLE→AUTO` 仍然禁止），AUTO 接受后 `_commit_manual_resume_auto_entry` 才置位 `_low_battery_manual_override`，低电量回调不再切 HOLD，任务可继续到 COMPLETED；手动 HOLD/DISABLE/START/LOADING 或 COMPLETED 清除 override，恢复 20% 保护。仅手动 RESUME + AUTO 触发，不做自动恢复。验证：`test_low_battery_cleaning.py` 新增 manual_override 用例（本地缺 rclpy 无法收集，机器人环境运行）；`motor_control.py` 与测试 `py_compile` 通过；`git diff --check` 通过。本地提交，未部署、未实车验证。

- **电池 SOC 改为标准 13S 三元曲线（39.0 V=0%），20% 低电量阈值保持不变**：上一版把 42.9 V 归一为 0%，相当于把 `39.0–46.5 V` 压进底部 20%，20% 点被抬到 47.0 V，电池有一部分容量释放不出来。现恢复标准 NCM 静置 OCV：`39.0 V=0%`、`42.9 V=6.7%`、`46.54 V=20%`、`48.1 V=40%`、`49.4 V=60%`、`51.09 V=80%`、`52.26 V=90%`、`54.6 V=100%`；`46.8–48.1 V` 斜率约 13.1 %/V（原始表 21.5、平坦表 8.5、42.9 V 归一表 14.6）。`AUTO_CLEANING_LOW_BATTERY_THRESHOLD` 与 launch 的 `auto_cleaning_low_battery_threshold` 均保持 `20.0`，未改阈值；20% 对应 `46.54 V`（3.58 V/cell），比 42.9 V 归一表的 47.0 V 低 0.46 V，可多释放约 6.7 个点的容量。按同一 `09:12:57` 起点回放 09:12–15:51：标准曲线终点 28.9%，42.9 V 归一表 24.2%，平坦表 41.5%，原始表 31.4%。保留 `soc_rate_limits` 静置只加快向上、向下仍 `0.02 %/s` 的修正。验证：`test_charging_bms.py` 13 项通过（更新标准曲线锚点、20% 点、平台斜率与单调用例）；`charging.py`、测试文件 `py_compile` 通过；`git diff --check` 通过。本地提交，未部署、未实车验证。

- **电池 SOC 切换为经典 13S 三元曲线，42.9 V 作为 0% 过放保护点**：按现场要求放弃 12-09 的平坦化标定（`95fc3d1`），改用经典 13S NCM 静置 OCV（3.60 V 标称，0/10/…/100% 对应 39.0→54.6 V），并归一到 `42.9 V=0%`、`54.6 V=100%`。新表 `44.85 V=3.6%`、`46.54 V=14.3%`、`47.45 V=25.0%`、`48.1 V=35.7%`、`49.4 V=57.1%`、`51.09 V=78.6%`、`52.26 V=89.3%`、`54.6 V=100%`；`46.8–48.1 V` 斜率约 14.6 %/V（平坦表 8.5，旧表 21.5），47–48 V 不再被压平。20% 低电量点回到约 `47.0 V`（比原 46.8 V 略保守；平坦表曾到 45.1 V）。按同一 `09:12:57` 起点回放 09:12–15:51：经典曲线终点 24.2%，平坦表 41.5%，原始表 31.4%——经典曲线显示最低、保护最保守；`48.15→47.29 V` 显示掉 14 个点（现场 1 Hz 积分约 7 点，差异保留，后续用 BMS 剩余容量或静置 OCV 标定确认）。保留 `soc_rate_limits` 静置只加快向上、向下仍 `0.02 %/s` 的修正。验证：`test_charging_bms.py` 13 项通过（更新为经典曲线锚点、平台斜率、42.9 V 0% 锚点与单调用例）；`charging.py`、测试文件 `py_compile` 通过；`git diff --check` 通过。本地提交，未部署、未实车验证。

- **电池 SOC 电压曲线按 12-09 实测重标定 47–48 V 段，静置不再加速向下修正**：12-09 监测 140,994 行显示，15:18:22 静置 `48.15 V / 52.2%` 到 15:51:03 `47.29 V / 31.2%` 只用了 `0.886 Ah`（约可用容量 7%），显示却掉 `21.0` 个点；原因是查表 `46.8–48.1 V` 段把 `20→48%` 压在 1.3 V 内（21.5 %/V），是相邻段 7.7–9.2 %/V 的 2.3 倍，且 12-07 为保住 20% 点保留的旧低端拐点与 `48.1 V=48%`、`53.5 V=97%` 两个标定点自相矛盾。现把低端三点按同一 ~9 %/V 线改为 `44.2 V=12%`、`45.5 V=24%`、`46.8 V=37%`，`48.1 V=48%`、`53.5 V=97%`、`54.3 V=100%` 不变，`46.8–48.1 V` 降为 8.46 %/V，全表最大段斜率 10.0 %/V，曲线单调。按同一 09:12:57 起点回放 09:12–15:51：旧表终点 31.4%，新表 41.5%，与全天约 `-6.0 Ah`、充电 `+5.8 Ah` 反推的 ~11.5 Ah 一致。另修静置修正：`soc_rate_limits` 静置时只把向上速率提到 `0.05 %/s`，向下仍用带载 `0.02 %/s`；现场 15:36:31–15:38:37 两分钟只用了 0.04 Ah 却掉 4.8 个点的“停车反而掉得快”现象，回放降为 1.0 个点。验证：`test_charging_bms.py` 12 项通过（新增 47 V 段斜率、全表单调与最大斜率、静置下降速率用例）；`charging.py`、测试文件 `py_compile` 通过；`git diff --check` 通过。**副作用**：低端曲线抬高后，`auto_cleaning_low_battery_threshold=20%` 对应电压由 46.8 V 变为 ~45.1 V（旧表 46.8 V 的 20% 按新曲线相当于 37%），如需保持原 46.8 V 保护点应同步上调该阈值。本地提交，未部署、未实车验证。

- **人工接管确认改为按间隔重发 + 恢复门控增加反馈停发静止兜底**：现场 17:00 `waypoint_recovery_diverge` 后一直无法恢复。链条有两处：① `_note_manual_takeover` 记录手动操作后由 `_service_manual_takeover` 在底盘停稳时发一次 `CONFIRM`，发布后立即清掉 pending，而 HOLD 后 0.2s 发出的这次确认被导航节点以“请保持HOLD并等待底盘停稳反馈”拒绝，之后不再重发（后续 MQTT `FORWARD` 又把车动起来），于是 `manual_intervention_seen` 始终为 False。现在保留 pending，按 `MANUAL_TAKEOVER_RETRY_INTERVAL_SEC=1.0` 重发、上限 `MANUAL_TAKEOVER_MAX_ATTEMPTS=8` 次，耗尽后打一条 warn 并保持 HOLD 等新的手动操作；新的手动操作会把次数与时间戳清零重新计。② 确认被接受后仍报 `[恢复门控] 人工暂停恢复未通过（blocked）`：`_motion_resume_gate` 只按 `/motor/drive_twist` 接收时效（`RESUME_DRIVE_FEEDBACK_MAX_AGE=0.5`）判定，而静止时电机不再刷新采样戳、该消息可能停发，接收时间越来越旧即永久 blocked；`_boundary_chassis_stopped()` 早有接收时间兜底，恢复门控却没有。现在当接收时效超限时调用新增的 `_resume_gate_feedback_stale_allowed()`：仅在“底盘保持 HOLD + 最后一条实测线速度 ≤0.01m/s 且角速度 ≤0.05rad/s + 已下发过停车指令”时放行，其余情况（不在 HOLD、反馈非零、非有限值、无停车时刻）继续 blocked；放行时按 3s 节流打一条 warn。验证：新增 `src/rtk_nav/test/test_resume_gate_feedback_stale.py`（10 项）与 `src/motor_control/test/test_manual_takeover_ack_retry.py`（9 项）共 19 项通过；`test_waypoint_slip_recovery.py` 的 AST 方法表补入两个新方法并把“反馈接收时间”用例更新为新契约（停发+可证静止放行、不在 HOLD/非零速仍阻断），该文件 76 项通过、仅 `test_resume_gate_requires_heading_and_lateral_convergence` 失败，已用 `git show HEAD` 版本对照确认该失败与本次改动无关（HEAD 同样失败，属 `POST_CALIB_RELEASE_LATERAL_M` 由 0.15 提到 0.5 后的过期断言）；`test_waypoint_tracking_recovery.py` 在 HEAD 与本次改动下均为 52 failed/37 passed；`motor_control` 全量 393 passed/19 failed（均为缺 rclpy/ament 的既有失败，`test_low_battery_cleaning.py` 收集错误同因）；相关文件 `py_compile` 通过。**未部署、未编译、未重启、未实车验证**，仅本地工作副本改动。

- **桥架门架窄道入口的回线触发阈值按区域收紧到 0.15m**：12-08 把 `bridge-16-15-end` / `bridge-15-16-mid_stop` 的 `post_calib_lateral_recovery_trigger_m` 设为 `0.6`，当日结论只覆盖 `bridge-16-15-end`（T 型路口 0.44m 可放行）；12-09 现场证明该值用在两个门架窄道（`bridge-15-16-mid_stop`、`bridge-16-15-mid_start`，均约 2.5m 长、围栏只有 ±0.6m / 1.20m 宽）上是错的。`010-Silo-Slope` 15:42 在航点 106→107 以 **0.29~0.36m** 入口横向残差直接进窄道（`recover_lat=+0.292m`，小于 0.6m 故未触发回线），行驶中甩尾 17° 后再校准，距出口 0.4m 处 `mid_left`+`mid_right` 同时触发 → 后退 0.52m 脱困 → 越点 0.28m 后按 **0.23m 基线**算出“指向航点方位”−144° 原地掉头 → 撤退规划又选 `mode=FORWARD`/`target=-48.5°`、`-90.4°`，`mid_right`/`back_right` 反复触发，2.53m 走了 **2 分 40 秒**，横向偏移峰值 0.92m（超允许带 0.32m，因 `bridge-15-16-mid_stop_to_bridge-15-16-end` 连接走廊重叠未锁存）。同日 15:25 在 `bridge-16-15-mid_start` 出现同样两侧触发，3 个矫正周期耗尽后 `boundary_cycle_exhausted` 转 HOLD。改动：`config/010-Silo-Slope.yaml` 中 `bridge-15-16-mid_start` 新增、`bridge-15-16-mid_stop` 由 `0.6` 改 `0.15`；`cleaning_path/010-Silo-Slope.txt` 与 `cleaning_path/full.txt` 的 `#@post_calib_lateral_recovery_trigger_m` 同步为 `{"bridge-16-15-end":0.6,"15-94-143-92":0.5,"bridge-15-16-mid_stop":0.15,"bridge-16-15-mid_start":0.15}`。语义不变：`_post_calib_lateral_recovery_trigger_for_current_area()` 只用 `abs(lateral_error) > trigger` 判断是否启动，与放行阈值 `POST_CALIB_RELEASE_LATERAL_M` 独立；回线收敛仍要求 `POST_CALIB_LATERAL_RECOVERY_EXIT_M=0.06` 连续 3 个可信样本，超时 6s、最大 2.0m，未精确收敛时按 `_post_calib_recovery_handoff_allowed`（≤0.5m 且优于初始误差）交接，否则回线失败 → 内部重试 → 耗尽转 HOLD 并锁存 128。验证：本地与 `forlinxfrp` 两份 `010-Silo-Slope.txt`、`full.txt` 的指令 JSON `json.loads` 通过，`010-Silo-Slope.yaml` 11 个区域 `yaml.safe_load` 通过（两者阈值均为 0.15）；未运行 `batch_generate_paths.py`，未重新生成路线与围栏，未编译、未重启、未实车验证。远端备份：`010-Silo-Slope.txt.bak_20261209163902_pre_trigger`、`full.txt.bak_20261209164127_pre_trigger`、`010-Silo-Slope.yaml.bak_20261209164127_pre_trigger`。**当日晚已回退**：16:56 现场把 `010-Silo-Slope` 起点接入完成后，首个航点校准只到 `位置偏差0.17m`，进段瞬时横向残差 0.22m 即触发回线；而 1.20m 走廊内前向回线需要全程 `geofence_recovery_clearance_m=0.15` 的围栏余量，`_start_post_calib_lateral_recovery` 直接判 `前向回线被围栏阻断`，兜底退回锚点时锚点与当前点几乎重合（航点 0 距车 0.05~0.2m），`撤退P1` 得原地转 79°、`撤退P2` 3s 内 `返回锚点超时`，回线失败后内部重试又走同一被阻断路线，最终 `slope_recovery_outside_allowed_region` → `geofence_recovery_path_blocked` 且“阻断几何未变化”，车辆无法继续。即该阈值在此处不是过严而是无解：任何低于实际残差的阈值都会把可放行偏差变成硬停。故 `010-Silo-Slope.txt` / `full.txt` 的指令回退为 `{"bridge-16-15-end":0.6,"15-94-143-92":0.5,"bridge-15-16-mid_stop":0.6}`，`010-Silo-Slope.yaml` 删掉 `bridge-16-15-mid_start` 覆盖、`bridge-15-16-mid_stop` 恢复 `0.6` 并留下失败说明。同一位置的历史对照：12-08 的“0.44m 可放行”结论来自 `bridge-16-15-end` T 型路口，不适用门架窄道；15:25 该阈值保持默认 0.3 时 0.253m 不触发回线、直接进窄道后由 IO 三周期耗尽转 HOLD。入口精度需改由路线预对准航点或校准容差解决，不再依赖该阈值。远端备份：`010-Silo-Slope.txt.bak_20261209165746_pre_revert015`、`full.txt.bak_20261209165746_pre_revert015`。

- **进仓改为“磁条优先 + GPS 迟滞 + 锁定航向”，解决磁条已出现仍被 GPS 再对准抢走**：现场第一次 `LOADING` 在角度调整完成后 GPS 偏移 0.0305m（阈值 0.03m）被判为漂移并进入 `LOADING_POS_RECOVER`。该阶段每个周期都用 `bearing_to_target` 重算目标方位，而 3~5cm 基线上的方位由 RTK 噪声支配（日志里 `目标方位差` 从 −13° 漂到 −44°），车头被追着原地转，60s 后 `位置恢复超时`、`err=32`；期间磁条虽有信号也无法接管——旧接管条件要求中心样本，且位置恢复分支还要求 `yaw_stable_count>=2`，而该计数只在 `LOADING_TURN` 累加、进入位置恢复时清零，条件永远不可能满足。改动分三层：①接管判据统一为 `_magnetic_takeover_sample`：中心样本直接可用，边缘样本要求 `mask&0x3C`（阵列内侧有响应）且加权误差 ≤`magnetic_takeover_error_limit`(2.0)，纯最外侧单点（0x01/0x80 单点等，早期“边缘回正失败”工况）仍不接管；到点后阶段接管只要求连续 3 个可用样本 + 航向误差 ≤`magnetic_takeover_heading_tol`(5°) + 距进仓点 ≤`magnetic_takeover_max_dist`(0.30m)，不再用 `yaw_stable_count`，也不再要求 `≤0.03m` 的 GPS 精度。②再对准触发阈值由 `0.03m` 提到 `_pos_recover_gps_drift_limit=0.10m`（明显高于 2~3cm 的 RTK 抖动），并需连续 `_pos_recover_drift_confirm=2` 个样本超阈值才触发；恢复完成阈值改为 `_pos_recover_gps_drift_done=0.05m` 形成迟滞；重试耗尽后的放弃阈值放宽到 `0.30m`。③`LOADING_POS_RECOVER` 进入时用 `_lock_pos_recover_heading` 锁定一次目标航向（偏移 <`_pos_recover_bearing_trust_dist`(0.20m) 时直接用配置进仓航向，否则用当时的真实方位），`ALIGN_BEARING` 与 `MOVE_TO_TARGET` 不再逐周期重算方位，消除“越转越偏”的自激。另新增接管成功日志，带阶段、mask、距离和航向误差；进入位置恢复的告警会同时打印磁条未就绪的 `mask` 和样本计数，便于现场定位。验证：`test_loading_gps_magnetic_handoff.py` 与 `test_loading_turn_and_magnetic_recovery.py`、`test_manual_loading_approach_point.py`、`test_loading_active_timer.py` 共 81 项通过（新增覆盖边缘可跟踪/纯外侧不可跟踪、接管不依赖 `yaw_stable_count`、单帧不触发再对准、阈值与判定顺序契约、锁定航向）；`motor_control` 其余用例保持既有通过集，19 项 Windows 本地因缺 `rclpy`/`ament` 的失败与改动前一致。未提交、未部署、未实车验证。

## 2026-12-08

- **运行日志预览移除底图并提高最大缩放**：页面去掉“底图透明度”控件、`DATA.image`/`imageOverlay` 渲染，删除 `--background`、`--calibration` 参数及对应的仿射投影/底图渲染代码，仅保留完整轨迹、期望路线、围栏和 PAUSE/故障标记；Leaflet 地图最大缩放由 6 级提高到 12 级。`README.md` 与 `docs/nav_log_preview_tutorial.md` 同步。验证：`tools/test_plot_nav_log.py` 4 项通过；重新生成的页面内嵌 JS `node --check` 通过，页面不再包含底图或透明度控件。

- **运行日志预览标题精简与局域网访问**：页面默认标题由“RTK 运行轨迹与围栏分析”改为“RTK 运行轨迹分析”，重新生成的 `tools/nav_preview/nav_track.html` 和 `rtklog/nav_track.html` 同步更新。`start_nav_log_preview.bat` 改为默认监听 `0.0.0.0:8767`，启动前检测端口：已有 `0.0.0.0`/`::` 监听则复用，仅本机监听则停止后重启，被其他程序占用则报错退出；启动后打印本机、同一 WiFi、Tailscale 三类访问地址并检查防火墙放行规则；支持 `NAV_PREVIEW_NO_BROWSER`、`NAV_PREVIEW_NO_PAUSE` 控制自动打开浏览器和结束暂停。验证：页面重新生成后标题正确，旧标题不再出现在生成的页面中；批处理未实际启动验证。

- **运行日志预览支持手机访问与侧栏收起**：`tools/plot_nav_log.py` 页面在宽度 ≤`760px` 时改为地图全屏、侧栏作为左侧抽屉默认收起，右上角新增 `☰` 按钮展开/收起，展开时显示半透明遮罩，收起/展开后调用 `map.invalidateSize()` 重新计算地图尺寸；桌面布局保持不变。手机通过 Tailscale 打开时可看到完整轨迹，筛选和图层功能仍可使用。验证：`tools/test_plot_nav_log.py` 4 项通过；默认日志重新生成页面，含 `sidebar-toggle`、`sidebar-backdrop` 和移动端媒体查询。

- **运行日志预览生成完整轨迹与 PAUSE 筛选**：`tools/plot_nav_log.py` 的页面模板补齐 `rtklog/nav_track.html` 已有功能：用全部导航/底盘心跳样本生成 `full_track` 深色实线图层（替代原按状态着色的行驶段），路线改为白色描边加彩色虚线期望轨迹，PAUSE 记录新增关键词搜索、原因下拉筛选和匹配条数提示，图层开关只刷新对应图层。`start_nav_log_preview.bat` 生成的 `tools/nav_preview/nav_track.html` 现与参考页一致。验证：`tools/test_plot_nav_log.py` 4 项通过；默认 6 个日志重新生成，页面内嵌 JS 与参考页逐行一致，仅标题下的日志摘要文案不同。

- **校准后回线触发阈值与桥架围栏支持按区域覆盖**：新增 YAML 区域键 `post_calib_lateral_recovery_trigger_m`，`batch_generate_paths.py` 生成 `#@post_calib_lateral_recovery_trigger_m={"areas":{...}}` 元数据，`rtk_nav` 加载后优先使用当前航段区域的阈值，未配置区域回退到运行时全局参数。`010-Silo-Slope.yaml` 的 `bridge-16-15-end` 和 `bridge-15-16-mid_stop` 设为 `0.6`，使现场已验证可直接放行的 0.44 m 横向偏差不再触发回线/128；其他区域仍保持 0.3。`full.txt` 汇总保留该元数据。同时支持区域级 `bridge_expansion_radius_m` / `bridge_turn_pad_radius_m`：`build_geofence_payload` 按桥架名应用覆盖，上述两个桥架设为 `0.6/0.6`，12-07 打滑位置沿桥架方向 0.5~2.0 m 的直线段均落在围栏内。验证：`test_route_sync.py`、`test_post_calib_lateral_recovery.py`、`test_legacy_geofence_geometry.py` 共 65 项通过；`batch_generate_paths.py`、`geofence_geometry.py`、`rtk_nav.py` 的 `py_compile` 通过；batch 重新生成 14/14 成功。本地修改，未提交、未部署。

- **电池 SOC 跨重启持久化**：`charging_485_node` 每 `5s` 或 SOC 变化 ≥`0.5%` 时原子写入 `~/.ros/battery_soc_state.json`；启动时若文件有效且年龄 ≤`600s` 则恢复上次 SOC，否则按电压重新初始化。用于消除整机 launch 重启后 SOC 从充电端电压重新初始化造成的大幅跳变（12-07 14:52 现场 `-29.2%`）。新增 `battery_soc_state_file`、`battery_soc_state_max_age`、`battery_soc_save_interval` 参数，`run.launch.py` 同步。验证：`test_charging_bms.py` 9 项通过（新增状态新鲜度窗口用例）；`charging.py`、测试文件和 launch 的 `py_compile` 通过；`git diff --check` 通过。本地提交，未部署。

## 2026-12-07

- **13S 15Ah 电压-SOC 曲线按满充数据重标定**：确认电池为 13S 15Ah 后，按完整充电 `7.47Ah`（对应 `49.8%`）和静置电压 `48.05V -> 53.5V` 重新标定。原分段曲线把 `48V` 映射为 `30%`、`53.5V` 映射为 `96%`，与 15Ah 充电量不符；纯线性拟合虽然能对齐中段，但会把 `AUTO_CLEANING` 的 20% 点从 `46.8V` 拉到 `45.1V` 并高估低端电量，因此保留原低端拐点（`42.9~46.8V` 对应 `0~20%`），只把中段和满充端点校准为 `48.1V=48%`、`53.5V=97%`、`54.3V=100%`。库仑积分不启用，保留电压法、静置回正和 `5.0A` 冻结。验证：`test_charging_bms.py` 8 项通过；`charging.py` 的 `py_compile` 通过；`git diff --check` 通过。本地修改，未提交、未部署。

- **导航暂停状态统一携带原因，过滤过期PAUSE**：现场人工确认并重新 AUTO 后，生成器本地状态仍停留在旧 PAUSE，而共享 `nav_context` 已由 AUTO 航向门控/人工恢复切到其他状态且 `pause_reason` 已清空；下一拍仍发布无原因的 `PAUSE`，底盘记录“人工介入暂停: unknown”并切 HOLD。现在 `publish_nav_state` 在 PAUSE 原因为空时：若共享 `nav_context.nav_state` 已不是 PAUSE，直接丢弃这条过期状态；若仍是 PAUSE，则按 `unspecified_pause` 发布并写回上下文，该原因归入人工介入集合（`auto_resume=false`），不再出现无原因 PAUSE。验证：`test_nav_pause_protocol_contract.py` 17 项通过（新增 3 项）；回线/门控/围栏相关 101 项通过；`py_compile` 通过。未部署、未实车验证。

- **校准后回线被围栏阻断时自动回锚点恢复**：现场 `010-Silo-Slope` 在 `bridge-16-15-end` T 型路口原地转 93° 后侧滑 0.43m，垂直偏差 0.40m 被带到下一航段；横向回线要求全程 0.15m 余量，而机器人离边界仅约 0.10m，且沿路径方向 0.2m 即出围栏，所有前向候选被拒，重复 AUTO 无法恢复。现在回线判定为 `blocked` 时，若上一航点（线段起点/转向垫中心）距离 ≤1.0m、起点在围栏内、整段解析覆盖且锚点余量 ≥`geofence_recovery_clearance_m`，先停止滚刷并用现有撤退生成器短距离回到锚点，每个航点限一次；返回期间逐帧检查位置仍在允许区域，成功清除回线终态并在实际前进 0.10m 后恢复滚刷，失败才进入原有 HOLD/128 流程。检查使用 `segment_allowed_by_payload` 和端点余量，不进入异步路径规划进程。验证：`test_post_calib_lateral_recovery.py` 36 项通过（新增 4 项）；围栏回边/锁存与边缘停刷 72 项通过；`test_waypoint_tracking_recovery.py` 保持 37 项既有失败/52 项通过；`py_compile` 通过。未部署、未实车验证。

- **斜坡区域边缘转向滚刷反向助力**：新增按区域配置的 `edge_turn_brush`，`010-Silo-Slope.yaml` 的 `15-94-143-92_start` 设为 `reverse`。路径生成器（`batch_generate_paths.py` 与 `full_path_planner_dense.py`）把配置写成路线元数据 `#@edge_turn_brush={"areas":{"15-94-143-92_start":"reverse"}}`；`rtk_nav` 加载后仅在该区域航点终点的边缘转向校准期间、且轮速非零时，把两路滚刷按正常清扫转速的相反数下发，其余区域和未配置 reverse 的区域继续停刷。已同步更新 `010-Silo-Slope.txt` 和汇总 `full.txt` 的元数据。验证：`test_edge_turn_segmented_brush.py` 4 项通过（含新增按区域生效、反向运转用例）；`test_route_sync.py` 9 项通过；三个改动 Python 文件 `py_compile` 通过；`git diff --check` 通过。未部署、未实车验证。

- **电压法 SOC 增加静置回正，内阻维持 0.13Ω**：现场 1Hz 监测 4.5 分钟（平均 `-4.6A`）显示放电电流阶跃的内阻约 `0.10~0.13Ω`，充电阶跃的 `0.17~0.27Ω` 含极化与充电器侧影响，因此 `battery_internal_resistance` 维持 `0.13Ω`；新增 `battery_soc_rest_current`（默认 `1.0A`）和 `battery_soc_rest_rate`（默认 `0.05%/s`），静置时上下双向同速校正，使电量在数分钟内收敛到静置电压，缓解 5A 冻结后显示比开路电压高约 `7~9%` 的滞后；带载仍保持原 `0.2%/s` 向上、`0.02%/s` 向下和 `5.0A` 放电冻结。验证：`test_charging_bms.py` 8 项通过（含静置/带载速率选择）；`charging.py`、测试文件和 launch 的 `py_compile` 通过；`git diff --check` 通过。本地修改，未提交、未部署。

- **电池 SOC 回退电压法，放电冻结阈值改为 5.0A**：现场部署库仑积分后，充电中 `53.76V / +3.41A` 时显示 `68.5%`，按内阻补偿电压法应接近 `95%`，电压与电量明显不匹配，且随充电持续偏差增大。现恢复原有电压估算和 `should_hold_soc_for_discharge` 冻结逻辑，删除 `coulomb_soc_step`、`update_soc_estimate`、`should_anchor_soc` 及 `battery_soc_rest_current`、`battery_capacity_ah`、`battery_soc_max_integration_interval`、BMS 标称容量解析；`battery_soc_hold_current` 的节点默认值和 launch 配置由 `2.5A` 改为 `5.0A`，仅放电电流超过 5A 时暂停电压法更新，其余负载继续按内阻补偿电压更新。验证：`test_charging_bms.py` 9 项通过；`charging.py`、测试文件和 launch 的 `py_compile` 通过；`git diff --check` 通过。已重新部署并重启服务，未实车验证。

- **电池 SOC 改为“大电流库仑积分 + 低电流静置电压校正”（已回退）**：原逻辑在放电电流超过 `battery_soc_hold_current`（2.5A）时完全冻结 SOC，清扫负载下电量长时间不更新；停载后再按 `0.02%/s` 向下收敛，表现为先长时间不变、随后连续大幅回落。现在从 BMS 基本帧解析标称容量（`data[10:12]`，10mAh 单位），大电流时按 `I×dt/容量` 库仑积分，电量持续变化且不受内阻压降影响；仅在 `|I| ≤ battery_soc_rest_current`（默认 1.0A）时用内阻补偿后的静置电压校正，沿用原滤波时间常数和上下限速率，抵消长期积分误差。新增 `battery_capacity_ah`（0 表示用 BMS 标称容量）和 `battery_soc_max_integration_interval`（默认 5s，串口掉帧时限制单次积分时长）；删除 `battery_soc_hold_current`，`run.launch.py` 同步更新。BMS 未提供容量且未配置容量时回退为原电压估算，但不再冻结，仅按限速收敛。验证：`test_charging_bms.py` 12 项通过（含大电流忽略压降、低电流电压校正、无容量回退用例）；`charging.py`、测试文件和 launch 的 `py_compile` 通过；`git diff --check` 通过。已部署；现场出现电压与电量明显不匹配，同日回退（见上一条）。

- **校准后横向回线默认 0.3m，超时/走满距离后按放行门限交接**：`post_calib_lateral_recovery_trigger_m` 默认由 `0.5m` 改为 `0.3m`（常量兜底同步 0.3）。现场转向后横向偏差触发回线，6s 内行驶 `0.85m` 把误差从初始值降到 `+0.214m`，但仍未达到 `0.06m` 精确收敛值，原逻辑判失败并 PAUSE/内部重试，形成反复启停；重试后 `0.214m` 低于触发阈值，普通 Stanley 把误差修正到 `0.01m`。现在回线超时或走满 `2m` 时，若 `|lat_err| ≤ POST_CALIB_RELEASE_LATERAL_M`（`0.5m`）且比初始误差有改善，则直接结束回线并交给 Stanley，不再失败/重试；滚刷保持关闭到重新产生前进位移。验证：`test_post_calib_lateral_recovery.py` 32 项通过（新增交接用例）；围栏/回线 84 项通过；`test_heading_recovery_gate_contract.py` 与 `test_segment_direction_recovery.py` 70 项通过、1 项既有装载器失败。已与 `77dcca8` 一起部署；未实车验证。

- **放开桥架回边 45° 转向限制，分段角度改为 45° 且 90° 掉头只停一次**：删除 `_segment_recovery_turn_blocked`、`waypoint_recovery_allow_bridge_pivot` 与 `bridge_recovery_heading_blocked` 终止路径；航点恢复的下一段选择不再拒绝桥架内大角度，交由 `_calibrate_with_boundary_retreat` 的现有分段校准处理；`CALIB_SEGMENT_TURN_DEG` 由 `30°` 调整为 `45°`，围栏自动回边的 TURN 阶段按同一分段角度拆段，每段到位后进入 `TURN_SETTLE` 停车确认，再继续下一段并最终进入 `SETTLE/DRIVE`。90° 掉头的中间停车由两次减少为一次。回边失败仍由逐段 IO 检查、逐帧围栏覆盖和恢复重试兜底。验证：围栏/回边、校准及分段相关 158 项通过（含新增 90° 分两段用例）；`test_raw_boundary_stop_contract.py -k feedback` 5 项通过；`test_waypoint_tracking_recovery.py` 37 项既有失败、52 项通过，失败集与阈值改动一致；`py_compile` 通过。未部署、未实车验证。

- **桥架航点前不再提前切到下一段航向**：现场 `006-SmallWarehouse` 航点 13/14（`bridge-4-6-end`→`bridge-6-8`）在 0.10~0.20m 区间把控制航向从进入航段 `+5.9°` 提前切到下一航段 `-95.8°`，触发约 102° 原地校准；随后新航段首帧又切回 `+5.9°`，到达前再次切到 `-95.8°`，形成多次角度重校准。现在 `_resolve_waypoint_control_heading` 仅在距航点 ≤`RTK_WAYPOINT_TOLERANCE`（0.10m）后才使用航点校准航向；0.10~1.00m 继续使用进入航段方向或目标方位，到点确认后只校准一次。正常航段仍按前进方向对准；后退仅用于显式桥架反向段或恢复流程。验证：`test_segment_direction_recovery.py` 桥架接近用例更新为 0.15m 保持进入航段、0.09m 才切航点航向；该文件 18 项通过、1 项既有装载器失败；`test_geofence_recovery_behavior.py` 单独 38 项通过；`test_waypoint_tracking_recovery.py` 37 项既有失败、52 项通过。未实车验证。

- **横向回线阈值放宽到 0.5m，修复静止状态停稳误判**：`POST_CALIB_RELEASE_LATERAL_M` 和 `POST_CALIB_LATERAL_RECOVERY_TRIGGER_M` 由 `0.15m` 放宽到 `0.5m`，`POST_CALIB_NEAR_POINT_LATERAL_TOLERANCE_M` 由 `0.20m` 调整到 `0.55m` 并保留 0.05m 抖动带；现场 `lat_err=-0.168m` 不再触发回线/HOLD。`BOUNDARY_DRIVE_FEEDBACK_MAX_AGE` 由 `0.25s` 放宽到 `0.5s`；`_boundary_chassis_stopped` 增加接收时间回退：静止时部分电机不再刷新反馈采样时间戳，允许使用停车指令后新收到的 `/motor/drive_twist`（接收不超过 0.5s 且线速度/角速度为零）确认停稳，解决 `rpm=0/v=0` 仍提示“底盘未保持HOLD或尚未停稳”而拒绝重新 AUTO 的问题。验证：`test_post_calib_lateral_recovery.py` 31 项通过；`test_raw_boundary_stop_contract.py -k feedback` 5 项通过。未部署、未实车验证。

- **越点恢复改为分段转向直连，不再做候选路径搜索**：现场 `006-SmallWarehouse` 航点 2 在桥架末端反复越点，`_service_geofence_recovery_plan` 找不到覆盖允许区域的候选路径，进入 `geofence_recovery_path_blocked` 并每 3 秒打印“几何变化重试未通过（blocked）”。现在 `_record_waypoint_overshoot` 触发的越点恢复直接使用 `[当前位置, 当前航点]` 直线，不再调用航段投影/直接候选规划；起点在围栏外时逐帧覆盖检查自动按单向进入处理，大角度偏差交给现有分段航向校准逐步转回。桥架内大角度转向由分段转向的边界 IO 与逐帧围栏覆盖兜底，不再使用单独的放行标志。验证：新增 `test_waypoint_overshoot_recovery_uses_direct_segment` 和 `test_waypoint_recovery_segment_allows_outside_start_without_cached_flag`；围栏/回线 152 项通过；`test_waypoint_tracking_recovery.py` 37 项既有失败、52 项通过，比改动前少 2 项失败（两个越点用例恢复通过），无新增失败。未实车验证。

- **人工暂停恢复允许先原地校准**：现场 `waypoint_recovery_bridge_turn_blocked` 经人工确认后发送 `AUTO_CLEANING` 仍被拒绝，日志为 `[恢复门控] 人工暂停恢复未通过（calibrate）`。原因是人工遥控移动车辆后航向/横向偏差超过放行门限，而原逻辑只允许 `post_calib_lateral_recovery_failed` 这一种暂停进入校准，其他人工暂停直接拒绝 AUTO，形成“确认了也无法恢复”。现在除 `post_calib_lateral_recovery_failed` 保留专用横向回线流程外，人工暂停恢复在门控返回 `calibrate` 时调用 `_gate_resume_or_start_calibration` 先原地校准到当前路径方向，再回到正常恢复流程；`blocked`（定位或轮速反馈无效）仍保持暂停。验证：`test_heading_recovery_gate_contract.py` 新增契约用例，19 项通过；围栏/回线/WTRTK 151 项通过；`test_waypoint_tracking_recovery.py` 33 项既有失败、56 项通过。未实车验证。

- **里程计按对称电机符号修正**：`motor_driver(AIMotor).py` 的 `update_odometry` 原来直接平均左右轮反馈；对称安装直行时两轮符号相反，平均为 0，导致 `/odom` 和 `/motor/drive_twist` 线速度始终为 0。现在右轮反馈先取反，再按差速积分，直行得到线速度、同向得到角速度。新增直行/转向离线用例；`test_motor_driver_aimotor.py` 43 项通过。未部署、未实车验证。

- **回边运动确认改为仅 RTK，并在到达目标后停车确认**：复核确认电机为对称安装，左右轮速度符号相反才是直行、符号相同是转向，原 TURN/DRIVE 轮速组合正确，不修改方向逻辑。现场日志 `rpm=19.9/-19.92` 实际是直行；`v` 取左右轮速绝对值，而 `/odom` 平均速度因对称符号为 0，导致回边里程计累计始终为 0。原逻辑又缺少到点停车，车继续直行到 `1.01m` 才触发上限。现在删除里程计 ≥`0.10m` 条件，仅用 RTK 位移 ≥`0.20m` 确认（到点时可放宽到 `0.05m`）；距目标 `0.10m` 内先停车等待 3 个新样本，起点直线距离上限仅在未到目标时生效，避免 `1.01m` 过冲误判。验证：`test_geofence_recovery_behavior.py`、`test_geofence_latch_behavior.py` 共 67 项通过；`py_compile` 通过。未部署、未实车验证。

- **默认开启 WTRTK 姿态漂移自动重启**：人字坡通过时车体俯仰变化会使 RTK 双天线航向短时失真。`run.launch.py` 的 `enable_wtrtk_auto_restart` 默认值由 `false` 改为 `true`；`AUTO_CLEANING` 中 `angle_x/angle_y` 超过 `15°` 且 5 秒窗口持续变化、连续 `30s` 不收敛时，导航停车并调用 `/wtrtk/restart` 执行 prepare-4ga/AT+CFG/AT+RESET，重启后 `60s` 内不重复触发。阈值仍可通过 `wtrtk_auto_restart_angle_limit_deg`、`wtrtk_auto_restart_drift_timeout_sec` 或运行时参数调整。验证：`test_wtrtk_auto_restart.py` 3 项通过；launch 语法检查通过；README 同步。未部署、未实车验证。

- **桥架末端第 2 次航向异常不再大角度掉头追点**：现场 `006-SmallWarehouse` 航点 3（`bridge-1-2` 出口，距点约 `0.16m`）RTK 姿态角突变（`angle_x=79.7°`、`angle_y=53.2°`）触发第 2 次航向重校准；原 `force_bearing` 回退按“当前位置→航点”的方位 `122.5°` 原地掉头，而车头为路径方向 `-82°`，需转约 `155°`；转向滑移使车体中心偏离桥架端点约 `0.46m`，触发 1024，随后回边因窄桥内需转 `>45°` 被 `bridge_recovery_heading_blocked` 拒绝并转 `HOLD`。现在同航点第 2 次航向异常时，若位于桥架区域且距离 `<0.20m`，先保持停车，让下一轮按已放宽的 `0.20m` 到点容差确认到点，再校准到航点航向，不再掉头追点。同步把航段回边用例更新到 `4e8f72e` 的 `SEGMENT_RECOVERY_MAX_DISTANCE_M=1.0`。验证：新增 `test_bridge_second_abnormal_prefers_relaxed_arrival_over_force_bearing` 通过；`test_waypoint_tracking_recovery.py` 33 项既有失败、56 项通过，失败集合不变；围栏/回线 147 项通过。未部署、未实车验证。

## 2026-12-06

- **运行日志预览改为 tools 目录一键启动**：`tools/plot_nav_log.py` 默认输出改为 `tools/nav_preview/nav_track.html`，页面使用 UTM 米制坐标，不再加载 SVG 底图和标定；`--background/--calibration` 仅保留给图纸对齐分析。新增 `start_nav_log_preview.bat` 和 `启动运行日志预览.bat`，双击时读取 `rtklog` 最近 7 天日志，也支持拖拽或命令行传入一个或多个日志路径，自动启动 `8767` 端口并打开页面。新增 `docs/nav_log_preview_tutorial.md`，补充绝对/相对路径、含空格路径、多日志、页面功能和排障说明。验证：`tools/test_plot_nav_log.py` 4 项通过；默认 5 个日志生成 7435 个样本、387 个路线点，页面无背景图（`mode=utm`）；带日志路径的 bat 实测生成并启动成功，内嵌 JS 语法检查通过。未部署。

- **单次自动回边距离上限由 2m 收窄到 1m**：`SEGMENT_RECOVERY_MAX_DISTANCE_M` 由 `2.0` 改为 `1.0`；`_service_geofence_recovery` 中最近目标距离和回边起点位移检查统一引用该常量，不再硬编码 `2.0`。超出 1m 时保持停车/HOLD，不执行长距离回边。同步更新 README、AGENTS 和恢复图示；测试目标距离改为 1m 内，速度缩放断言按剩余距离计算。验证：`test_geofence_recovery_behavior.py`、`test_geofence_latch_behavior.py` 共 66 项通过；`py_compile` 通过。未部署、未实车验证。

- **围栏回边改为解析覆盖 + 端点余量**：`_outside_retreat_leg_allowed` 不再按 `2cm` 间隔采样，改用 `segment_coverage_entry` 精确合并直线与区域、桥架走廊、端点圆、转向垫的覆盖区间；起点在围栏外时只允许一次进入且中途不得离开，进入后再次离开直接拒绝。`_segment_recovery_analysis` 规划阶段只检查目标点余量（`0.15/0.05/0m` 降级）和整条直线覆盖，逐帧 `_waypoint_recovery_segment_allowed` 也只复核直线覆盖，不再重复 32 方向余量扫描；删除 `_retreat_leg_clearance`、`SEGMENT_RECOVERY_LEG_BUDGET_SEC` 和单段 `0.15s` 预算，保留总规划预算 `0.25s` 作为异常几何保护。真实越界 CONFIRM 的续行路径改为目标余量一次检查 + 完整覆盖，桥架目标仍允许 `0.05m` 确认余量。验证：围栏/回线相关 147 项通过（含新增解析覆盖单向进入、进入后离开拒绝用例）；本地全量 rtk_nav 失败集合与改动前完全一致（123 项既有失败，787 项通过）；虚拟机 `rtk_nav` 构建通过，同组 147 项通过。未部署、未实车验证。

- **路径阻断改为几何变化触发重试**：删除 `10/30/60s` 退避重规划。路径阻断后保持零速 `PAUSE`，记录起点/目标/路线/围栏/航点的几何 key；只有 key 变化（车辆移动 ≥`0.30m`、切换航点、重新加载围栏）且经过 `1s` 防抖后，才重新执行一次航段投影/直接线段规划。几何未变化时不再自动重试或反复原地校准；连续 3 次几何变化后仍失败时发送 `HOLD`，等待人工重新 `AUTO`，重新进入 AUTO 会清除终态和尝试计数。验证：`test_geofence_latch_behavior.py` 30 项通过；全量 rtk_nav 失败集合与 `a29aaa1` 一致（123 项既有失败），无新增。未部署、未实车验证。

- **移除可见性图恢复与独立候选规划**：删除 `find_safe_path`、`compute_recovery_plan` 及其桥架出口/最近节点搜索，导航恢复只保留航段投影和直接线段回退；`_service_geofence_recovery_plan` 不再返回 pending、不再提交进程规划，`geofence_recovery_plan_state`/failure key、`enable_geofence_visibility_search` 参数和对应 launch 参数一并移除。`geofence_planner_worker` 只保留校准后限幅回线的 `evaluate_post_calib_recovery`。验证：受影响围栏/回线测试 88 项通过；全量 rtk_nav 失败集合与 `184c325` 完全一致（123 项既有失败），无新增；仅移除了专门测试可见性图/进程候选的用例。未部署、未实车验证。

- **真实越界与航点恢复统一使用航段投影**：`_service_geofence_recovery` 的 WAIT 阶段先调用 `_segment_recovery_analysis(..., allow_outside_start=True)`，把真实越界回边目标也切换为当前 A→B 航段的投影安全点；只有投影不可用时才回退最近安全区域/桥架中心线。起点已在围栏外时允许“单向回退”：2cm 采样确认线段只进入围栏一次且不再离开，目标必须满足余量（普通区域 ≥`0.15m`，桥架 ≥`0.05m`），单次 ≤`2m`；TURN/DRIVE/CONFIRM 继续使用现有 IO、停稳、RTK+里程计运动证据。航点恢复每段重新选择前进/倒车：`_select_waypoint_recovery_leg` 在首段、每个中间点和尾段都按当前航向重算最小转角，并在窄桥内重新执行 `45°` 限制；需要大角度转向时进入 `PAUSE(waypoint_recovery_bridge_turn_blocked)` 等待人工。每段单独保存余量列表并在中间点切换，避免首段 `0.05/0m` 余量沿用到尾段；`segment_allowed_with_clearance` 新增 `budget_sec`，航段投影总预算 `0.25s`、单段 `0.15s`，超时保持停车。规划失败、暂停、围栏停车和恢复终止都会释放航段恢复的滚刷保持标志。验证：`test_geofence_segment_recovery.py` 15 项（新增起点在围栏外、分段余量、分段方向重选、第二段桥架 `45°`、滚刷释放）、`test_geofence_recovery_behavior.py` 36 项（新增真实越界使用航段投影目标）通过；本地全量 rtk_nav 失败集合与 `107962e` 完全一致（123 项既有失败），新增 7 项测试通过；虚拟机 `rtk_nav` 构建通过，围栏/回线目标 163 项通过，全量测试 `125 failed / 792 passed`（与上一轮 125 项既有失败一致）。未部署、未实车验证。

- **006 清扫区域调整与 bridge-6-8 / bridge-8-6 桥架延长**：`006-SmallWarehouse.yaml` 的 `8-Small-E-140-137-136_start` 启用 `edge_distance_lon: [0.5, 0]` 和 `reverse_end_point: True`；`bridge-6-8` 增加 `edge_distance_lat: [0, -1.0]`，`bridge-8-6_stop` 增加 `[-3.0, -1.0]`，并同步到 `full.yaml` 的 `bridge-6-8` / `bridge-8-6`、`111.yaml` 的 `bridge-8-6`、`010-20261205.yaml` 的 `bridge-6-8`。`batch_generate_paths.py` 18/18 成功重新生成全部路线：006 改为完整路线 119 点（不再保留 22 点测试子集），`bridge-6-8` 末端南移约 1 米，`bridge-8-6` 南端外扩约 3 米、北端约 1 米；`full.txt` 重新汇总为 1346 点，包含完整 006 和此前缺失的 `010-20261205` 航段（6 点）；公共接入围栏保持 16 区域、63 条衔接走廊。未部署、未实车验证。

- **bridge-4-6-mid / bridge-6-4-end 端点微调 0.15m**：所有包含 `bridge-4-6-mid` 的路线 YAML 增加 `edge_distance_lat: [0, -0.15]`（005、006、010-20261205、full），所有包含 `bridge-6-4-end` 的 YAML 增加 `edge_distance_lat: [-0.15, 0]`（005、006、back6-4-home、full）。重新生成后，`bridge-4-6-mid` 端点由 `111.47088521,35.68335469` 移至 `111.47088357,35.68335486`，航向由 `4.48°` 变为 `7.31°`；`bridge-6-4-end` 起点移动到同一坐标，`bridge-6-4-mid` 起点航向由 `184.48°` 变为 `187.31°`；`bridge-8-6_stop` 航向由 `90.78°` 变为 `84.18°`。006 继续保留 22 点测试子集；`full.txt` 保留完整 006 航段，只更新 7 处受影响的点/航向。`batch_generate_paths.py` 18/18 配置生成成功，公共接入围栏保持 16 区域、63 条衔接走廊，路线围栏桥架半径均为 `0.3m`。未部署、未实车验证。

- **多天轨迹预览页显示桥架转向垫**：`tools/plot_nav_log.py` 读取围栏的 `bridge_turn_pad_radius_m` 和每座桥架的 `turn_pads_utm`，按底图仿射或 UTM 米制比例把转向垫投影为圆形图层；桥架提示显示“走廊 0.3m · 转向垫 0.45m”，图例新增“桥架转向垫”。使用 `107962e` 重新生成的围栏更新 `rtklog/nav_track.html`：5 个日志、7435 个样本、15 条路线、6 份围栏，共 56 座桥架、112 个转向垫，走廊半径均为 `0.3m`、转向垫均为 `0.45m`。验证：`tools/test_plot_nav_log.py` 4 项通过（测试围栏补充转向垫字段并断言投影结果）；浏览器实测页面无 JS 错误，转向垫图例、样本数和围栏数量显示正常。未部署。

- **桥架直线走廊恢复 0.3m，端部增加 0.45m 转向垫**：桥架走廊外扩半径由 `0.45m` 收窄回 `0.3m`，仅在桥架首尾端点生成 `0.45m` 圆形转向垫，给下桥原地转向保留包络，同时避免整条桥架过宽。`build_geofence_payload` 新增 `bridge_turn_pad_radius_m`，每条桥架写入 `turn_pad_radius_m` 与 `turn_pads_utm`；`point_allowed_by_payload`、`point_allowed_with_clearance`、`segment_allowed_by_payload`、`nearest_recovery_target` 和 `find_safe_path` 均把转向垫并入允许区域。旧围栏没有该字段时不生成转向垫，直线段仍按 `bridge_expansion_radius_m`。三个生成器统一为：`batch_generate_paths.py` 区域 `0.6m`、桥架 `0.3m`、转向垫 `0.45m`；`full_path_planner_dense.py` 与 `generate_common_entry_area.py` 区域 `0.8m`、桥架 `0.3m`、转向垫 `0.45m`。已重新生成 18 条路线围栏和公共接入围栏；运行时动态追加的进仓/路线端点桥架同步写转向垫，桥架回边路径允许落在转向垫内。现场 `010_20261205_210020.fence.json` 测试围栏也补了转向垫（未跟踪文件，不随提交）。验证：`test_legacy_geofence_geometry.py` 12 项（新增 3 项转向垫）和 `test_generate_common_entry_area.py` 7 项通过；虚拟机 `rtk_nav` 构建通过，围栏/回线目标 156 项通过；全量 rtk_nav 测试失败集合比上一提交少 1 项（公共接入旧 `33` 桥架断言修正为 `63`），无新增失败。未部署、未实车验证。

## 2026-12-05

- **运行日志可视化支持多天日志叠加与路线/日期筛选**：`tools/plot_nav_log.py` 的 `--log` 改为可接收多个日志；不传时自动读取 `rtklog/run*.log` 中日期最新 7 天内的文件，默认输出 `rtklog/nav_track.html`。解析时按状态快照 `route=`、路径切换指令、“已发布当前路径ID”和“成功加载路径文件”跟踪每条样本的路线，日志开头的无路线样本回填为该日志首个路线。页面新增日期和路线两组复选框（支持全选/清空、点数统计），轨迹、PAUSE 标记与列表、1024/越界点、路线航点和围栏随筛选联动；每条路线独立配色，`WAYPOINT_CALIB` 段虚线、PAUSE 段橙色。路线/围栏优先使用日志中的实际路径，缺失时回退 `cleaning_path/{route_id}.txt/.fence.json`，没有文件的历史路线仍保留轨迹和筛选项；`--fence/--route` 仅在单路线时作为覆盖。验证：`tools/test_plot_nav_log.py` 4 项通过（新增多日志筛选用例）；默认 5 个日志生成 7435 个样本、15 条路线、6 份围栏、381 条 PAUSE，浏览器实测页面无 JS 错误，路线清空后轨迹样本归 0、全选后恢复 7435。未部署。

- **运行日志轨迹与围栏交互式可视化工具**：新增 `tools/plot_nav_log.py`，从运行日志解析定位样本、导航状态、PAUSE 转换、1024 和越界样本，生成带 Leaflet 的交互式 HTML。页面可叠加 `.fence.json` 区域与桥架走廊、路线航点、按状态着色的实车轨迹，并用编号标记每次 PAUSE 的进入位置、原因（含原因变化链）和持续时长；可选叠加 `布置图1112.svg` 及 `rtk_calibration.json` 仿射底图。PAUSE 按连续停车片段合并，30s 间隔的底盘心跳仍视为同一次停车。验证：新增 `tools/test_plot_nav_log.py` 3 项通过；用 `run20261205.log` 16:09-16:21 段生成页面，浏览器实测无 JS 错误，5 条 PAUSE 列表、轨迹/围栏/航点和弹窗均正常。未部署。

- **航段投影恢复替代围栏可见性图搜索**：航点恢复被围栏阻断时不再调用 `find_safe_path()`（2cm 密集采样 × 32 方向余量检查 + 可见性图搜索），改为把当前位置投影到当前 A→B 航段，先退到端点内侧 `0.45m` 的安全点，再由现有 force_bearing 低速直线（`15.6 r/min`、滚刷关闭）回到目标航点并对准下一段。目标点优先按 `0.15m` 余量检查，桥架/贴边允许降到 `0.05m`，整段仍在围栏内时允许 0 余量；回退段必须被允许区域完整覆盖，单次回退距离不超过 `2m`。窄桥内所需转向超过 `45°` 时不自动原地掉头，保持原阻断/人工处理流程。可见性图规划仅保留为默认关闭的 `enable_geofence_visibility_search` 诊断开关；`enable_geofence_candidate_path_planning` 继续用于校准后限幅回线候选。验证：新增 `test_geofence_segment_recovery.py` 9 项、`test_geofence_candidate_path_switch.py` 7 项通过；虚拟机 `rtk_nav` 构建通过，围栏/回线相关 111 项通过；本地全量 rtk_nav 测试失败集合与 HEAD 完全一致（124 项既有失败），新增测试全部通过。未部署、未实车验证。

- **bridge-4-6-end 顶部角点沿桥架北延 1m**：所有包含该角点的路线 YAML 中，`bridge-4-6-end` 增加 `edge_distance_lat: [0, -1.0]`，`bridge-6-4-mid` 增加 `edge_distance_lat: [-1.0, 0]`（涉及 `005-LargeWarehouse`、`006-SmallWarehouse`、`back6-4-home`、`full`、新增 `010-20261205`）。重新生成后角点由 `111.47089325,35.68342288` 变为 `111.47089444,35.68343185`（北移约 1.0m、东移约 0.11m），用于吸收该坡顶原地转向向南滑移 0.22~0.24m。生成结果：005/back6-4-home 仅该角点点位更新；006 保留原 22 点测试子集，仅 14/107 两点更新；full.txt 同步替换 005 正向、006 正向和反向三处，005 的 `bridge-6-4-mid_stop` 反向停点按原名称未改；新增 `010-20261205.txt/.fence.json`（6 点、桥架外扩 0.45m）。`batch_generate_paths.py` 18/18 配置生成成功，围栏桥架半径均为 0.45m。原时间戳文件 `010_20261205_210020.*` 未由离线批量生成覆盖，如需继续用该文件名需在生成端重新导出。未部署、未实车验证。

- **桥架 0.20m 到点放宽恢复“连续航向异常后才启用”条件**：`e009e5a` 删除了 `waypoint_recalib_count >= 2` 门槛后，所有桥架航点都按 0.20m 判到点。现场 `010_20261205_210020` 的点 4（`bridge-4-6-end` 右上角）实际在 0.13~0.15m 就停车，随后约 95° 原地转向向南滑移 0.22~0.24m，最终偏出 0.30m 桥架走廊触发 1024。现在新增 `_bridge_arrival_tolerance()`：普通桥架航点仍按 `RTK_WAYPOINT_TOLERANCE=0.10m` 停准；仅当同一航点已累计 2 次航向异常重校准、0.10m 无法确认时才放宽到 `BRIDGE_CLOSE_ARRIVAL_TOLERANCE=0.20m`，保留原设计对桥架端点航向循环的保护，同时避免急转角点提前停车。验证：`test_waypoint_tracking_recovery.py::test_bridge_arrival_tolerance_requires_repeated_heading_abnormal` 通过；`test_navigation_position_safety.py::test_real_navigation_generator_stops_until_three_new_samples_confirm_arrival` 与 `test_segment_direction_recovery.py::test_completed_turn_invalidates_both_path_cache_fields_before_next_tick` 在 HEAD 上已有装载器缺方法/期望值失败，与本次改动无关；Python 编译通过。未部署、未实车验证。

- **航点恢复“路径在围栏内但无 0.15m 余量”无法接回**：现场航点 13 的 0.6m 直线在 0 余量下完全允许，但 0.05/0.10/0.15m 余量均被围栏拒绝，仅靠 2s 规划超时只能快速暂停。现在当航点恢复规划返回 blocked 时，若起点/终点均在围栏内、整段在 0 余量下允许且距离 ≤1.0m，则启用一次低速低余量接回：速度 0.10m/s（约 19.1rpm）、滚刷关闭、四路 IO 与新鲜度全程监控、20s 超时、每个航点限一次；到达航点或进入安全区域后恢复正常导航并恢复滚刷，IO 触发、离开围栏或超时则保持停止并进入 `PAUSE(waypoint_low_clearance_failed)`。验证：`test_post_calib_lateral_recovery.py`、`test_heading_recovery_gate_contract.py` 共 49 项通过；现场同点 0 余量规划为 ready，Python 编译通过。未部署、未实车验证。

- **校准后回线近点交接、运动证据与 WTRTK 回调延迟**：① 近点结束 bearing-only 时，若横向偏差在 0.20m 容差内但未达到 0.06m 收敛，原来只结束起步保护而保留 `post_calib_lateral_recovery_active`，形成半激活状态；现在明确清除回线状态并打印“近点回线交接”，交给 Stanley/航点校准。② 回线新增轮速反馈累计距离 `recover_odom`，空转判定不再用 GPS 位移作为运动证据；即使 GPS 显示移动 0.6~0.7m，只要命令非零且轮速线速度持续为零 1s，仍按 `NO_MOTION` 失败，避免把定位跳变当成回线进度。③ `/wtrtk_data` 订阅改到独立 `MutuallyExclusiveCallbackGroup`，与 10Hz 导航定时器分离，减少定时器/规划占用导致的 0.5~1.2s 回调延迟。验证：`test_post_calib_lateral_recovery.py`、`test_heading_recovery_gate_contract.py` 共 47 项通过；Python 编译通过。未部署、未实车验证。

- **校准后回线重复激活导致日志刷屏和分段停顿**：现场 `back6-4-home` 航点 2→3 切换时，同一航点的 bearing-only 起步保护被重复激活，每次激活都会清空正在执行的横向回线，下一帧又因横向偏差 -0.15~-0.16m 重新触发并打印“反向补偿回清扫线”，形成约 10~20Hz 刷屏和“一小段一停”；接近航点 1.5m 内横向偏差仅 0.16m 时又直接判失败进入 `post_calib_lateral_recovery_failed`。现在同一航点的重复起步保护激活不再清空回线状态；近点结束起步保护时横向容差放宽到 `0.20m`，0.15~0.20m 直接交给 Stanley/航点校准，超过 0.20m 才判失败。验证：`test_post_calib_lateral_recovery.py` 29 项、`test_waypoint_slip_recovery.py` 通过；Python 编译通过。未部署、未实车验证。

- **MOVE 状态静默停车：恢复路径规划单次耗时超过 40s**：现场航点 13 附近横向偏差约 0.5m，航点恢复规划在密集围栏（2 区域 + 22 桥架）上执行可见性图搜索，单次耗时超过 40s；期间生成器停留在 `waypoint_recovery_pending`，只下发零速且没有日志，表现为 `AUTO_CLEANING/WAYPOINT_MOVE` 下原地停车。现在 `find_safe_path` / `segment_allowed_with_clearance` 支持规划截止时间，桥架中心线出口规划也受同一预算约束；单次候选规划预算 `2.0s`，超时返回 `blocked/timeout` 并记录“候选路径规划超时，保持停车并等待条件变化”；生成器在规划 `pending` 期间每 2s 记录“恢复路线规划中，保持停车”。验证：同点复现由 >40s 降为 2.07s 返回；`test_geofence_planner_worker.py`、`test_legacy_geofence_geometry.py`、`test_geofence_latch_behavior.py` 共 48 项通过；Python 编译通过。未部署、未实车验证。

- **HOLD→AUTO_CLEANING 被完整航向稳定门控反复阻塞**：现场人工 `HOLD` 暂停清扫后重新下发 `AUTO_CLEANING`，导航立即清空航向样本并重新采集 3s 短窗和 5s 收敛窗，底盘保持 `PAUSE(auto_heading_gate)` 零速，低速/坡面场景下还会因 RTK 定向 Float 延长等待。现在人工 `HOLD` 时记录位置、航向和时间；HOLD→AUTO 时若 120s 内位移 ≤1.0m、航向变化 ≤20°、RTK 双 Fixed 且数据新鲜，则跳过完整稳定门控，直接按当前路径原地对齐后恢复；车辆被明显移动/转动、RTK 非 Fixed 或数据过期时仍执行原 3s+5s 门控。验证：`test_heading_recovery_gate_contract.py`、`test_navigation_completion.py` 共 33 项通过；`test_nav_pause_protocol_contract.py`、`test_rtk_geofence_contract.py`、`test_boundary_calibration_contract.py` 46 项通过（1 项既有缺失 `001-E1-E8.yaml` 失败）；Python 编译通过。未部署、未实车验证。

- **定位跳变后的持续偏移要求人工切 AUTO**：现场颠簸后单帧 RTK 位移 `0.716m`，位置守卫锁存旧可信点并停车；RTK 之后稳定在新的偏移位置（约 1.2 米），守卫始终不放行，导航停在 `PAUSE(auto_heading_gate)` 约 85 秒，必须由外部下发 HOLD 再 AUTO 才能重建基准。现在跳变后若车辆静止（`/odom` 新鲜且速度 ≤0.02 m/s）、连续 5 个双 Fixed 新样本在 2 秒内稳定于 0.10 米半径、相对原可信点偏移不超过 2.0 米且新位置在允许围栏内，导航会自动重设可信位置并继续，无需切出 AUTO；仍在移动、位置漂移、偏移超限、围栏外或围栏已锁存时保持停车等待人工核实。验证：`test_navigation_position_safety.py` 新增 5 项通过（该文件 2 项既有装载器缺方法失败保持）；Python 编译通过。未部署、未实车验证。

- **回边完成仅凭 RTK 位移、桥架出口规划失败与阻断重规划循环**：现场 `006-SmallWarehouse` 回边日志显示 RTK 位移刚过 `0.20m` 就确认完成，实际位置只变化约 2cm、轮速为零；恢复航点 4 后候选路径被围栏拒绝，进入 `PAUSE(geofence_recovery_path_blocked)`，10/30/60s 重试都重复“原地校准→再次阻断”。现在：
  - 回边完成同时要求新鲜里程计（缺失时用新鲜实际轮速兜底）累计行驶 ≥`0.10m` 与 RTK 位移 ≥`0.20m`；只有 RTK 位移时保持回边并限频打印等待日志。
  - 候选恢复计划在起点位于桥架走廊时优先沿 `centerline_utm` 走到出口端点，再接入普通航点；第一段回中心线允许使用桥架确认余量 `0.05m`，后续航段仍按 `0.15m` 检查。
  - 路径阻断暂停记录粗粒度几何 key（起点/目标按 `0.30m` 分桶，含路线、围栏、航点）；条件未变化时保持 AUTO/PAUSE 零速等待人工移动或新的桥架出口候选，不再反复原地校准。
  - 暂停恢复门控改用 `/motor/drive_twist` 接收时间（上限 `0.5s`）；停稳确认仍保持 `0.25s` 的 header 时间戳口径。
  - `/wtrtk_data` 驱动发布间隔和 rtk_nav 接收间隔超过 `0.5s` 时打印时间戳诊断（含 `position_stamp_ns`、header 年龄、串口帧年龄），用于区分串口断流与回调调度延迟。
  - 验证：`test_geofence_planner_worker.py`、`test_geofence_recovery_behavior.py`、`test_geofence_latch_behavior.py`、`test_waypoint_slip_recovery.py` 共 93 项通过（含新增桥架中心线出口、里程计确认、阻断几何等待、反馈接收时间用例）；`test_waypoint_tracking_recovery.py` 与 `test_raw_boundary_stop_contract.py` 在现有 HEAD 上仍有既有装载器缺方法/期望值失败，与本次改动无关；Python 编译通过。未部署、未实车验证。

- **公共首点接入围栏桥架余量同步为 0.45 m**：`generate_common_entry_area.py` 的桥架走廊外扩半径由 `0.3 m` 调整为 `0.45 m`，清扫区域保持 `0.8 m`，与路线围栏的桥架余量保持一致，避免并入公共接入区域后桥架转身包络再次变窄。已用新参数重新生成 `common_entry_area.fence.json`（16 个区域、63 条衔接走廊，桥架半径 0.45 m）。验证：`test_legacy_geofence_geometry.py` 9 项通过；围栏文件头部参数与结构已核对。

- **桥架围栏余量过窄导致每次下桥转身触发 1024**：现场 `006-SmallWarehouse` 下桥架前往下一航点时，回边判定 `bridge_recovery_heading_blocked`，车辆实际已在允许区域内，但桥架走廊只按 `0.3 m` 外扩，转身包络超出允许区域后自动回边无可行位移，只能锁存 1024 等待人工。`batch_generate_paths.py` 中桥架走廊外扩半径由 `0.3 m` 调整为 `0.45 m`，清扫区域仍为 `0.6 m`，并重新生成全部路线 `.fence.json`（同步更新 README 说明）。验证：围栏文件头部参数均为 `bridge_expansion_radius_m=0.45`；`test_legacy_geofence_geometry.py` 9 项通过。未部署、未实车验证。

- **回线候选路径被围栏阻断时反复停车重规划**：`wp106`（`bridge-15-16-mid_stop`）横向偏差约 0.5m，回线补偿段每次都被围栏判为未覆盖允许区域；10/30/60s 后重试仍是同一不可行几何，且每次阻断都会触发航向/横向门控原地校准，形成“停车-校准-再阻断”循环。现在 blocked 时先检查沿校准航向 1.0m 的直线段：安全则取消横向补偿，低速沿目标方位受限直行，并抑制回线直到下一航点或横向误差回到 0.15m 内；受限直行实际前进 0.10m 后恢复滚刷。直线段也不安全时走现有内部重试/终态，不再使用 10/30/60s 反复重试同一路径。验证：`test_post_calib_lateral_recovery.py` 27 项通过；Python 编译通过。未部署。

- **校准后回线超时把规划等待计入运动时间**：`wp70` 起步横向偏差 -0.38m，回线激活后异步围栏规划 `pending` 期间每帧停车；6s 总超时从激活开始计时，真正行驶时间不足，两次重试均超时后切 HOLD 并锁存 128，滚刷全程保持关闭。现在回线 6s 超时只统计规划返回后的实际运动时间，`pending` 不计入；新增 10s 规划等待上限，超时时以“回线规划 xx s 未返回”失败。验证：`test_post_calib_lateral_recovery.py` 25 项通过；Python 编译通过。未部署。

- **校准后横向回线在 0.10~0.15m 区间反复启停**：`wp63→64` 转向后横向偏差 0.148m，回线在 ≥0.10m 即启动，但收敛退出要求 ≤0.06m；6s 超时后内部重试再次启动，二次超时切 HOLD 并锁存 128。现在回线触发门限与放行硬门限统一为 0.15m 且改为严格大于：横向误差 ≤0.15m 时直接由 bearing-only + 普通 Stanley 处理，不再进入回线，避免“启动-停车-重试”循环。验证：`test_post_calib_lateral_recovery.py` 23 项通过；Python 编译通过。未部署。

- **校准后回线规划反复 pending 导致回线不执行**：现场日志 `recover_phase=RUNNING`、控制指令 `cmd=(-44.6,+49.0)rpm`，但 `recover_cmd=(0,0)`、轮速反馈为零，6s 后回线超时，两次重试耗尽进入终态 128。原因是规划 key 包含 0.05m 位置和 0.01° 补偿角，定位抖动每帧改变 key，在途规划 future 被反复取消并重提，生成器始终走 `pending` 分支下发零速。现在 key 改为 0.10m 位置和 5° 补偿角分桶，并只按 key 复用规划结果（不再要求同一 GPS 序号），使首次规划可以完成并持续下发回线速度。验证：`test_post_calib_lateral_recovery.py` 21 项通过；Python 编译通过。未部署。

- **RTK 短暂断流误触发 HOLD**：现场重启后 `/wtrtk_data` 约 10.6s 无数据，底盘 Kinco 滚刷指令超过 2s 未更新先行切 HOLD 并上报错误码 8，与导航 10s 的 `rtk_timeout` 自动恢复状态机冲突。现在 `handle_rtk_data_timeout` 在断流暂停期间每 10Hz 周期补发零速指令，保持底盘指令新鲜；底盘在运动指令超时但最后轮速指令为零时只停止滚刷并保持 AUTO 停车，不升级为 HOLD，非零轮速指令仍按原规则立即切 HOLD 并上报 8。验证：`test_rtk_timeout_recovery.py` 8 项、`test_kinco_brush_control.py` 新增 2 项通过（该文件 6 项既有装载器失败保持）；Python 编译通过。未部署。

- **校准预偏置被围栏拒绝后的受限接入**：现场 `010-Silo-Slope` 航向校准误差已到 0.29°，但位置预偏置转向包络被电子围栏拒绝，原流程按 `calib_stuck` 上报 128 并切 HOLD，人工确认后仍会得到相同阻断。现在预偏置转向不安全时先检查沿校准航向 1.0m 的直线接入段：安全则取消预偏置、保留航向校准结果、清除旧校准生成器并直接进入校准成功流程，由校准后 bearing-only 低速接入和横向回线（3 个可信样本、0.06m 退出阈值）确认收敛后才放行普通 Stanley；接入段也不安全时仍按 `calib_slip_compensation_failed` 停车并上报 128。验证：`test_post_calib_lateral_recovery.py` 20 项、校准位置回位/超时回归 21 项通过；Python 编译通过。未部署、未实车验证。

- **电池 SOC 放电冻结电流默认值改为 2.5 A**：`battery_soc_hold_current` 的节点默认值和 launch 配置均由 `1.0 A` 调整为 `2.5 A`。清扫负载下 1~2 A 的放电电流仍会触发冻结，导致 SOC 长时间不更新；提高到 2.5 A 后，该区间按电压法正常更新，超过 2.5 A 的大电流放电仍冻结，等恢复低电流后限速收敛。验证：`test_charging_bms.py` 通过；Python 编译通过。未部署、未实车验证。

- **校准后回线内部重试状态机**：现场回线失败后底盘被自动切入 HOLD，外部再次下发 AUTO 时重复执行完整航向门控、校准、滚刷恢复和回线，形成 AUTO↔HOLD 与滚刷反复启停。现在首次回线失败保持 `AUTO_CLEANING/PAUSE`（零速、滚刷关闭、`pause_reason=post_calib_lateral_recovery_failed`），不发送 HOLD；底盘停稳后清除旧回线缓存，在内部重试一次，不重新触发 AUTO 航向门控。第二次失败写入 `post_calib_recovery_terminal=True`、锁存 128 并只切一次 HOLD；终态期间底盘的 AUTO 请求被拒绝，只有人工 CONFIRM 清除终态后才允许重新进入。回线成功且横向误差收敛后滚刷仍保持关闭，直到恢复 `WAYPOINT_MOVE` 并产生至少 0.10m 实际位移。新增 `post_calib_recovery_phase/retry_count/terminal/attempt_id/start_position/last_position` 状态字段，导航状态 JSON 与 `/rtk/nav_context` 同步上报。验证：`test_post_calib_lateral_recovery.py` 18 项、`test_geofence_fault_contract.py` 7 项、`test_task_fault_cleanup.py` 1 项通过；Python 编译通过。`test_waypoint_tracking_recovery.py` 在现有 HEAD 上已有 30 项装载器/期望值失败，与本次改动无关。未部署、未实车验证。

- **校准后横向回线无位移保护**：现场回线补偿角 `+18.2°`，但回线 6.1s 仅移动 0.01m、左右轮反馈接近 0，随后 AUTO 自动重试再次启动滚刷并重复同一失败。现在回线期间左右轮指令 ≥3 r/min、新鲜 `/motor/drive_twist` 线速度持续 1s ≤0.02 m/s 时判定空转并失败；首次失败保留一次 AUTO 重试，第二次回线位移仍 <0.10m 时进入终态 `post_calib_lateral_recovery_no_motion` 并上报 128。回线进行中及失败后强制滚刷关闭，横向误差确认收敛后才恢复；AUTO 重试前要求底盘保持 HOLD 且已停稳。重试次数不再在重新激活起步保护时清零，只在回线收敛或进入下一航点时清零。导航心跳新增 `recover_moved/recover_cmd/recover_fb`，失败日志同时输出指令、轮速反馈和实际回线位移。验证：`test_post_calib_lateral_recovery.py` 15 项通过；Python 编译通过。未部署、未实车验证。

- **负载放电时电池百分比骤降修正**：`run20261204.log` 中滚刷 100 r/min、轮速约 ±65 r/min 时电池放电电流约 3.5~6.2 A，端电压由静置 51.36 V 跌至 50.22~50.53 V，电压法 SOC 在 2 分钟内由 79.9% 掉到 72.7%，停载后又回升到 75% 左右。现在放电电流超过 `battery_soc_hold_current`（默认 `2.5 A`，原 `1.0 A`）时冻结电压法更新，不再把内阻压降计入剩余电量；恢复低电流后向下收敛限速 `battery_soc_max_down_rate`（默认 `0.02 %/s`），避免停载瞬间大幅回落，向上恢复仍沿用原速率。内阻补偿按本次日志 4~6 A 压降约 0.12~0.14 Ω 调整为 `0.13 Ω`。验证：`test_charging_bms.py` 7 项通过（含新增冻结判定与不对称限速用例）；Python 编译通过。未部署、未实车验证。

- **force_bearing 极限环暂停后允许 AUTO 直接恢复**：`pause_reason=force_bearing_limit_cycle` 是导航主动切 HOLD，底盘 HOLD 状态本身已完成停车确认。现在 HOLD 状态回调检测到该原因时直接设置 `manual_intervention_seen=True`，下一次 AUTO 可通过人工介入恢复门控，不需要重复发送 HOLD 才发布 CONFIRM。牵引保护默认值同步改为 `false`，与当前现场调试配置一致。

- **倒车越点恢复的 force_bearing 极限环修复**：现场航点 10 越过 0.8m 后倒车回点，原 `waypoint_recovery_active` 用 3° 航向门限，坡面漂移 4–5° 就反复原地对准，4 次后触发 `force_bearing_limit_cycle`/128。现在倒车恢复门限默认放宽到 `8°`（运行时参数 `force_bearing_recovery_alignment_deg`），并增加对准冷却：上次对准后 5s 内且位移不足 0.20m 时不再原地对准，先继续倒车；向目标推进 0.30m 后清零对准次数。验证：`test_waypoint_slip_recovery.py` 19 项通过；Python 编译通过。

- **桥架回边后校准被误判为全部航点完成**：现场回边完成后航向差 94.4°，代码启动分段校准后直接 `return`，外层把生成器结束当作“全部航点完成”，触发 COMPLETED 并清空航点，随后 AUTO 反复报“无有效航点数据”。现在定时器的 `StopIteration` 处理会检查 `nav_state`：处于 `INITIAL_MOVE`、`WAYPOINT_MOVE`、`WAYPOINT_CALIB` 时只重建生成器，不再调用 `finish_navigation_task()`；明确 `COMPLETED/IDLE/PAUSE` 时才走完成收尾。验证：`test_waypoint_slip_recovery.py` 17 项、`test_navigation_completion.py` 与 `test_nav_pause_protocol_contract.py` 29 项通过；Python 编译通过。

- **路径阻断恢复门控、失去牵引保护与专项触发放宽**：现场航点 8 在 `lat_err=+0.425m`、`rpm=0/0/0` 时，因专项触发要求“当前位置→目标点”整段在围栏内且要求瞬时运动证据，流程回退到 `slope_recovery_outside_allowed_region`；路径阻断重规划后又带 -97° 航向直接恢复 `WAYPOINT_MOVE`，旧航向异常计时跨暂停累计 15.1s，最终 `heading_timeout`/错误码 8。现在：
  - 专项触发只检查原地转向与短距离回位包络（`WAYPOINT_SLIP_RECOVERY_ENVELOPE_M=0.5m`），不再要求整条接近路径在围栏内；运动证据改为“本航段已产生 ≥0.10m 净位移或最近 1s 内有轮速/里程计反馈”，停车但确有偏差时仍可进入专项。
  - 所有 `PAUSE → WAYPOINT_MOVE` 恢复入口增加统一门控：定位可信、轮速反馈新鲜、航向误差 ≤15°、横向误差 ≤0.15m；不满足时保持暂停，路径阻断重试会自动切换到原地校准。进入非航向类暂停和恢复时清空航向异常计时，避免跨暂停累计。
  - 新增失去牵引保护：指令 ≥10 r/min、轮速反馈线速度 <0.02 m/s 且角速度 <0.03 rad/s 连续 1s，立即 `PAUSE(traction_lost)` 并等待人工，禁止继续把坡面滑移当作航段进度。运行时参数 `enable_traction_protection` 默认 `false`（现场调试期间保持关闭），需要恢复保护时执行 `ros2 param set /rtk_nav enable_traction_protection true`。
  - `HEADING_RECOVERY` 重校准完成后，若横向偏差 ≥0.10m 也启用校准后横向回线，避免 0.425m 偏差直接进入 Stanley。
- 验证：`test_waypoint_slip_recovery.py` 16 项通过；`test_boundary_io_timeout.py`、`test_rtk_timeout_recovery.py`、`test_geofence_latch_behavior.py` 47 项通过；`test_geofence_recovery_behavior.py`、校准与校准后回线 65 项通过；`test_waypoint_tracking_recovery.py` 66 项通过（其余为既有测试装载器缺方法/缺配置）；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **路线 ID 话题改为 TRANSIENT_LOCAL**：现场重启后 `rtk_nav` 实际恢复并加载 `010-Silo-Slope`，但底盘心跳仍显示 `route=001-3Bay-E-E`。原因是 `motor_control` 初始化较慢，订阅 `/rtk/current_route_id` 就绪前，`rtk_nav` 已发布完唯一的路线 ID；VOLATILE QoS 下晚订阅收不到历史消息。发布端和订阅端现在统一使用 `QoSProfile(depth=1, durability=TRANSIENT_LOCAL, reliability=RELIABLE)`，晚启动的 `motor_control` 会在订阅时收到最后一条路线 ID，MQTT 状态不再沿用 launch 默认值。验证：新增 `test_current_route_qos_contract.py` 2 项通过；Python 编译通过。已部署，现场心跳已显示 `route=010-Silo-Slope`。

- **航点途中打滑专项恢复**：新增 `CalibOrigin.WAYPOINT_SLIP_RECOVERY`。在 `WAYPOINT_MOVE` 连续航向异常时，只有同时满足横向误差 `≥0.15m`、`distance>1.5m`、前进清扫段、非桥架入口/接入点、定位与定向双 Fixed、位置样本新鲜、IO 未断流、`/odom` 或轮速反馈显示车辆确有运动、围栏允许当前位置到目标点的接入路径，才进入专项校准；静止时的 RTK 抖动不会触发。专项入口优先于既有 `_start_slope_heading_recovery()` 和 `FORCE_BEARING`，条件不满足时完全沿用原流程。
- **复用分段转向与沿航向回位**：`_use_calibration_position_correction()` 和 `_calibrate_with_boundary_retreat()` 的来源白名单加入 `WAYPOINT_SLIP_RECOVERY`，直接复用 `CALIB_SEGMENT_TURN_DEG`、`calib_position_correction_trigger_m`、`POSITION_CORRECTION`、前进/后退回位和漂移保护；`HEADING_RECOVERY` 仍不启用位置回位。包装器额外校验回位位移/轮速反馈：平移帧的线速度方向必须与指令一致，连续 `5` 帧无有效反馈或校准结束仍无实际位移且无轮速证据时判定 `waypoint_slip_no_motion`。
- **完成不切换航点**：专项校准成功后不执行 `current_waypoint_idx += 1`，而是清空当前航段 Stanley 缓存并设置 `post_calib_bearing_hold_pending=True`，由校准后横向回线执行 `0.15m` 放行门限；横向未收敛时沿用 `post_calib_lateral_recovery_failed` 暂停，避免把无法由沿航向平移消除的横向偏差塞进原地校准。
- **独立预算与暂停原因**：同一航点最多 `3` 次专项尝试、总时限 `90s`；失败原因区分为 `waypoint_slip_no_motion`、`waypoint_slip_path_blocked`、`waypoint_slip_io_blocked`、`waypoint_slip_correction_timeout`、`waypoint_slip_diverged`，加入 `MANUAL_INTERVENTION_PAUSE_REASONS`，预算耗尽后保持 AUTO/PAUSE 并上报 128。RTK 失锁沿用 `rtk_not_fixed` 自动恢复并保留专项状态；专项校准期间 IO 边界事件升级暂停时改写为 `waypoint_slip_io_blocked`。新增 `waypoint_slip_recovery_lateral_trigger_m`、`_min_motion_m`、`_max_retries`、`_timeout_sec` 运行时参数。
- 验证：新增 `test_waypoint_slip_recovery.py` 10 项通过；`test_waypoint_slip_recovery.py`、`test_slope_heading_recovery.py`、`test_heading_recovery_gate_contract.py` 共 39 项通过；`test_geofence_recovery_behavior.py`、`test_geofence_latch_behavior.py` 66 项通过；校准与校准后回线 30 项通过；航点追踪校准后子集 20 项通过（4 项既有 `CalibrationResult` 装载器失败）；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **校准后横向回线失败不再放行**：现场航点 8 航向校准误差仅 0.35°，但横向偏差仍有 `+0.566m`；旧逻辑在回线超时或走满 2m 时无条件清除回线并打印“恢复正常路径跟踪”，随后 Stanley 以约 133 r/min 左右轮差画弧，2 秒后连续三帧越界触发 1024。现在回线成功必须同时满足：横向误差 `≤0.06m`、连续 `3` 个新可信定位样本确认；超时 `6s`、走满 `2m`、横向误差比初始值恶化超过 `0.15m`、近点结束起步保护时横向误差仍大于 `0.15m`，均判定失败并进入 `PAUSE(post_calib_lateral_recovery_failed)`，不再打印成功日志。该暂停原因加入 `MANUAL_INTERVENTION_PAUSE_REASONS`，禁止自动恢复，回线失败标志在进入暂停后消费一次，人工重新 AUTO 后可继续。
- **回线阶段低速直线接入**：回线激活时基础轮速降为巡航的 `70%`，参与 Stanley 的航向误差限制在 `±10°`，避免一次大差速画弧把车带出围栏；横向回线结束、失败暂停或近点结束后恢复原 Stanley 参数。回线期间 `bearing_only` 仍为真，普通航向异常重校准保持抑制，避免“差速纠偏—航向校准”循环。
- **校准默认参数恢复为现场值**：`CALIB_SEGMENT_TURN_DEG` 由 `45°` 恢复为 `30°`，`CALIB_POSITION_CORRECTION_TRIGGER_M` 由 `0.25m` 恢复为 `0.12m`。`CALIB_POSITION_DRIFT_TOLERANCE` 保持 `1.0m` 仅用于原地转向滑移后的航点回对准；实际放行改由新增的 `POST_CALIB_RELEASE_LATERAL_M=0.15m` 横向硬门限控制，避免只收紧漂移容差导致斜坡上无限重转却仍修不掉垂直偏差。
- 验证：新增 `test_post_calib_lateral_recovery.py` 9 项通过；`test_calib_position_correction.py`、`test_calibration_timeout.py` 21 项通过；`test_geofence_recovery_behavior.py` 35 项、`test_geofence_latch_behavior.py` 31 项通过；相关边界/航段/暂停契约 53 项通过（2 项既有失败：缺失路线配置 `001-E1-E8.yaml`、测试装载器未定义 `CalibrationResult`）；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

## 2026-12-04

- **进度快照时间改为北京时间**：`updated_at` 改为东八区 `+08:00` 格式，便于现场直接阅读；启动恢复仍按活动标记 mtime 判断新鲜度，不解析该字段。验证：进度恢复/契约测试 21 项通过；Python 编译通过。未部署。

- **校准分段角度和回位触发距离支持运行中调整**：`calib_segment_turn_deg`（5-90°）和 `calib_position_correction_trigger_m`（0.05-1.0m）改为 ROS 参数；默认值同步调整为 `45°` 和 `0.25m`。分段角度在下一次校准生效，回位触发距离在校准循环内实时读取，可通过 `ros2 param set /rtk_nav ...` 调整，无需重启。验证：校准、脱困、围栏恢复相关 61 项通过；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **回边断流预算与校准重试数据新鲜度修正**：回边总 90s 计时改为“活动恢复时间”，RTK/IO 断流期间不计入；数据恢复后继续原回边，断流本身另有 `GEOFENCE_RECOVERY_DATA_LOST_MAX_SEC=90s` 上限，超过才以 `recovery_data_unavailable` 终止。校准自动重试新增 `last_wtrtk_time` 新鲜度检查，避免只依赖双 Fixed 和可信位置。验证：相关暂停协议、RTK/IO 恢复、校准、围栏、脱困测试 126 项通过；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **校准有限重试、回边内部重试与断流总预算**：航向校准失败在数据新鲜、双 Fixed、IO 正常且总时限 `CALIB_RETRY_TOTAL_TIMEOUT=90s` 内，按 `CALIB_RETRY_DELAY_SEC=2s` 间隔、最多 `CALIB_STUCK_MAX_RETRIES=3` 次自动重试；每次重试前确认停稳，成功或换点后清零，耗尽后才置 128/HOLD。回边 TURN 或方向被边界短暂阻断时先停车 1s，本次回边内最多重试 2 次，耗尽才计一次恢复失败并转 HOLD。回边断流不再 5s 后立即中止，而是保持 AUTO/PAUSE 停车等待，直到 90s 总恢复时限才终止。补充校准生成器恢复、8 故障目标航向缺失、路径阻断退避清零测试。验证：相关 200 项通过；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **暂停恢复保留校准状态、8故障恢复门控、窄桥回边保护与路径阻断退避**：IO/RTK 暂停恢复现在保留 `WAYPOINT_CALIB`，并清空 `calib_generator` 让导航生成器重新创建校准；8 故障的恢复条件增加双 Fixed、位置有效、`rtk_solution_ready` 和当前航段误差检查，恢复前重新进入 AUTO 航向门控；窄桥内回边 TURN 前若航向差超过 `BRIDGE_RECOVERY_MAX_HEADING_ERROR_DEG=45°` 直接转人工，不再原地大角度旋转；路径阻断终态自动重规划改为 10/30/60s 退避，最多 3 次，耗尽后保持人工终态。同步修正 `test_nav_pause_protocol_contract` 的“超过1s”旧注释断言和 `test_heading_recovery_gate_contract` 的旧稳定窗口常量。验证：相关暂停协议、RTK超时、IO恢复、校准、围栏与脱困测试 194 项通过；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **回边断流等待与不可恢复失败直接转人工**：回边进入 TURN/SETTLE/DRIVE 后，RTK/IO 短暂断流先停车等待最多 `GEOFENCE_RECOVERY_DATA_WAIT_SEC=5s`，数据恢复后继续原回边，超时才中止；避免一次 1s 断流直接消耗一次恢复尝试。回边目标不可用、回边路径不在测区、回边位移超过 2m 等不可恢复几何失败直接置终态并 HOLD，等待人工，不再反复消耗自动恢复次数。验证：`test_geofence_recovery_behavior.py` 32 项，围栏锁存/脱困/校准/回边航向/围栏契约 69 项，共 101 项通过；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **电子围栏恢复重试保持位移约束并恢复路径阻断重试**：`geofence_recovery_requires_motion` 写入 `nav_context`，真实 `outside_allowed_region` 触发后跨自动重试保持；`recovery_data_unavailable`、`recovery_motion_inhibited`、`recovery_turn_blocked` 等失败原因不再把 `require_motion` 重置为 False。只有回边成功并沿原航点安全前进至少 `1m` 后才清除。路径阻断终态增加 `GEOFENCE_PATH_BLOCKED_RETRY_SEC=10s` 限频自动重规划；手动重新进入 AUTO 也会清除终态并恢复暂停前航段，避免永久停在 AUTO/PAUSE。回边成功后恢复次数仍按原 1m 安全前进规则重置，完成日志会打印当前次数。验证：`test_geofence_latch_behavior.py` + `test_geofence_recovery_behavior.py` 58 项，脱困/校准/围栏相关 85 项，共 143 项通过；Python 编译和 `git diff --check` 通过。未部署、未实车验证。

- **航向校准脱困提速、限位移并增加围栏检查**：普通小误差转向下限由 `3.342254` 提高到 `TURN_SPEED_MID=6.684508 r/min`，`ESCAPE_TURN` 使用 `TURN_SPEED_FAST=10.026761 r/min`；直行脱困保持巡航 `LINEAR_SPEED_BASE`，但时长由 `3.0s` 缩短到 `1.5s`（约 `0.52m`），避免一次走 1m 把车带出桥架走廊。进入直行脱困前若残余误差已 ≤`CALIB_TIMEOUT_ACCEPT_TOLERANCE=2°`，直接放行；否则检查计划直行线段是否在围栏/公共区域/桥架走廊内，不安全时取消直行并继续原地转向。脱困总超时由 `100s` 缩短到 `35s`，超时仍按 ≤2° 放行、否则报 2048。相关脱困/校准/围栏测试 139 项通过，Python 编译通过；未部署、未实车验证。同时修正 `test_calibration_timeout` 中因 `RTK_DATA_TIMEOUT=10s` 未同步的过期样本时间。

- **电子围栏恢复全程保持AUTO并增加真实位移确认**：真实越界（`outside_allowed_region`）在自动恢复预算内不再切HOLD，`trip_geofence_stop` 保持 `AUTO_CLEANING/PAUSE` 并直接调用 `_begin_geofence_recovery(auto_trigger=True, reason=reason)` 进入 `GEOFENCE_RECOVERY`；每次启动计一次尝试，3 次耗尽后才发 `h` 转HOLD等待人工。回边启动时清除 `_auto_heading_gate_pending`，`_service_geofence_recovery` 不再等待AUTO航向门控，由回边自身转向对准和 2° 容差保证航向。新增 `require_motion`：真实越界且起点尚未满足回边余量时，CONFIRM 不能直接完成回边，必须实际进入 DRIVE 并由可信 GPS 位移确认至少 `0.20m` 后才允许；已在允许区域内或被人工接管时不强制额外移动。CONFIRM 仍负责 3 帧在区确认、停稳和恢复路径检查，但不再单独代表回边完成。自动恢复耗尽时服务入口再次取消回边、补发 HOLD，禁止继续门控或重复打印“回边完成”。相关围栏/回边/脱困定向测试通过，Python 编译通过；未部署、未实车验证。

- **修复围栏规划阻断误报 1024 与真实越界恢复入口**（工作区未提交）：现场 17:19–17:20 的位置样本基本不变且底盘随后报告仍在允许区域，实际触发源是 `post_calib_lateral_recovery_outside_allowed_region` 连续三次规划阻断，旧逻辑把路径规划失败升级为 1024 并发送 HOLD，随后反复 AUTO/HOLD。现在候选路径阻断且可信位置仍在允许区域时保持 `AUTO_CLEANING/PAUSE`，进入终态等待位置或路径条件变化，不再上报 1024；首次确认真实 `outside_allowed_region` 时保持 AUTO 并立即进入 `geofence_recovery_active` 回边流程。新增终态和真实越界恢复回归，尚未部署或实车验证。

- **GEOFENCE_RECOVERY 驱动改为巡航速度并按目标距离降速**：回边直线驱动力由固定 `6 r/min` 改为 `LINEAR_SPEED_BASE`（约 `66.85 r/min`），前进/后退方向沿用原有左右轮符号；回边开始时记录目标点，距目标小于 `LOW_DISTANCE`（1.5m）时按现有 Stanley 公式 `max(0.3, distance / LOW_DISTANCE * 0.7)` 降速，最低约 `20 r/min`。原地确认放行逻辑未改，路径越界仍按原流程处理。`test_geofence_recovery_behavior.py` 25 项及相关围栏/脱困 50 项通过，Python 编译通过；未部署、未实车验证。

- **围栏候选路径规划移出导航执行器**（工作区未提交）：新增 `enable_geofence_candidate_path_planning` launch/ROS 参数，默认 `true`。启用时，航点恢复和校准后限幅回线的候选路径由独立进程计算，导航定时器在规划期间持续输出零速并继续处理 RTK/IO；同一位置、航点和围栏版本的失败请求缓存为阻断结果，避免每个恢复周期重复搜索。关闭时，航点恢复和桥架限幅回线只允许通过现有余量检查的直线段，必须使用中间候选点或限幅组合的路径直接停车，不绕过电子围栏安全判定。参数支持运行时 `ros2 param set /rtk_nav enable_geofence_candidate_path_planning false`，用于对照候选搜索是否造成导航调度延迟。新增独立规划器和 11 项回归；定向测试通过，Python 编译和 `git diff --check` 通过，尚未部署或实车验证。

- **005-8-7桥架超声波屏蔽配置**：路线文件 `005-8-7.txt` 头部 `@ultrasonic_suppression` 启用 `bridge-6-8`、`bridge-8-6_stop` 两个区域，`config/005-8-7.yaml` 同步新增同名 `ultrasonic_suppression.areas` 配置，允许 `WAYPOINT_MOVE` 和 `WAYPOINT_CALIB` 期间屏蔽这两个桥架区域新的超声波边界触发。仅现场配置变更，无代码行为改动。

- **RTK数据超时改为10秒**：`rtk_nav.py` 的 `RTK_DATA_TIMEOUT` 由 `1.0` 调整为 `10.0`，`RTK_ZERO_ANGLE_TIMEOUT` 派生自该常量随之变为 10 秒；未收到 `/wtrtk_data` 断流或 angle_x/angle_y 持续为 0 的判定、恢复窗口帧间隔上限、IO 断流备用定位新鲜度等所有引用点统一生效。同步修正 `rtk_nav.py` 和 `motor_control.py` 中错误码 8 注释及 `handle_rtk_data_timeout` 文档字符串里的"1秒"描述。两文件 Python 编译通过；超时行为变化未做实车验证。

- **电子围栏允许区域越界直接转人工与在途AUTO取消**：新增 `_geofence_position_inside_recovery_clearance()`，当前位置已满足回边余量（路线围栏、首点接入区或桥架走廊）时，越界停车不再自动回边——原地确认只会原样重跑越界路径，直接置终态并保持 HOLD 等人工处理；不满足余量时仍照常排队自动回边。自动恢复次数耗尽时补发 HOLD 并零速，取消仍在途的底盘 AUTO 请求，防止耗尽日志之后又执行一轮门控/回边。回边完成后清除越点恢复、force-bearing 状态与旧回边路径缓存，重置到点确认，从当前位置重新规划回线。屋脊直行脱困速度由 `15.6 r/min` 改为巡航速度 `LINEAR_SPEED_BASE`，避免坡面低速空转无进展。围栏锁存/恢复行为与屋脊脱困相关 56 项测试通过，Python 编译通过；未进行 ROS 构建/实车验证。

- **RTK超时连续恢复状态机与WTRTK诊断**（`0ba2dfa`）：`rtk_timeout` 暂停后进入恢复确认窗口，要求连续至少 5 帧新鲜 `/wtrtk_data`、帧间隔不超过 `1.0s`、定位与定向均为 Fixed、GGA 有效、航向有效且位置样本可信，并稳定 `0.5s`；满足后清除错误码 8、重建导航生成器、重新执行 AUTO 航向稳定门控，再恢复 `INITIAL_MOVE` 或 `WAYPOINT_MOVE`。恢复窗口内再次断流会清零计数并继续停车。WTRTK 驱动新增诊断：GGA/WTRTK 解析失败计数、原始帧最大间隔、`/wtrtk_data` 发布最大间隔、串口打开次数及最近打开/关闭时间，每 10 秒输出一次；未捕获异常返回退出码 1，供 launch 记录。新增 6 项 RTK 恢复测试；相关 158 项通过（3 项既有失败排除），Python 编译通过。已推送到 `origin/AIMotor`，未部署。

- **桥架到点计数被默认容差清零修复**（`59e7356`）：`_update_navigation_position()` 每收到一帧定位都调用 `_confirm_waypoint_arrival(target)`，使用默认 `0.10m` 容差；机器人在桥架端部 `0.11m` 处时，这次调用会把生成器按 `0.20m` 容差累计的到点计数反复清零，导致 `WAYPOINT_MOVE` 持续输出零速、车体静止。删除定位回调中的默认容差到点确认，到点计数只由导航生成器按当前航点/桥架容差消费新样本；非 Fixed/不可信定位仍立即重置计数。新增回归测试覆盖定位回调不得重置桥架到点计数；相关 123 项通过（3 项既有失败排除），Python 编译通过。已推送到 `origin/AIMotor`，未部署。

- **航向超时恢复与桥架近点循迹**：航向超时恢复时丢弃旧导航生成器并由定时器重建，数据仍不新鲜时保持暂停；桥架接近目标时保持航段方向，距离不超过 0.8m、航向误差不超过 5° 且横向误差不超过 0.16m 时抑制横向纠偏，较大偏差及恢复路径仍按原控制处理。离线专项 9 项通过；扩展测试中 2 项原有速度断言仍按 52 r/min，当前基线为约 66.85 r/min。尚未进行 ROS 构建或现场验证。

- **桥架到点前航向极限环与底盘状态同步修复**：现场航点 7（bridge-16-15-mid）在 0.2–1.0m 距离反复出现 `path_dir=-85.3° ↔ +4.8°` 切换和 force_bearing 90° 原地旋转，最终触发 `force_bearing_limit_cycle` 暂停；同时底盘切 HOLD/遥控后 `/robot_state` 仍显示 `HOLD/WAYPOINT_MOVE`，与 rpm=0 矛盾。`_resolve_waypoint_control_heading()` 现在只在距离小于 `BRIDGE_CLOSE_ARRIVAL_TOLERANCE`（0.20m）后才固定使用航点校准航向并缓存；0.20–1.0m 之间改用当前位置到目标的实时方位接近，不再提前切换到 +4.8° 校准角。底盘侧 `rtk_nav_status_callback` 在 `current_status != AUTO_CLEANING` 时忽略 `WAYPOINT_MOVE` 等活动航段状态；`publish_state` 在底盘非 AUTO 时把活动航段上报为 `PAUSE(chassis_*)`，消除 `HOLD/WAYPOINT_MOVE` 假象。`HOLD` 时 rtk_nav 本就停车并由 `pause_reason=force_bearing_limit_cycle` 等人工介入，状态层不再掩盖。新增接近方位/到点切换和底盘状态忽略测试；相关 53 项通过，唯一失败为既有 `CalibrationResult` NameError（HEAD 基线同样失败），Python 编译和 `git diff --check` 通过。

- **断流恢复后自动继续导航**：`boundary_io_timeout` 暂停后，连续 `0.5s` 新鲜 IO 即自动回到暂停前的 `INITIAL_MOVE`/`WAYPOINT_MOVE` 航段，重建 Stanley 航段并重复发布导航状态 2 秒，供底盘可靠切换；恢复窗口内再次检测到断流时清空已累计的稳定时间，避免晚到样本提前恢复。新增恢复窗口重置和定时器端到端恢复测试；相关 67 项通过，Python 编译和 `git diff --check` 通过。

- **rtk_nav IO 消费调度解耦**：现场日志显示 sensors_485 连续发布（seq 连续、最大间隔约 23ms），但 rtk_nav 在航向校准/越点恢复期间仍报 `/io_data` 超过 `0.50s` 未更新并停车，确认问题在消费端调度。`/io_data` 与 `/io_data_diagnostics` 改为独立 `MutuallyExclusiveCallbackGroup`，节点改用 `MultiThreadedExecutor(num_threads=2)`，其余回调和 10Hz 导航状态机仍在默认互斥组内串行。订阅回调只更新 `last_io_time`、四路原始状态和原始触发即时停车；去抖、确认、回退暂停移到 10Hz 定时器的 `_process_boundary_io_sample()`，原始触发零速保持 0.2 秒不变。断流在下一拍定时器前已恢复时，也通过待处理标志进入 `PAUSE`，避免晚到样本刷新时间戳后漏判。新增断流诊断日志：读取诊断帧末尾采样序号和发送时刻，输出 `发送端seq/采样年龄/丢帧`、`消费端间隔/本次断流`，并判定“消费端调度延迟”或“发送端采样停顿”。底盘 `/robot_state` 增加 `rtk_pause_reason`，状态摘要显示为 `PAUSE(boundary_io_timeout)`。相关 65 项测试通过；rtk_nav 全量（排除 ROS lint）650 项通过、109 项失败，HEAD 基线为 640 项通过、114 项失败，失败均为既有项；motor_control 349 项通过、19 项失败与基线一致；Python 编译和 `git diff --check` 通过。

- **桥架航点方向固定与 IO 恢复去抖**：航点 6 在桥架端部近距离时固定使用航点/桥架校准方向（`_get_waypoint_calibration_heading`），缓存到 `waypoint_effective_heading`，航向异常判断、校准目标、Stanley 控制和导航心跳统一使用；方向变化超过 `1°` 时清除旧 `angle_abnormal_count`、`heading_abnormal_start_time` 和航向超时，force-bearing 进入时清除旧航段缓存。`boundary_io_timeout` 恢复改为要求连续 `0.5s` 新鲜 IO 样本，单个迟到样本不再立即恢复；恢复后继续 2 秒重发导航状态。新增/更新 5 项方向与 IO 恢复测试；相关 169 项通过（3 项既有失败），Python 编译通过。未部署。

- **航点航向目标一致性修复**：桥架端部同一航点反复校准日志同时出现航段方向 `-159.7°`、实际控制方向 `-43°` 和诊断误差 `-18.9°/95.6°`。新增 `_resolve_waypoint_control_heading()`：桥架区域内同航点已发生 1 次以上航向异常且未进入 force-bearing 时，航向判断、校准目标、Stanley 控制和导航心跳统一使用当前目标方位；有效方向变化超过 `1°` 时清除旧 `angle_abnormal_count`、`heading_abnormal_start_time` 和航向超时。进入 force-bearing 时清除旧航段方向缓存。恢复分段校准 `POSITION_CORRECTION` 的 `continue`（此前改为 `return` 会使回位生成器提前结束）。新增 3 项航向一致性测试；相关 163 项通过（3 项既有失败），Python 编译通过。未部署。

- **rtk_nav 启动崩溃修复**（`60764f2`）：动态参数回调在构造函数早期注册，声明 `geofence_recovery_clearance_m` 时先于成员赋值触发，直接读取 `self.geofence_recovery_target_clearance_m` 导致启动即报 `AttributeError`。回调改用 `getattr` 容错，声明阶段跳过跨参数校验，运行期仍拒绝 target 小于 path clearance；新增声明阶段和拒绝路径回归。机器人端 `colcon build --packages-select rtk_nav` 通过，`test_calib_position_correction.py` 13 项通过；通过 MQTT `RESTART` 重启后服务 active，`rtk_nav` 进程存活，最新启动后无 Traceback，`/control/mode=NORMAL`、`/motor/state=DISABLE`、轮速 0。GitHub 已推送到 `60764f2`；gitea 镜像为只读且仍为 `0156f30`，机器人通过 bundle 合并到 `5ccce6a`，镜像同步后可正常 pull。

## 2026-12-03

- **滚刷加速度默认值调整**：步科 `kinco_acceleration_rps2` 默认由 `10.0` 调整为 `100.0 rps/s`，`kinco_deceleration_rps2` 保持 `10.0`；同步 `run.launch.py`、`motor_driver_kinco.py` 构造默认值、`motor_control.py` 独立运行默认参数、`README.md`、`AGENTS.md` 和 `docs/kinco_brush_driver.md`。`test_motor_driver_kinco.py` 的默认值和原始 ramp 断言更新；69 项通过，1 项 `kinco_motor_direction_4` 默认方向断言为改动前既有失败（launch 当前为 `1`，测试期待 `-1`），与本次无关。

- **节点异常重启与清扫续跑**（`2f2360e`）：`run.launch.py` 为 `wtrtk_serial_driver`、`magnetic_navigation`、`charging`、`mqtt_ros2_bridge` 增加 `respawn=True`，延迟分别为 1/1/1/2 秒；`sensors_485` 保持已有 respawn；`motor_control`、`rtk_nav` 不自动重启。新增 `test_progress_restore.py` 17 项通过；`test_progress_restore`、`test_progress_resume_contract`、`test_boundary_io_timeout`、`test_geofence_recovery_behavior` 与 `test_navigation_position_safety`（排除 2 项既有失败）共 89 项通过，Python 编译和 `git diff --check` 通过。现场时间 18:19-18:24。

- **边界IO断流显式暂停与自动恢复**：导航在 `/io_data` 超过 `0.25s` 未更新时进入 `PAUSE`，暂停原因设为 `boundary_io_timeout`，并继续输出零速；IO 恢复后自动回到原航段（`INITIAL_MOVE`/`WAYPOINT_MOVE`）并重建 Stanley 航段，不再只是静默停车。新增 5 项暂停/恢复回归，全部通过；Python 编译和 `git diff --check` 通过。

- **sensors_485 GPIO看门狗**：确认该节点已只做四路 GPIO 采集，使用 `10ms` 固定定时器发布 `/io_data`，不再依赖电池/充电 485 轮询；新增“3 秒无成功样本”看门狗，退出后由 launch 的 `respawn=True` 自动重启节点，GPIO 异常仍按 1 秒节流记录。Python 编译通过。

- **回边转向速度与打滑调位一致**：电子围栏自动回边的 `TURN` 阶段由 `TURN_SPEED_SLOW`（2.67 r/min）改为 `GEOFENCE_RECOVERY_TURN_SPEED`（6.68 r/min），与校准打滑调位速度 `CALIB_POSITION_CORRECTION_SPEED` 保持一致；新增 TURN 阶段输出回归。围栏恢复测试 22 项通过，Python 编译和 `git diff --check` 通过。

- **自动恢复超时终态与AUTO暂停看门狗豁免**（`5353c9d`）：自动恢复等待超过 90 秒后设置终态标志，后续定时周期不再重复排队，超时日志只输出一次；人工重新处理、重新进入 AUTO 或重新加载路线时，终态与恢复预算一起清除。Python 编译、围栏恢复和锁存测试通过；Kinco 超时回归用例验证修复分支，完整 Kinco 测试文件后段未正常退出，未宣称整套通过；未进行实车验证。

- **桥架限幅回线不安全时停车重规划**：校准后横向回线的完整前视被围栏拒绝时，先尝试 `0.5m/0.3m` 前视和 `100%/50%/25%` 补偿角；限幅组合仍不安全时，不再取消补偿继续原路径，而是调用 `_pause_geofence_recovery_path_blocked` 停车暂停，0.5 秒后重新规划，连续 3 次仍无安全路径才锁存 1024/HOLD。新增“限幅安全继续、限幅不安全暂停”决策回归，暂停重试到 1024 由既有围栏重试测试覆盖；围栏相关 36 项通过，Python 编译和 `git diff --check` 通过。

- **桥架回区确认余量**：桥架内恢复确认增加 `0.05m` 边缘余量，避免车体中心贴着 0.3m 走廊边缘就被判定为已回区、下一秒再次越界；新增桥架边缘不确认回归。围栏相关 35 项通过，Python 编译和 `git diff --check` 通过。

- **桥架内限幅回线与桥架短距离回边**：校准后横向回线的完整前视被围栏拒绝时，依次尝试 `0.5m/0.3m` 前视和 `100%/50%/25%` 补偿角，选择第一个仍在允许区域内的组合继续回线；全部不安全才取消本航段补偿。新增限幅回线、桥架回边目标和越界回边回归；围栏相关 95 项通过，Python 编译和 `git diff --check` 通过。

- **桥架边缘回线误锁存与恢复死循环修复**：校准后横向回线前视超出允许区域时，不再升级为 `post_calib_lateral_recovery_outside_allowed_region` 和 1024，而是仅本航段取消回线补偿、保持原路径继续，`post_calib_lateral_recovery_blocked` 在下一航段重新武装。新增桥架内确认、桥架恢复路径回退和回线阻停回归；围栏相关 92 项通过，Python 编译和 `git diff --check` 通过。

- **默认路线切换与旧路径清理**：`run.launch.py` 默认 `rtk_path_file` 改为 `cleaning_path/001-3Bay-E-E.txt`；删除已废弃的 `001.txt`、`001.fence.json` 和 `020_20261127_100322.*` 旧清扫路径。机器人端同步时保留其未提交的 `008-2-16`、`009-16-2`、`111`、`full_path_planner_dense.py` 现场修改，仅清理路径和已被重组取代的旧配置；未进行实车验证。

- **清扫路线配置重组与路径刷新**：旧 `001/002/007/bridge*` 等配置重组为 `001-3Bay-E-E`、`002-3Bay-E-W`、`003-3Bay-W-E`、`004-3Bay-W-W`、`007-3Bay-S`、`008-3Bay-M`、`009-3Bay-N`、`011-16` 等组件配置并删除旧 YAML/模板；修复 13 个配置中 `bridge-2-1` 第三个标定点误写为第二个 `calib_point_a`（改为 `calib_point_c`）以及 `005-8-7` 的 YAML 缩进。未进行 ROS2 构建或实车验证。

- **现场桥架标定点更新**：`002`、`005-8-7`、`006-5-6`、`007-3Bay-14-13`、`010-15`、`back6-4-home`、`bridge1-8`、`full` 等配置补充 `bridge-1-2` 五点标定并调整部分桥架区域的启用/注释状态，同步更新 `rtk_points.md` 点位记录和 `rtk_preview/rtk_points_1112.html` 预览数据。纯现场标定与配置数据，未运行代码测试。

- **进仓前置点近点绕圈与对准超时修复**：`LOADING_NAV_TO_GPS` 前置点到达阈值由 `0.10m` 放宽到 `0.20m`，真实进仓点仍保持 `0.03m`；前置点航向对准 60 秒超时时，若残余误差 ≤`5°` 放行进入直线行驶，真实进仓段仍严格失败。新增近点追踪、纠偏限幅、对准超时放行/失败和放宽阈值回归；进仓相关 4 个测试文件 54 项通过，Python 编译和 `git diff --check` 通过。

- **校准参数运行时可调**：重新注册 `add_on_set_parameters_callback`；`update_boundary_parameter` 现在处理 `enable_calib_position_correction` 和 `enable_calib_slip_compensation`，`ros2 param set` 后立即更新节点成员并打印 `[动态参数]` 日志，无需重启进程。新增回调注册与校准开关更新回归；`test_calib_position_correction.py` 11 项通过，Python 编译和 `git diff --check` 通过。

- **围栏自动恢复预算重置与耗尽日志节流**：修复人工恢复或围栏重载后 `geofence_auto_recovery_attempts` 仍保留旧值、下一次越界直接判定“次数已耗尽”的问题。补充人工/自动重进预算、耗尽日志、进度重置和公共接入路径回归；围栏相关 9 个测试文件 89 项通过，Python 编译和 `git diff --check` 通过。

- **故障位与导航阈值文档同步**：`README.md` 任务故障位表按当前代码重写，bit `2`（激光超时）已在 `build_error_code()` 停用并标为保留，补齐 `4/8/16/32/64/128/256/512/1024/2048` 的触发阈值与处置；修正 `1024` 为底盘停稳后自动重新进入 AUTO、最多 3 次、累计等待 90 秒；同步定位跳变 `实时速度 × min(样本间隔, 1 s) + 0.30 m`、Stanley 增益 `0.45/0.42`、校准后横向回线补偿 `≤20°`、超时 `6 s` 和前视 `1.0 m→1.5 m`。

- **00x 路线汇总与公共围栏刷新同步**：`batch_generate_paths.py` 现在跳过独立 `full.yaml` 的点位输出，按 `001`、`002`、`005-8-7`、`010-15` 等以 `0` 开头的三位数字配置排序生成组件路线，并从组件 TXT 原样合并生成 `cleaning_path/full.txt`，保留区域标记、屏蔽元数据和点位顺序，重新连续编号。`test_route_sync.py` 9 项、Python 编译和差异检查通过；临时配置批处理验证 8 个 00x 组件共 638 个点与 full 汇总一致，公共围栏 JSON 可解析。

## 2026-12-02

- **电子围栏误锁存和回边反复触发修复**：真实越界只按不同的新可信定位样本累计确认，候选恢复路径不可行改为停车、最多重规划3次，使用电子围栏覆盖完整安全路径，路径阻断不再直接冒充车辆实际越界。围栏清扫和恢复专项20项、底盘围栏请求契约6项通过；Python编译、launch语法和差异检查通过。

- **清扫结束收尾与校准后回线参数**：`auto_cleaning_finish_to_loading` 现在同时传给 `rtk_nav` 和 `motor_control`，默认值为 `false`；关闭时最后一个清扫航点直接完成并保持当前位置 `HOLD`，不追加进仓前置点，也不生成路线终点到进仓点的返仓桥接，避免结束后向进仓点移动再触发 `1024`。新增开关、前视/限幅和返仓桥接回归覆盖；相关定向测试 `21` 项、围栏收尾测试 `11` 项通过，Python 编译和 `git diff --check` 通过。

- **边界传感器抖动与人工确认停稳门控**：保留防跌落首次触发立即停车，将方向限制解除改为至少2帧且连续无触发0.3秒，避免 `mid_left` 短暂释放反复放行前进。新增边界稳定释放、停稳确认和驱动反馈时间戳回归测试；边界/RC接管专项32项、导航人工确认与完成专项10项通过；Python 编译和 `git diff --check` 通过。

- **转向后回线首步增强补偿**：针对滚刷长度 `1.0 m`、清扫间隔 `0.9 m` 时坡面下滑仍可能漏扫的问题，校准后横向回线启动后的首 `0.5 m` 使用 `1.0 m` 前视计算补偿角，超过该距离恢复原 `1.5 m` 前视；补偿角仍受 `15°` 上限、原有 `0.10/0.06 m` 触发/退出阈值、`2.0 m` 距离和 `6.0 s` 超时约束，电子围栏前视检查与实际首段/常规补偿距离保持一致。新增首步增强回归测试，回线专项 `13` 项通过，Python 编译和 `git diff --check` 通过；未进行 ROS2 构建或实车验证。

- **校准期间 RTK 失锁恢复竞态**：现场 11:20、11:34 的校准在定向 Float 时停转，恢复 Fixed 后生成器却在稳定门控准备完成前再次执行，瞬时质量变化又将失败误判为 `128/calib_stuck`。校准质量、暂停协议及分段回位测试 24 项通过；尚未进行 ROS2 构建或实车验证。

- **启动日志实时刷新**：`motor_start.sh` 启用 Python 与 ROS 日志流无缓冲，避免 `ros2 launch` 管道累积后成块写出；原分卷和 UTF-8 清洗保持不变。离线日志回归 3 项通过，远端独立管道测试在生产者运行时约 0.10 秒可见日志，远端 Bash 语法检查通过；脚本已部署，现场机器人正在自动清扫，未重启服务，实际服务刷新效果待下次安全重启后验证。

## 2026-12-01

- **校准期间RTK短暂失锁改为自动恢复**：首点或普通航点最终转向校准失败时，若当前定位/定向已离开双 Fixed，则保留原校准阶段和目标，进入可自动恢复的 `rtk_not_fixed` 暂停并置 RTK 质量错误码，不再错误升级为人工 `128/calib_stuck`；双 Fixed 恢复并通过航向稳定门控后重建校准生成器续行。校准质量分类和导航暂停协议 13 项通过；更广泛的质量/门控测试中有 6 项既有断言失败（期待不同的 Float 降级条件及 15 秒收敛常量）；Python 编译与差异检查通过，未进行 ROS2 构建或实车验证。

- **首点接入合并公共桥架围栏**：修复公共接入围栏加载时丢弃 `bridges` 的问题；首点接入的整段电子围栏检查现在同时合并路线和公共接入的 `areas`、`bridges`，保留“线段全程覆盖”安全约束，避免起点和首点都在允许区域内却因中间桥架走廊未参与检查而被错误锁定。新增公共桥架加载、合并及整段覆盖回归测试；`test_geofence_entry_area.py` 18 项通过，Python 编译和 `git diff --check` 通过；未进行 ROS2 构建或实车验证。

- **人工接管确认日志刷屏**：底盘进入 `HOLD` 并确认不处于 RC/Web 控制后，人工接管确认只发布一次并清除 pending，不再每 `0.5 s` 重复发布和记录 INFO 日志；等待停稳、人工介入暂停及 AUTO 模式保护逻辑保持不变。新增重复服务调用回归断言；导航完成及 RC 接管相关测试 38 项通过，Python 编译和 `git diff --check` 通过。

- **普通边界矫正按实际退距脱困**：普通直线脱困保留原有最短 2 秒及 15 秒总超时，新增沿触发时车头航向的有符号 UTM 位移判定，默认至少远离触发点 0.5 m，横向滑移不计入；达到退距后停车并等待四路传感器连续释放 0.3 秒，再恢复回正。边界停车、脱困及周期计数专项 55 项通过，Python 编译和差异检查通过；尚未进行 ROS2 构建或实车验证，0.5 m 须现场标定。

- **精简 RTK 暂停恢复重复日志**（工作区未提交）：定向 Float 与其他 RTK 质量异常统一沿用 `2.0 s` 去抖，避免单帧质量波动重复触发暂停日志；质量丢失、RTK 暂停、双 Fixed 恢复日志均增加 `5.0 s` 节流，底盘自动恢复暂停仅在首次进入或暂停原因变化时告警；移除同一恢复流程中重复的“从暂停恢复/从状态恢复”日志，保留单条导航恢复日志和零速保护。新增日志回归 3 项、`test_navigation_completion.py` 15 项和 `test_nav_pause_protocol_contract.py` 10 项通过；完整 `test_rtk_quality_loss_debounce.py` 仍有 4 项改动前基线失败，原因是既有断言期待 `8.0 s` 和旧日志字段，而当前源码原值为 `2.0 s`。

- **人工接管确认等待停稳反馈**（工作区未提交）：`motor_control` 收到方向键、HOLD 或 RC_ENABLE 等真实人工操作后先记录待确认，不在车辆仍运动时发送一次性确认；底盘进入 HOLD 且不在 RC/Web 控制时，由定时器按 0.5 秒节流补发 `/rtk/manual_intervention_ack=CONFIRM`。新增人工确认时序与新停车基准测试；定向 24 项通过。

- **边界停车区分反馈断流与正常减速**（bc8b837）：现场日志中 `[RTKNav] 边界停车等待底盘轮速反馈确认，/motor/drive_twist 缺失或过期` 属误报。`test_raw_boundary_stop_contract.py` 新增减速中不误报、过期反馈报 `stale` 2 项，并补齐 fixture 中 `_use_calibration_position_correction` 与 `turn` 替身的 `enable_position_correction` 参数，40 项全部通过；尚未进行 ROS2 构建或实车验证。

- **分段校准越点反向回正**（bc8b837）：分段校准越过目标或在坡上反向滑过起点后会反转回正，不再等 40 s 超时报 2048。`test_calib_position_correction.py` 新增越点、反向滑移和未越点仍按段停车 3 项测试通过；尚未进行 ROS2 构建或实车验证。

- **手动进仓先到 2.0 m 前置点**：手动 `LOADING`（`l` 键、MQTT）进入 `LOADING_NAV_TO_GPS` 后，先导航到沿 `loading_gps` 航向偏移 `loading_approach_distance_m`（默认 `2.0 m`）的前置点，到点阈值 `0.10 m`（与普通航点 `RTK_WAYPOINT_TOLERANCE` 一致）；到点后停车、重置对准，再按原流程接近真实进仓点（对准 → 直线 → `1.0 m` 重对准 → `0.03 m` 到点 → `LOADING_TURN`/磁导航接管），与 RTK 清扫结束追加的前置航点保持一致。新增 `test_manual_loading_approach_point.py` 15 项，覆盖前置点坐标与 `rtk_nav` 一致、方位指向前置点、到点切换真实进仓点并按 `-86°` 倒车对准、已在前置点跳过、非法距离回退、共用超时和 launch 参数传递；进仓相关回归共 54 项通过。

- **校准后横向滑移回清扫线**（754ffef 基础上修正）：航点转向后的起步保护阶段，横向偏差达到 `0.10 m` 时进入回线，在目标方位上叠加 `atan(|lat_err| / 1.5 m)` 的补偿角（上限 `15°`，偏右则向左补偿），偏差收敛至 `0.06 m`、回线行驶 `2.0 m` 或持续 `4 s` 后退出；偏差小于 `0.10 m` 时仍沿目标方位起步。`test_waypoint_tracking_recovery.py` 中起步保护与回线相关测试 18 项通过（新增 16 项，覆盖补偿符号与 `15°` 限幅、小偏差不补偿、桥架/倒车不触发、三种退出条件、传给 Stanley 的方位与 `bearing_only`、围栏沿补偿方位检查、心跳输出）；将围栏检查改回清扫线方向或回线时开启 Stanley 横向项，对应测试均会失败。

- **航点停车保持滚刷运行**：普通清扫航点到点后的零轮速确认和 `WAYPOINT_CALIB` 原地校准停车，不再把滚刷切为 `HOLD_ZERO`；旧 `Vector3` 同步继续发布滚刷转速，混合协议发送 `RUN`。新增滚刷动作契约测试 38 项通过；尚未进行 ROS2 构建或实车验证。

- **减少分段转向后的重复回位**：最终航向对准后，若双 Fixed 定位和 IO 新鲜、无边界触发、偏差未超限，且前往下一普通航点的方向及电子围栏检查通过，则跳过最后的原地回位；桥架和滑移补偿流程保持原判定。转向与脱困专项测试 15 项通过；尚未进行 ROS2 构建或实车验证。

- **提高自动导航巡航速度并放宽单轮硬上限**：基础轮速由 `52 r/min`（约 `0.272 m/s`）调整为 `0.35 m/s` 对应轮速（约 `66.8 r/min`）；`rtk_nav` 输出限幅和 `motor_control` 最终下发限幅由 `0.35 m/s` 放宽到 `0.40 m/s`（约 `76.4 r/min`），给差速纠偏中加速的一侧留出约 `0.05 m/s` 余量。语法检查、速度契约测试通过，与 HEAD 对比无新增失败用例；尚未进行 ROS2 构建或实车验证，需确认电机在 `76.4 r/min` 下扭矩与发热正常。

- **进仓位置恢复防背离与磁条接管**：位置恢复阶段加入磁条接管白名单，仍要求新鲜连续磁条、距进仓点不超过 `0.03 m` 和最终航向稳定；恢复到点后停车并重新进入航向校准。进仓与磁导航相关离线回归 32 项通过，未实车验证。

- **GPS 进仓接近改为目标点反向航向**：修正 GPS `LOADING_NAV_TO_GPS` 阶段错误使用固定磁导航航向 `-86°` 进行车头对准的问题。现场日志中原流程距离曾降至 `0.1 m` 后因目标方位跳变重新偏离至 `0.3 m`；进仓专项测试 25 项通过，Python 编译和 `git diff --check` 通过，尚未实车验证。

- **4G 拨号恢复阻塞与 FRP 启动等待修复**：WWAN 看门狗检测到 NetworkManager 已处于拨号状态时不重复执行 `nmcli connection up`，避免新激活取消现有 QMI 注册；单次拨号限制 45 秒，恢复单轮等待 45 秒，失败即进入 Modem 复位流程。远端 Bash 语法及 unit 校验通过；部署后 `network_watchdog_wwan.service`、`frpc.service` 均为 active，FRP 日志确认服务端登录和 `ssh-forlinx-fuyu` 代理启动成功，目标动态路由当前使用 `wwan0`。

- **MQTT 远程重新编译并重启**：`mqtt_ros2_bridge.py` 在控制主题和命令主题识别精确 JSON `{"command":"RESTART"}`，使用固定参数化流程进入 `/home/forlinx/robot_cleaning` 执行 `colcon build`、`source install/setup.bash` 和 `sudo systemctl restart motor_start.service`；请求先回报 `accepted`，构建或重启失败回报 `failed`，重复请求在前一次完成前忽略。新增 6 项 MQTT 重启回归测试；已完成 Python 语法检查和定向测试，尚未在 ROS2 设备上执行构建或重启验证。

## 2026-11-30

- **4G 拨号恢复阻塞与 FRP 启动等待修复**：WWAN 看门狗不再在 NetworkManager 已处于拨号状态时重复执行 `nmcli connection up`，避免 `new-activation` 取消正在进行的 QMI 注册；单次拨号命令限制 45 秒，超时后取消激活并按恢复失败流程立即复位 Modem，再等待蜂窝重新注册。新增 `frpc.service` 可移植模板，移除无限等待服务端 TCP 的 `ExecStartPre`，FRP 通过 `Restart=always` 自行重连，从而在 WWAN 专用路由移除后可经系统默认 Wi-Fi 路由尝试连接。

- **RTK Float 暂停后校准目标丢失修复**：`_calibrate_with_boundary_retreat()` 在 RTK/航向暂停销毁嵌套生成器时，`finally` 会把 `calib_target_heading` 恢复成暂停前的 `None`；恢复时 `_get_resume_path_direction()` 在首点（索引 0、无跨文件前置点）用 `current_gps` 作路径起点，车距航点仅 `0.04 m`，方位角逐帧变成 `-89.5°~-98.8°` 噪声（真值 `5.04°`），机器人转到 `-98.7°` 后报校准完成，切入下一航段又出现 `103.5°` 航向差并多转一次。新增 4 项回归测试（暂停保留目标、正常完成清除、恢复优先保存目标、近目标拒绝噪声方位）；`test_waypoint_tracking_recovery.py` 41 项通过，19 项失败与 d5bdd11 基线一致（基线 19 失败/37 通过），Python 编译通过；未进行 ROS2 构建和实车验证。

- **航向分段转向与平移回位开关**：`run.launch.py` 新增 `enable_calib_position_correction`（默认 `true`）并转发到 `rtk_nav`；`calibrate_heading_at_waypoint()` 对首点最终校准和普通航点最终校准固定按 `30°` 分段转向（现场约 `10°` 斜坡，实测 `angle_x/angle_y` 动态噪声大，暂不参与分段），每段停车稳定后若相对校准起点位移超过 `0.12 m`，保持当前航向做纯前进/后退平移回位，单段最多 `2` 次，最终仍超过 `CALIB_POSITION_DRIFT_TOLERANCE` 才停车。新增 4 项开关/分段回位测试；`test_calib_slip_compensation.py` 17 项、既有校准/屋脊测试 12 项通过；`test_waypoint_tracking_recovery.py` 37 项通过、19 项为改动前既有基线失败；Python 编译通过，未进行 ROS2 构建和实车验证。

- **遥控摇杆自动接管RC控制**：手动 `w` 等指令释放 RC 后，`/web_rc/motor_speed` 的左右轮速绝对值达到 `1.0 r/min` 时视为摇杆主动接管，复用 `RC_ENABLE` 的初始化逻辑保存当前模式/状态并恢复 `rc_control`；零速帧只更新缓存，不打断手动 `FORWARD`。新增摇杆接管与恢复限制回归用例，定向测试 79 项通过；排除缺少 ROS2 依赖的模块后全量 320 项通过，14 项失败和 3 项错误与基线一致。

- **RC 控制权下运动指令失效修复**：现场 09:04 发送 `w` 后状态切到 `FORWARD` 但速度一直为 0，原因是此前 `RC_ENABLE` 将 `rc_control` 置为 `True`，而 MQTT 裸字符串、MQTT 按键和小键盘路径只切换状态、不释放 RC；定时器在 `rc_control=True` 时只使用遥控通道速度，缺少新鲜数据即输出 0。新增 `test_rc_command_takeover.py` 6 项回归，连同 `test_kinco_brush_control.py`、`test_rtk_points_push_command.py` 共 62 项通过；排除缺少 ROS2 依赖的模块后全量 303 项通过，14 项失败和 3 项错误均为改动前已有的环境或基线问题。

- **进仓 GPS 接近与磁导航接管顺序修正**：保留清扫结束后距真实进仓点 `2.0 m` 的 RTK 前置点。新增中心信号、边缘拒绝、后退航向、距离门控和最终到点门控测试；验证待完成，未进行 ROS2 构建或实车验证。

- **运行日志降噪与低频心跳**：`motor_control` 的完整状态 JSON 成功发布日志降为 `DEBUG`，发布周期和 MQTT 载荷不变；状态、导航状态、故障码、充电故障或完成标记变化时输出一条 `[状态快照]`，其余每 `30 s` 输出一条 `[底盘心跳]`。按 76 分钟现场日志统计，完整状态 JSON 占总体积 88%，降级后预计约 `0.5～0.9 MB/76 min`，约为原来的 1/10～1/15。

- **RTK运动指令超时容忍与故障上报**：底盘对导航运动指令的消息新鲜度和断流停车期限由 `0.5 s` 延长到 `2.0 s`，减少短暂调度或通信抖动导致的任务中断；两种底盘协议超时均锁存 `ERROR_RTK_TIMEOUT`（故障码 `8`）、停车、切换 `HOLD` 并立即发布状态。`test_kinco_brush_control.py` 51 项通过，Python 编译和 `git diff --check` 通过；尚未现场验证。

- **MQTT push 提交 RTK 点位**：`/robot_cmd` 新增 `{"command":"push"}`；`motor_control` 在后台执行 `bash tools/commit_rtk_points.sh`，脚本只 `git add src/rtk_nav/rtk_nav/config/rtk_points.md`，有变化时提交 `data: update RTK points`，随后推送当前分支。设备 `origin` 是 GitHub 的 Gitea 只读镜像，脚本优先使用已配置的 `github` remote，否则使用默认 `git@github.com:J123123-oss/robot_cleaning.git`（可用 `RTK_POINTS_GITHUB_URL` 覆盖），推送前临时把 `origin` 切到 GitHub，结束后通过 `EXIT` trap 恢复原 Gitea 地址，由镜像同步。

- **屋脊航向脱困方向自适应**：`calibrate_heading_at_waypoint()` 的直行脱困不再用绝对航向变化判定有效，改为比较直行前后目标航向误差：误差缩小且降至 `15°` 内时恢复 `NORMAL_TURN`；误差增大超过 `2°` 时切换转向方向并反转下一次直行方向；两个方向都使误差增大时立即停止脱困并进入现有 `calib_stuck` 暂停。新增直行反向、接近目标恢复普通校准、双向恶化停车 3 个回归用例；`test_roof_ridge_heading_escape.py` 9 项通过，校准、位置和边界相关 117 项通过；`test_waypoint_tracking_recovery.py` 与 `test_segment_direction_recovery.py` 共 20 项失败为改动前既有基线（缺 AST 夹具成员或模块级辅助函数、航段缓存断言）。现场时间 15:48。

- **坡面横向滑移恢复入口修正**：新航段首帧或暂停恢复时，若首次航向异常且前进航段横向偏移达到 `0.15 m`、目标距离大于 `LOW_DISTANCE`，先校验当前位置至目标点的电子围栏覆盖，再按目标方位校准并进入原有方位角恢复；围栏拒绝时停车锁定。坡面、滑移补偿及航段恢复测试共 45 项通过，1 项航点校准后缓存测试失败；Python 编译与差异检查通过。

- **进仓前置点默认距离改为 2.0 m**：`run.launch.py` 的 `loading_approach_distance_m` 默认值由 `0.5` 调整为 `2.0`，RTK 清扫结束后追加的前置航点改为沿 `loading_gps` 航向、距真实进仓点 `2.0 m`，到点后仍进入现有 `LOADING` 并对真实进仓点执行后退磁导航流程；电子围栏 `route_end_to_loading` 仍使用该前置点，几何生成逻辑未变。调整原因是 2026-11-30 14:50–15:05 现场日志显示，`0.5 m` 内启动 `LOADING` 时 GPS 方位角噪声大，且 `LOADING_NAV_TO_GPS` 按目标方位自行选择前进/后退，曾以面向进仓点的约 `103°` 航向前进到点，距目标航向 `-86°` 差 `168°`；同时磁导航航向目标在进入 `LOADING` 时锁定为当时车头角（第 2 次约 `107°`、第 3 次约 `-109°`），与 `-86°` 不一致，磁条搜索在 `40 s` 后退超时或 `mask=0x00` 后失败。
- **进仓航向与磁条接管修正**：`LOADING` 的磁导航目标航向改为始终使用 `loading_gps` 的进仓航向（`-86°`），进入 `LOADING`、到达进仓点、角度调整完成和切换磁导航时都会刷新，不再锁定进入时的车头角；删除每次进入 `LOADING` 将 `loading_turn_target_deg` 翻转 180° 的旧逻辑。`test_loading_gps_magnetic_handoff.py` 等进仓专项测试 21 项通过；`motor_control` 其余测试 288 项通过、13 项失败均为改动前既有基线（缺 `motor_driver(AIMotor_ros1).py`、CAN mock 和 Kinco 默认值断言）；`py_compile` 与 `git diff --check` 通过。

- **坡面转向恢复与脱困失败停车**：航点最终校准完成后，前 `3 m` 或 `4 s`（先到者）以 `0.6` 倍速度按目标点方位 bearing-only 行驶，期间跳过 15° 航向异常重校准，避免坡面起步滑移反复触发停车对准；首个航点和普通航点切换都会启用，force-bearing 或越点恢复接管时自动结束。`SLOPE_RECOVERY_LATERAL_OFFSET` 从 `0.30 m` 降到 `0.15 m`，覆盖现场 13:57 横向误差约 `0.2 m` 仍按路径方向重校准的情况。
- **校准滑移补偿关闭时回原航点重试**：`enable_calib_slip_compensation=false` 时不再生成或使用预偏置点，校准后位置超差的自动回对准、Stanley 终点、越点恢复和到点确认均回到原航点；只有开关打开时才计算预偏置点并检查 `0.8 m` 转向包络，避免关闭后仍在未校验围栏的预偏置点转向。回对准到位后，无论是否启用补偿，都须通过停车后的新鲜轮速反馈确认停稳再执行最终转向。
- **自动航向校准屋脊脱困（待现场验证）**：自动校准检测转向在 3 秒内未朝目标方向进展 2° 后，停车并等待停车后的新鲜底盘反馈，再前进 3 秒、尝试转向；先按目标点侧向选择方向，失败多次后尝试反方向，两方向耗尽或超时停车。屋脊脱困、校准超时、边界停车和滑移补偿组合离线测试 56 项通过，Python 编译通过；本机完整测试受缺少 ROS2 ament 依赖阻塞，排除三个依赖项后 505 项通过、56 项失败、4 项跳过，其中 3 项夹具兼容问题随后已修复，其余失败未逐项基线比对。
- **滚刷过流判断改用电池总电流**：现场发现 AIMotor 单个滚刷电流反馈存在误报，例如电机 4 显示 `4.68 A`，但传感器未触发且实际保护依据不可靠。新增保护调用链回归测试；尚未进行 ROS2 构建或实车验证。
- **校准后起步恢复原有速度**：保留航点最终校准后的 `bearing-only` 方向保护和 `3.0 m/4.0 s` 生命周期，但移除其额外的 `0.6` 倍速度限制。新增回归断言覆盖 bearing-only 生效时仍使用全速；尚未进行 ROS2 构建和实车验证。
- **校准滑移补偿默认启用**：根据现场要求恢复 launch 与导航节点的 `enable_calib_slip_compensation` 默认值为启用。预偏置接近段、回原航点直线和 `0.4 m` 保守转向包络继续全部通过电子围栏检查，否则锁定停车。
- **清扫区域围栏默认外扩**：路线规划器和公共接入区域生成器的 `area_expansion_radius_m` 从 `0.6m` 调整为 `0.8m`，`bridge_expansion_radius_m` 保持 `0.3m`。默认值契约测试通过；未进行 ROS2 构建或现场验证。

## 2026-11-29

- **校准滑移安全补偿开关**：`enable_calib_slip_compensation` 在 launch 和导航节点中默认启用。虚拟机隔离目录专项测试 9 项通过，`colcon build --packages-up-to rtk_nav` 三包构建通过；未实车验证。
- **清扫结束进仓前置点**：RTK 清扫路线结束后追加 `loading_gps` 航向正方向、默认 `0.5 m` 的前置航点，距离通过 `run.launch.py` 的 `loading_approach_distance_m` 配置；到点后仍进入现有 `LOADING`，其目标保持真实进仓点并继续原有倒车流程。前置点、围栏桥接及滚刷相邻测试共 44 项通过，Python 编译和 `git diff --check` 通过；全量 RTK 测试因当前环境缺少 `ament_copyright`、`ament_flake8`、`ament_pep257` 无法收集。
- **坡面滑移首轮航向恢复**：普通前进航段连续 5 帧航向误差超过 15°，且横向偏移至少 0.30 米、距目标超过近点减速距离时，首轮就校准到当前位置至目标方位并按原有距离调速接近，小于 `LOW_DISTANCE` 时继续减速；无明显横向偏移仍校准到固定路径方向。坡面专项 10 项通过；未实车验证。
- **自动暂停与人工接管状态隔离**：航点校准后的 `force_bearing_limit_cycle`、持续背离和其他人工处理类暂停，在导航主动请求 `HOLD` 或底盘从 `AUTO_CLEANING` 切换到 `NORMAL` 时不再自动设置 `manual_intervention_seen`，避免状态机切换被误报为人工已处理。新增自动 HOLD、自动 NORMAL 和人工确认门控回归测试，相关定向测试 24 项通过；完整恢复测试仍包含 18 项既有 AST 夹具缺失或历史基线失败，未进行 ROS2 构建或实车验证。
- **倒车脱困同步滚刷方向**：导航根据边界抑制后的最终左右轮速识别前进或倒车，倒车期间向两种底盘运动话题发送负滚刷转速；原地转向、暂停和恢复过程中保留最近一次有效行驶方向，恢复前进后自动切回正向。滚刷方向专项测试 37 项、边界脱困专项测试 38 项通过，Python 编译和差异检查通过。
- **首点长距离接入限制倒车**：首点接入距离不超过 `10.0 m` 时保留最小转角方向选择，允许短距离倒车；超过 `10.0 m` 时强制按目标方位前进，避免长距离点位因航向差大于 90°持续倒车。新增 10 米边界回归测试，相关测试 7 项通过；尚未部署到设备。
- **HOLD 后保留导航暂停上下文**：`/rtk/nav_context` 改用 `RELIABLE + TRANSIENT_LOCAL` QoS，晚加入的诊断订阅者可以读取最后一条暂停快照；底盘状态回调在收到 `HOLD` 或其他状态变化后立即发布上下文，确保 `pause_reason`、`pre_pause_state` 等字段不会等到下一个定时发布周期。远端本次运行进程在源码更新前已启动，未加载 `c3e083c` 的边界退距修复；需重建并重启服务后验证现场行为。
- **Wi-Fi 历史连接快速恢复**：恢复时先扫描当前可见的已保存 Wi-Fi profile，按可见性和自动连接优先级逐个尝试；单个 profile 连接后最多等待 8 秒拿到 IP，未就绪就立即继续下一个历史 Wi-Fi，避免卡在失效热点。远端 Bash 语法检查通过，服务重启后为 `active/running`，`forlinxfrp` SSH 隧道保持可用。

## 2026-11-28

- **full.yaml 公共首点接入围栏**：现场 `bridge2` 首点接入失败的原因是运行时只加载路线旁的桥架围栏，没有将 `full.yaml` 生成的公共场地几何作为接入区域。使用现有稠密规划器的三点区域计算和围栏导出逻辑生成 `cleaning_path/common_entry_area.fence.json`（UTM 49S、16 个区域、33 条区域衔接走廊）；日志记录的当前位置到 `bridge2` 首点整段均通过围栏验证。
- **公共首点接入围栏一键更新**：新增 `generate_common_entry_area.py`，读取 `full.yaml` 并复用现有稠密规划器生成区域围栏和衔接走廊，默认原子更新 `cleaning_path/common_entry_area.fence.json`。生成结果、现场首点整段覆盖和 CLI 写出回归测试通过；当前环境缺少 ROS2 `rclpy`，未执行 ROS2 构建或实车验证。
- **公共首点接入围栏自动刷新**：`rtk_nav` 启动和切换路线时自动检查 `full.yaml` 与默认公共围栏的修改时间。生成器、默认加载、显式路径和失败保护回归共 34 项通过；当前环境缺少 ROS2 `rclpy`，未执行 ROS2 构建或实车验证。
- **边界转向后的安全退距**：现场 `back_left` 在航向校准转向时反复触发，旧逻辑在传感器释放后立即结束 P1 脱困，实际只沿安全方向移动约 0.08 米便再次转向，最终以 `boundary_retreat_timeout` 进入 `HOLD/PAUSE`。新增释放后持续直线脱困回归测试，定向测试 3 项通过；尚未部署到设备。
- **状态上报成功日志降级**：将 `motor_control` 的完整状态成功发布日志从 `INFO` 调整为 `DEBUG`，默认运行日志不再周期性打印完整 JSON；状态消息发布逻辑和发布异常的 `ERROR` 日志保持不变。新增回归断言确认成功发布不调用 `INFO` 且仍保留 `DEBUG` 调试日志；`test_motor_current_payload.py` 定向测试 3 项通过，Python 编译和差异检查通过。
- **校准滑移预偏置接近**：普通航点最终转向后位置超差时，根据转向前后可信坐标估计滑移，在原航点反方向设置最多 0.4 米的临时接近点；仍执行停车确认、围栏检查、前后方向选择和三帧到点确认，最终转向后以原航点位置决定是否切点，最多重试两次。定向离线测试 14 项通过；导航相关三个测试文件共 104 项通过、14 项失败，失败对应既有旧夹具及缺失配置；语法与差异检查通过。
- **校准后转向偏移容差**：现场航点 2 在最终转向后偏离 0.63 米，自动回对准两次后仍偏离 0.39 米并进入 `calib_stuck`。新增阈值回归断言；离线验证结果记录于本条。
- **航点校准后打滑自动回对准**：普通航点最终航向校准成功后，若定位可信但车体中心距原航点不小于 `0.30 m`（原地转向打滑，或转向中心与定位参考点不重合），不再直接按 `calib_stuck` 人工暂停，而是保持当前航点，复用 `waypoint_recovery_pending` 的停车确认、围栏校验、前进/倒车选择和低转向直线恢复流程回对准，到达后重新执行到点确认和最终航向校准。新增回对准分支、定位不可信暂停和重试预算耗尽回归用例；`test_boundary_calibration_contract.py`、`test_calibration_timeout.py` 及 `test_waypoint_tracking_recovery.py` 相关用例通过，其余失败为改动前基线（缺配置、旧 AST 夹具）。
- **航向异常重校准目标修正**：`multi_waypoint_nav_generator` 的 WAYPOINT_MOVE 航向异常重校准原先传入 `control_heading`（当前车体实测航向），校准目标等于当前航向，误差立即为 0；现场恢复清扫时横向偏差 3.8 m，右转纠偏超过 15° 触发重校准后，日志持续打印“重新校准到路径方向 27°/26.9°”（实际路径方向 4.7°），约 5 Hz 循环 55 次直至 15 s 航向超时暂停。新增前进和桥架倒车两种重校准目标回归测试；相关定向测试通过，先前失败的 `test_uncommanded_turn_still_stops_and_requests_recalibration` 恢复通过。
- **4G 动态路由与 FRP 回退**：WWAN 看门狗按当前 `wwan0` 地址和网关动态维护 FRP 服务端 `/32` 路由，连续 3 次 4G 探测失败后移除专用路由并重建 `frpc`，让新控制连接回到 Wi-Fi 默认路由（metric 100）；4G 地址或路径变化时同样重建连接，避免已有 TCP 会话继续锁在旧出口。远端 Bash 语法检查通过，两个服务连续观察期间保持 `active/running`，`forlinxfrp` SSH 可用；未强制中断 4G 做现场切换测试。

## 2026-11-27

- **电子围栏弯点与区域余量**：桥架走廊增加圆角连接区，消除分段矩形在拐角外侧的几何缺口；围栏副文件支持清扫区域和桥架分别设置外扩半径，当前规划器和 `001`、`020_20261127_100322` 路线副文件分别调整为 `0.6 m` 与 `0.3 m`。虚拟机 ROS2 Jazzy 隔离目录中三个依赖包构建成功，围栏几何、首点公共区域和桥架加载专项测试 22 项通过；扩展测试有既有断言不符及隔离副本缺配置导致的失败，尚未进行实车验证。
- **桥架入口最小转角倒车接入**：依据路径文件现有区域注释识别 `bridge` 区域；在前一清扫区域末点比较前进/倒车转向，前进转角大于 90° 时校准到倒车接入方向，并使桥架入口航点用同一方向闭环跟踪。新增方向阈值、末点校准、方向锁定、倒车轮输出和共享减速回归测试；桥架专项测试 9 项通过，Python 编译和 `git diff --check` 通过。
- **RTK 转向与首点接入**：首点倒车使用运动方向计算 Stanley 航向并交换左右轮输出，异常恢复对准倒车车体航向；首点最终校准失败不再视为到点。Windows 本地定向回归 93 项通过；虚拟机 ROS2 Jazzy 独立目录中 `custom_msgs`、`motor_control`、`rtk_nav` 构建成功，专项测试 114 项通过。
- **初始移动越点与 RTK 指令超时**：首点接入检测到投影越过目标后立即停车，确认底盘停稳后按当前位置重建接入段并重新校准航向，围栏校验通过后恢复跟踪；传统 RTK 轮速指令超过 0.5 秒未更新时复用故障码 8，清零轮速和滚刷、切换 HOLD 并立即发布状态。新增首点越点和轮速超时回归测试；定向测试 2 项通过，Python 编译检查通过，未进行 ROS2 或实车验证。
- **恢复 FRP 默认路由选择**：移除 WWAN 看门狗对 FRP 服务端的 `/32` 路由增删逻辑，避免 4G 正常时强制 FRP 流量经 `wwan0`。看门狗仍独立探测并恢复 4G，FRP 回到 NetworkManager 已配置的默认路由优先级（Wi-Fi metric 100、4G metric 700）；现场部署与路由验证待完成。
- **Wi-Fi 看门狗跳过不可见网络**：恢复流程只尝试本轮扫描中可见的已保存无线 profile，不再依次激活扫描不到的历史网络，避免 NetworkManager 因 `new-activation` 在无效网络间切换并延长断网。远端脚本已部署，SHA-256 与本地一致；远端 Bash 语法检查通过，`network_watchdog_wlan.service` 重启后为 active。
- **恢复现场 020 清扫路径**：从 `forlinxfrp` 现场备份恢复 `020_20261127_100322.txt`、配套 `.fence.json` 和 PNG 预览到仓库；本地与远端文件 SHA-256 一致，围栏 JSON 解析通过，航点文件共 268 行。现场路径恢复未改动远端导航服务状态。
- **RTK重启后续扫阶段恢复**：`RESUME` 恢复快照中的路线和未完成航点，但不复用重启前的 `INITIAL_MOVE` 或航向校准生成器，统一从当前位置重新规划到该航点；仅在底盘 `DISABLE` 或 `ENABLE` 状态下接受，`HOLD`、进出仓和清扫过程中拒绝；保持停止，仍需人工执行 `ENABLE` 和 `AUTO_CLEANING`，且沿用定位、围栏和 IO 门控。新增覆盖恢复状态白名单和拒绝场景的回归用例；恢复专项测试 38 项通过，Python 语法检查与 `git diff --check` 通过；未进行 ROS2 或实车验证。
- **首点转向卡滞回归覆盖**：补充现场 `100.98°` 车体航向与 `-81.40°` 首点方位的回归用例，确认首点接入选择反向车体航向 `98.60°`，避免旧版直接原地转向约 `177.6°` 并在 40 秒校准超时。当前源码已包含首点前进/倒车小转角选择逻辑；现场需重建 `rtk_nav` 并重启导航节点后，以启动日志中的“选择BACKWARD”确认新代码生效。
- **电子围栏HOLD误报人工接管**：越界锁存期间，导航节点不再把电子围栏触发的 AUTO_CLEANING→HOLD 状态变化记为人工接管，也不再将备用定位会话改写为人工接管原因；保留 1024 锁存、自动回边和当前航点恢复门控。暂停协议及围栏锁存/回边相关离线测试共 42 项通过，Python 语法与 `git diff --check` 通过；未进行 ROS2 或实车验证。
- **Wi-Fi 看门狗恢复**：已有连接、IPv4 地址及网关路由时，目标服务器探测失败不再触发重连；连接历史 profile 时限制命令等待时间，并优先尝试扫描可见的网络。现场已部署并启动服务，后续观察期间 SSH 连接中断，尚未验证长期稳定性与断线恢复效果。

## 2026-11-26

- **LOADING磁导航与角度校准**：磁条边缘信号持续时不再打断 `RIGHT/LEFT_RECOVER` 回正阶段；磁导航纠偏数据失效时优先使用新鲜原始 mask 回退，否则进入受控搜索并停车等待恢复。新增回归测试，进仓相关测试 12 项通过；未进行 ROS2 或实车验证。
- **任务完成清除故障码**：任务完成收尾时同步清零 RTK 故障状态和电子围栏 1024 锁存；底盘收到有效 `COMPLETED` 后清除任务级低电量、进仓超时和围栏故障，避免完成状态继续上报中途故障码。新增导航与底盘回归测试，相关测试通过；未进行 ROS2 或实车验证。
- **重合航点与切点偏移**：新航段短于 0.10 米或切点时已越过终点 0.30 米以上且尚未到点时，先停车并等待停车后的新鲜轮速反馈，再检查电子围栏直线路径，选择转角较小的前进或倒车接近；转向后按当前位置重新计算目标方向并确认停稳。定向测试 9 项及航段、定位相关回归 54 项通过；未进行 ROS2 或实车验证。
- **航点越点与低转向恢复**：常规 Stanley 航段新增基于未截断投影、连续新定位样本和到目标距离持续增大的越点检测。定向测试 5 项通过，`rtk_nav.py` 编译通过；完整旧测试文件仍有与本改动无关的基线夹具缺失和已删除辅助函数失败，未进行 ROS2/实车验证。
- **Wi-Fi 看门狗历史连接恢复**：修正 `network_watchdog_wlan.sh` 仅触发扫描、不主动连接历史 Wi-Fi，以及断开后依赖空的当前连接名执行 `nmcli device connect` 的问题。恢复流程现在会按自动连接优先级匹配当前扫描到的已保存无线 profile，失败后继续尝试其他 profile；已在 `forlinxfrp` 设备上重启服务并验证日志进入历史 Wi-Fi 连接流程，设备当时仍处于 `iPhone` DHCP 配置阶段。
- **首点接入与电子围栏回边**：为路线接入加载可选的现场标定公共区域，逐段验证当前位置到首点完全处于公共区域或路线围栏并集内，不同起点按当前位置重新计算接入方向并选择转角较小的前进/倒车；离开首点阶段后恢复路线围栏。定向离线回归 185 项通过；现场公共区域标定文件尚未提供，未进行 ROS2/实车验证。
- **路径切换状态门控**：修正路径切换状态判断，路径切换仅允许在 `DISABLE` 状态下执行，`ENABLE` 等其他状态拒绝并记录当前状态；新增回归测试覆盖 `DISABLE` 放行和 `ENABLE` 拒绝。定向测试 2 项通过，未进行 ROS2 现场验证。
- **电子围栏坐标投影**：为导航 UTM 转换补齐标准比例因子 0.9996，使定位与规划器围栏处于一致坐标系，避免现场位于围栏内时误报越界。包含围栏加载解包修复；围栏、定位及航段恢复相关离线测试 69 项通过，现场未进行实车验证。
- **电子围栏加载**：修正进仓点及路线两端的 UTM 坐标转换按四个值解包导致围栏加载失败的问题，保持原有通道几何与故障停车逻辑。离线围栏相关测试 18 项通过；机器人导航包构建通过，并用现场 `001`、`bridge1` 路线及围栏文件离线验证加载成功。
- **START RTK 固定解门控**：START 出仓前增加最新 WTRTK 双 Fixed 且定位数据有效检查；非固定解或数据无效时保持原状态、拒绝执行任务，并复用 `ERROR_RTK_NOT_FIXED = 4` 上报故障。新增回归测试，相关 `motor_control` 测试 83 项通过；未进行 ROS2 现场验证。
- **低电量自动回充状态**：修正 `DISABLE` 状态收到 `charging_i <= 1.0A` 时未重新设置 `is_charge_paused` 的问题。新增充电门控回归测试，聚焦测试 29 项通过；未进行 ROS2 现场验证。
- **满充后重复启动**：修正充电完成后本地磁导航末端电平再次无条件启动充电的问题。满充暂停期间屏蔽本地电平触发，电量低于或等于 90% 时通过原有等待及磁导航条件恢复充电；充电门控离线测试 33 项通过，未进行 ROS2 现场验证。
- **进仓 GPS 寻点磁条接管**：进仓 GPS 航向微调、GPS 导航和位置恢复阶段连续检测到 2 帧新鲜磁条信号后，停车并切换到现有磁导航后退流程，避免低速打滑导致进仓卡在 GPS 微调阶段。新增回归测试，进仓磁条接管和充电门控相关测试 43 项通过；未进行 ROS2 现场验证。

## 2026-11-25

- **虚拟机 DDS 网卡**：修正 `/home/ubuntu/cyclonedds.xml` 将不存在的 `192.168.0.245` 改为当前接口 `ens37`。在虚拟机交互式 shell 中使用 `/usr/bin/python src/rtk_nav/rtk_nav/full_path_planner_dense.py` 验证通过，成功生成 261 个路径点；原配置已备份为 `cyclonedds.xml.bak-20261125-stale`。
- **多区域路径规划启动**：修正 `full_path_planner` ROS 入口指向已不存在的模块，改为当前稠密规划器；配置和输出目录基于脚本位置解析，避免因 Linux 用户名不同而启动失败。新增入口回归测试通过；虚拟机重建 `rtk_nav` 并运行 `ros2 run rtk_nav full_path_planner`，成功读取 `001.yaml`、生成 144 个路径点和围栏，几何校验通过。
- **001 清扫路径生成**：在虚拟机按两区域 `001.yaml` 生成 261 个路径点，电子围栏检查通过；将 `001.txt` 和 `001.fence.json` 传回并纳入版本控制，PNG 预览仅保留本地。规划器报告区域 0 终点至区域 1 起点约 58.68 m，路径文件在两区域间插入桥接段；部署前仍需确认现场路线是否允许该衔接。
- **启动配置**：更新固定进仓 RTK 航点及航向，默认启用电子围栏；可通过 `enable_geofence:=false` 关闭。离线检查启动文件 Python 语法和提交差异；尚未现场验证进仓点位及围栏行为。
- **RTK 采点与预览**：追加 13 条现场定位记录，新一批序号为 1–13，原记录序号保留；重新生成布置图 1112 预览页面。离线核对页面与记录文件的 88 条点位及经纬度一致，JavaScript 语法检查通过；页面未加载标定文件，尚需现场标定验证。

## 2026-11-24

- **馥裕搅拌站坡面模板**：参照 `002.yaml` 增加按图纸编号和坡面方向命名的清扫区域模板，A/B/C 经纬度留空；坡向、区域数量、桥接及清扫顺序须现场确认。离线检查 YAML 结构与默认参数，未进行现场采点和路径验证。
- **RTK 图纸默认标定**：双击启动默认布置图预览时，使用 `config/rtk_calibration.json` 和当前采点重新生成页面；教程补充启动、导出和更新默认标定的步骤。离线回归测试 4 项通过，当前四点拟合 RMSE 为 `0.60 px`，页面 JavaScript 语法检查通过；尚未进行现场独立点位验证。
- **RTK 图纸点位仿射标定**：修正 `tools/plot_rtk_points.py` 中仅用相似变换拟合导致的横纵比例不一致、三点 RMSE 异常和两点方向反转问题。教程补充控制点选择、第四点交叉验证和 RMSE 判断规则。

## 2026-11-20

- **IO 断流测试开关**：`run.launch.py` 新增 `enable_sensors_485` 和 `enable_io_timeout_protection`，默认均为 `true`。重点离线测试 153 项通过，全量回归新增测试后 617 项通过；剩余失败和收集错误与基线一致。
- **自动清扫防跌落**：IO 超过 0.25 秒未更新时停车，已启动的脱困转为人工处理。全量离线回归 613 项通过，61 项失败和 10 项收集错误均与改动前一致。
- **RTK 边界传感器**：首点接入、正常循迹和备用定位按即将执行的平移方向筛选传感器，原地转向检查四路。导航相关离线测试 105 项通过，22 项既有失败均在改动前版本复现。
- **运行日志编码**：`motor_start.sh` 固定使用 UTF-8 并关闭 ROS 彩色输出；分卷脚本去除 ANSI 样式码，将无效 UTF-8 字节转为 `\xNN` 文本，按实际写入字节数切分日志。离线测试 38 项通过，Bash 语法检查及模拟启动落盘验证通过。
- **RTK 定位跳变保护**：普通 RTK 样本的允许位移改为 `实时速度（m/s）× min(样本时间差, 1.0 s) + 0.30 m`。离线验证 65 项通过，21 项既有航向与循迹测试失败已在改动前版本复现。

## 2026-11-19

- **RTK 瞬断自动恢复**：`/wtrtk_data` 超时后保持 `AUTO_CLEANING/PAUSE`，连续 `0.5s` 收到新鲜双 Fixed 数据后清除 `rtk_timeout`，重建导航生成器并恢复原 `INITIAL_MOVE` 或 `WAYPOINT_MOVE`。恢复窗口内再次断流会重新计时，补充自动恢复回归测试。

- **自动暂停与 WTRTK 恢复**：电子围栏首次越界和可恢复导航故障保持 `AUTO_CLEANING/PAUSE`，自动回边超时或次数耗尽后明确锁存并切换 `HOLD`。WTRTK 自动重启增加 launch 开关，姿态超过阈值且 5 秒窗口持续变化并连续 30 秒不收敛时，通过串口驱动独占的服务执行 `prepare-4ga`、`AT+CFG` 和 `AT+RESET`，避免并发打开 `/dev/WTRTK`。

- **工作区清理**：移除 OpenMV 串口相机源码、独立启动入口及专用测试。RTK 与离线视觉的 5 项关键契约检查通过。
- **RTK 图纸预览**：移除过时路线和派生点位文件。本地核对内嵌 SVG 和 20 条采点，HTTP 返回 200，JavaScript 语法检查通过。
- **步科滚刷**：统一独立节点与启动文件的方向默认值，ID 4 默认为 `-1`。
- **进出仓与充电**：出仓接入磁带跟踪。
- **现场配置**：更新测试路线、机器人 ID 和 README 中的预览、滚刷使用说明。

## 2026-11-16 至 2026-11-18

- **导航样本与到点确认**：切点、暂停恢复、重建航段时同步清理旧起点和航向。新增定位安全与航段恢复回归测试，实车验证见[定位安全说明](docs/navigation_position_safety.md)。
- **围栏与清扫收尾**：增加默认关闭的围栏开关，为零面积区域生成通行走廊。
- **步科与 AIMotor**：步科接入速度模式、实时反馈、故障译码、方向回读和断通信节点保护。协议及离线验证见[步科滚刷驱动说明](docs/kinco_brush_driver.md)。
- **状态与工具**：MQTT 状态的浮点字段统一保留两位小数，经纬度字段保留原始精度。

## 2026-11-07 至 2026-11-13

- **磁导航和进出仓调试**：改进磁道中心与边缘状态消抖、窄线恢复、倒退重试和进仓末端确认。
- **RTK 航线与围栏**：增加定向质量消抖、清扫进度持久化和续扫。
- **RTK 点位查看器**：叠加 SVG、图片或 PDF，加入控制点拟合、残差检查、视图保存、拾取坐标反算和源坐标系转换。
- **电机、充电和设备**：新增可切换的步科滚刷驱动。

## 2026-11-02 至 2026-11-06

- **磁导航进仓**：试验定时双向搜索、前进差速恢复、IMU 航向恢复和横向扫线。
- **进仓和自动清扫**：调整进仓初始化与倒计时，增加清扫完成后是否进仓的配置，并修正进仓路径解析。
- **电池和 MQTT**：低电量时暂停自动清扫，避免重复发送充电请求，并在 MQTT 状态中上报电机电流。
- **RTK 采点**：`WAIT_RTK` 追加经纬度、序号、定位和定向状态、有效性及采集时间。

## 2026-10-26 至 2026-11-01

- **RTK 导航**：融合电机和导航配置更新，停用视觉纠偏，限制 RTK 转向修正幅度。调整初始航向、强制方位角模式、直线段固定航向、RTK 安装角和边界保护，补充航向诊断与现场路线。
- **过流与堵转保护**：增加总电流和滚刷单电机保护，解析 AIMotor 实时电流、采样年龄及故障码，支持故障锁存和恢复。
- **W200B 磁导航**：增加 Modbus CRC、磁道误差、串口和 udev 适配。该周进出仓仍在现场调试。
- **电池、充电和测试**：调整电池协议、轮询、9600 波特率、充电地址与端口映射。

## Stanley 历史修复与旧周报归档

- **Stanley 跟踪与航向**：修复转向符号、航点切换后方向缓存、速度换算、校准超时与反复校准。
- **暂停与恢复**：区分 RTK 超时与非固定解，支持人工停车后从原航点续扫。
- **历史细节**：旧记录包含参数快照、现场现象及单项复核方法。

| 原始记录 | Git 回看方式 |
| --- | --- |
| Stanley 详细修复记录 | `git show 536a93c:STANLEY_FIX_SUMMARY.md` |
| 2026-10-26 至 2026-11-01 周报与详细总结 | `git show 9ddefdc:weekly_changes_2026-10-26_to_2026-11-01.md` 和 `git show 9ddefdc:weekly_changes_2026-10-26_to_2026-11-01_summary.md` |
| 2026-11-02 至 2026-11-06 周报 | `git show 9ddefdc:weekly_changes_2026-11-02_to_2026-11-06_summary.md` |
- **解耦校准后 bearing-only 起步保护与分层横向回线**：新增 launch 参数 `enable_post_calib_bearing_hold`，默认关闭，仅控制航点校准后的短时 bearing-only 起步保护；分层横向回线在该保护关闭时仍独立按小/中/大滑移状态机运行，避免通过关闭起步保护意外屏蔽回线。补充 launch 参数和独立回线入口回归测试；待构建、部署及现场观察后决定是否开启。
