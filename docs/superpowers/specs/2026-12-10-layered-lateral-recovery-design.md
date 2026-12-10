# 分层横向回线设计

**状态：已确认并实施**

## 目标

根据 `rtklog` 中 12 月 5 日至 10 日的运行结果，重构航向校准后的横向滑移处理：

- 小滑移直接交给 Stanley，避免进入回线状态机后反复停车；
- 中等滑移使用可验证、可限时、可连续运动的横向回线；
- 大滑移保留现有分段转向和安全校准，再进入横向回线；
- 去掉“回线触发阈值、放行阈值、规划 pending”相互冲突造成的启停循环；
- 保留现有分段转向后的沿航向小幅位置回正功能。

## 日志依据

现有日志呈现两种不同问题：

1. `0.15~0.35m` 的小滑移在部分场景下由 Stanley 接管后可在约 5 秒内收敛，不需要单独回线。
2. `0.4~0.9m` 的滑移若直接交给 Stanley，可能产生大差速、航向异常或围栏风险，需要先受控回线。
3. 旧流程曾同时使用 `trigger=0.30m`、`release=0.50m`、`exit=0.12m`，导致误差已改善但仍未达到另一套放行门限时重试或 HOLD。
4. 异步围栏规划按位置分桶，pending 期间停车，导致回线在有限预算内没有连续横向运动。
5. `/motor/drive_twist` 过期时仍继续执行回线，无法证明底盘实际在运动。

## 非目标

- 不改变 Stanley 控制器本身的横向误差定义和差速符号。
- 不改变电子围栏的安全判定标准，不因回线方便而允许未标定路径。
- 不取消现有边界 IO、RTK Fixed、定位可信度和停稳确认要求。
- 不把所有校准位置偏移都交给横向回线处理。
- 不在本设计阶段修改代码、配置或现场路线文件。

## 分层策略

横向误差使用绝对值 `e = abs(lateral_error)`。默认分层参数如下，最终实现为 ROS 参数或常量，区域配置可提高门槛但不得降低安全要求：

| 层级 | 默认范围 | 处理方式 | 目的 |
|---|---:|---|---|
| 小滑移 | `e <= 0.35m` | 结束 bearing-only 起步保护，直接交给 Stanley | 让正常控制器吸收小误差，避免回线启停 |
| 中滑移 | `0.35m < e <= 0.60m` | 进入受控横向回线 | 在不做大差速的前提下恢复清扫线 |
| 大滑移 | `e > 0.60m` | 保留分段转向校准，再进入受控横向回线 | 先控制航向和位置变化，再处理横向误差 |

这些阈值描述“选择处理层级”，不再分别定义互相冲突的 trigger/release 门槛。回线是否成功由运动证据、误差趋势和安全边界共同决定。

## 分段转向后的位移处理

现有分段转向校准中的位置回正必须保留：

- 每段转向结束后，仍计算相对校准起点的沿航向位移和总位移；
- 沿航向位移超过现有 `CALIB_POSITION_CORRECTION_TRIGGER_M` 时，继续使用 `POSITION_CORRECTION` 平移回正；
- 平移回正使用现有方向、速度、超时和恶化次数保护；
- 小幅位置偏移若在现有容差内，不重复进行位置回正；
- 该位置回正只负责校准过程中产生的沿航向位移，不直接替代校准后的横向回线；
- 校准结束后重新计算当前航段横向误差，再按三档策略选择 Stanley、中滑移回线或大滑移恢复。

这样可以避免把“转向造成的少量沿线偏移”和“车辆已经偏离清扫线”混为同一种恢复动作。

## 状态定义

建议新增或重命名的逻辑状态不要求立刻新增 ROS 顶层状态，优先放入现有 `nav_context` 的回线阶段字段：

| 内部阶段 | 含义 | 允许输出 |
|---|---|---|
| `POST_CALIB_EVALUATE` | 校准完成，读取可信横向误差并选择层级 | 零速或 bearing-only 收尾 |
| `POST_CALIB_STANLEY_HANDOFF` | 小滑移直接交给 Stanley | 普通 Stanley，受现有航向/围栏保护 |
| `POST_CALIB_RECOVERY_PREP` | 中大滑移准备回线，确认 RTK、IO、围栏和反馈 | 零速，等待停稳/规划 |
| `POST_CALIB_RECOVERY_RUNNING` | 已有安全方位和新鲜反馈，执行连续低速回线 | 受限补偿方位，滚刷关闭 |
| `POST_CALIB_RECOVERY_HANDOFF` | 回线达到可交接条件 | 零速确认一次，然后 Stanley |
| `POST_CALIB_RECOVERY_PAUSE` | 反馈、定位、IO、围栏或规划不满足运动条件 | 零速，允许有限重试 |
| `POST_CALIB_RECOVERY_TERMINAL` | 有限重试耗尽或安全条件不可恢复 | HOLD/人工确认 |

实现复用既有 `post_calib_bearing_hold_active` 与 `post_calib_recovery_phase`，
横向决策由 `_classify_post_calib_lateral_recovery()` 给出 `STANLEY`、
`RECOVERY`、`LARGE_RECOVERY` 或 `PAUSE`。区域配置的触发值只可提高回线门槛，
不能把 `0.35m` 以下的小滑移重新导入回线。大滑移仍由既有校准状态机完成分段转向；
`POSITION_CORRECTION` 的位置、速度、超时和重试判据保持不变。

大滑移的实施顺序为：先立即停车，再对当前航点执行一次既有分段航向校准
（沿用 `WAYPOINT_FINAL` 来源及其 `POSITION_CORRECTION`），之后返回移动态重新采样；
只有重新评估后横向误差进入中滑移档，才创建回线任务。此校准按航点限一次，
不把“先后退”硬编码为默认动作；任何后退/锚点接入仍须单独通过围栏和 IO 验证。
横向误差缺失、NaN 或无穷值在近点收尾和回线入口之前直接停车进入 `PAUSE`。

## 状态转换表

| 当前阶段 | 条件 | 下一阶段 | 动作与约束 |
|---|---|---|---|
| `WAYPOINT_CALIB` | 分段转向尚未完成 | `WAYPOINT_CALIB` | 继续现有分段转向 |
| `WAYPOINT_CALIB` | 转向结束且沿航向位移超过回正阈值 | `POSITION_CORRECTION` | 保留现有小幅位置回正；回正前后都停车确认 |
| `POSITION_CORRECTION` | 位移回正达到容差 | `POST_CALIB_EVALUATE` | 停车，重新采样并计算横向误差 |
| `POSITION_CORRECTION` | 超时、连续恶化或定位不可信 | `PAUSE` | 停车，不把未确认的位置状态带入下一层 |
| `WAYPOINT_CALIB` | 转向完成，`e <= 0.35m` | `POST_CALIB_STANLEY_HANDOFF` | 清除回线候选；不启动回线；允许 Stanley 接管 |
| `WAYPOINT_CALIB` | 转向完成，`0.35m < e <= 0.60m` | `POST_CALIB_RECOVERY_PREP` | 保持滚刷关闭，确认 RTK/IO/反馈/围栏 |
| `WAYPOINT_CALIB` | 转向完成，`e > 0.60m` | `POST_CALIB_RECOVERY_PREP` | 先完成大滑移分段转向，再进入同一回线准备阶段 |
| `POST_CALIB_EVALUATE` | `e <= 0.35m` | `POST_CALIB_STANLEY_HANDOFF` | 直接交给 Stanley，不等待回线规划 |
| `POST_CALIB_EVALUATE` | `e > 0.35m` 且安全条件满足 | `POST_CALIB_RECOVERY_PREP` | 创建一次回线任务，锁存航点和当前航段 |
| `POST_CALIB_RECOVERY_PREP` | 无新鲜 RTK、IO 或底盘反馈 | `POST_CALIB_RECOVERY_PAUSE` | 零速；不开始运动计时 |
| `POST_CALIB_RECOVERY_PREP` | 围栏规划 pending 且无安全缓存 | `POST_CALIB_RECOVERY_PAUSE` | 只允许短等待窗口，超过窗口暂停；不重复取消并重建同一任务 |
| `POST_CALIB_RECOVERY_PREP` | 获得安全路径或最近有效缓存仍在有效期内 | `POST_CALIB_RECOVERY_RUNNING` | 锁存安全方位；开始运动计时 |
| `POST_CALIB_RECOVERY_RUNNING` | 反馈过期、IO 过期、RTK 不可信或安全路径失效 | `POST_CALIB_RECOVERY_PAUSE` | 立即零速；不继续消耗运动预算 |
| `POST_CALIB_RECOVERY_RUNNING` | 实际运动不足且持续超过停滞窗口 | `POST_CALIB_RECOVERY_PAUSE` | 判定底盘未按指令运动，禁止继续原地耗时 |
| `POST_CALIB_RECOVERY_RUNNING` | 横向误差连续下降且达到最小改善量 | `POST_CALIB_RECOVERY_HANDOFF` | 不要求再满足独立的 `release=0.50m` 门槛 |
| `POST_CALIB_RECOVERY_RUNNING` | `e <= 0.12m` 且连续 3 个新可信样本确认 | `POST_CALIB_RECOVERY_HANDOFF` | 精确收敛交接 |
| `POST_CALIB_RECOVERY_RUNNING` | 达到最大运动距离但误差有明确改善且处于 Stanley 可接管范围 | `POST_CALIB_RECOVERY_HANDOFF` | 记录最终误差，交给 Stanley |
| `POST_CALIB_RECOVERY_RUNNING` | 误差恶化超过安全限值 | `POST_CALIB_RECOVERY_PAUSE` | 停车，有限重试；不继续扩大补偿角 |
| `POST_CALIB_RECOVERY_RUNNING` | 达到运动超时且没有改善或不可交接 | `POST_CALIB_RECOVERY_PAUSE` | 停车并准备一次重试 |
| `POST_CALIB_RECOVERY_HANDOFF` | 停车确认成功 | `POST_CALIB_STANLEY_HANDOFF` | 清除回线活动状态，恢复 Stanley |
| `POST_CALIB_RECOVERY_PAUSE` | 几何或反馈条件恢复，且重试次数未耗尽 | `POST_CALIB_RECOVERY_PREP` | 只重建一次任务，重新采样横向误差 |
| `POST_CALIB_RECOVERY_PAUSE` | 条件未恢复或重试次数耗尽 | `POST_CALIB_RECOVERY_TERMINAL` | HOLD，等待人工确认 |
| `POST_CALIB_RECOVERY_TERMINAL` | 人工确认并重新 AUTO | `POST_CALIB_EVALUATE` | 清除旧回线缓存、重试计数和旧误差 |

## 去除的冲突

1. 不再使用“`trigger=0.30m` 启动，但必须 `release=0.50m` 才能交接”的双门槛组合。
2. 不再因为规划 key 跨分桶就取消当前有效运动；安全缓存有明确有效期，且缓存失效后才停车。
3. 不再把反馈过期视为“暂时无法判断但仍可继续”；过期即停止运动并进入准备/暂停。
4. 不再让回线成功后在同一控制周期继续走旧的 bearing-only 或 Stanley 分支；交接是一次明确状态转换。
5. 不再让小滑移同时满足“正常 Stanley”和“启动回线”两个入口；`0.35m` 以下只有 Stanley 入口。

## 可验证的回线条件

回线只有在以下条件同时满足时才允许输出非零速度：

- 当前控制模式为 `AUTO_CLEANING`；
- 当前航点和航段方向未变化；
- RTK 定位为可信新样本，姿态满足导航要求；
- 四路 IO 新鲜且动作方向未被阻断；
- `/motor/drive_twist` 反馈新鲜；
- 当前前视路径通过围栏完整覆盖检查；
- 回线方位已锁存，不因每帧误差小幅变化而反复重规划；
- 滚刷处于关闭状态。

## 回线交接条件

交接不再依赖单一固定放行距离，采用以下顺序：

1. 精确收敛：横向误差不超过 `0.12m`，连续 3 个新可信定位样本确认。
2. 有限改善交接：在最大回线预算内，横向误差相对进入值持续改善达到最小改善量，且最终误差不超过 Stanley 可接管上限。
3. 任何交接都必须先停车确认一次，然后清除回线状态，再由 Stanley 接管。

如果误差没有改善、持续恶化、反馈过期、路径不安全或车辆没有实际运动，不允许交接。

## 测试设计

新增或扩展 `src/rtk_nav/test/test_post_calib_lateral_recovery.py`，测试至少覆盖：

- `0.20m` 和 `0.35m` 边界直接进入 Stanley，不创建回线任务；
- `0.35m` 以上进入回线准备，`0.60m` 边界仍不进入大滑移分支；
- `0.60m` 以上先走分段转向流程；
- 分段转向后沿航向偏移超过现有阈值，仍执行原有小幅位置回正；
- 位置回正完成后重新评估横向误差，而不是沿用旧值；
- 有效安全规划结果跨位置分桶时继续运动，不反复停车；
- 无安全缓存的 pending 超过短窗口后暂停；
- 反馈过期立即禁止回线速度输出；
- 连续 3 个新可信样本达到精确收敛条件后只交接一次；
- 有改善但未达到精确收敛时，满足有限改善条件后交给 Stanley；
- 无改善或误差恶化时暂停并仅允许一次重试；
- 交接后同一周期不再次触发回线；
- 人工确认后清除旧回线状态和重试计数。

保留现有 `test_waypoint_tracking_recovery.py` 中关于分段转向、位置回正和方向符号的测试；其中现有测试桩不完整的问题应单独修复，不与本次流程重构混在一起。

## 流程图

```mermaid
flowchart TD
    A[分段航向校准] --> B{段间沿航向位移超过0.12m?}
    B -->|是| C[现有 POSITION_CORRECTION]
    B -->|否| D[校准完成后重新采样]
    C --> C1{回正成功?}
    C1 -->|否| Z[停车 PAUSE]
    C1 -->|是| D

    D --> E{横向误差 e}
    E -->|e <= 0.35m| F[小滑移：直接 Stanley]
    E -->|0.35m < e <= 0.60m| G[中滑移：回线准备]
    E -->|e > 0.60m| H[停车并执行一次分段校准]
    H --> H1[保留 POSITION_CORRECTION]
    H1 --> D

    G --> I{RTK / IO / 反馈 / 围栏可验证?}
    I -->|否| J[零速等待或有限重试]
    J -->|恢复且未耗尽| G
    J -->|超时或耗尽| Z
    I -->|是| K[锁存安全方位并低速回线]

    K --> L{运动与误差证据}
    L -->|反馈过期/无运动/不安全| N
    L -->|误差连续改善或达到0.12m| M[停车确认一次]
    L -->|无改善/恶化| N[停车并有限重试]
    L -->|未到条件且预算未耗尽| K
    N -->|还有一次重试| G
    N -->|重试耗尽| Z
    M --> F
    X[横向误差无效] --> Z
```

## 实施边界

实现复用现有函数和上下文字段，未重构围栏恢复、电子围栏锁存、底盘协议或途中打滑校准。生产改动由先失败的分层回归测试驱动。
