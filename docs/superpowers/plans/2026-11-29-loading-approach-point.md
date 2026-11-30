# 清扫结束进仓前置点 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 RTK 清扫路线结束后追加真实进仓点前方可配置距离的前置航点，并复用现有 `LOADING` 倒车流程。

**Architecture:** `RTKNavControlNode` 保留真实 `loading_waypoint`，新增由该点计算出的 `loading_approach_waypoint`。返仓追加和电子围栏返仓桥接都读取前置点。`run.launch` 声明并传递米制距离参数，默认 0.5 米。

**Tech Stack:** ROS2 Jazzy, Python, pytest, ROS2 launch Python API.

**Spec:** `docs/superpowers/specs/2026-11-29-loading-approach-point-design.md`

## Global Constraints

- `loading_gps` 继续表示真实进仓点，`LOADING` 继续使用真实进仓点做目标校验。
- 前置点沿 `loading_gps.heading` 的正方向向外偏移，距离由 `loading_approach_distance_m` 指定。
- 默认距离为 0.5 米，距离为 0 时保持旧行为。
- 不改变现有 `LOADING` 倒车和充电流程。
- 修改后补充 `FIX_SUMMARY.md`，分别记录离线检查和现场验证状态。

## Review Focus

- 航向为 0、90、180、270 度时前置点的东向和北向偏移符合反方向约定，测试固定几何结果。
- 距离为 0 时追加点与真实进仓点一致，测试兼容旧配置。
- 缺少或无效距离参数时节点仍能启动并使用安全的零距离，测试参数解析。
- 返仓追加和电子围栏桥接使用同一个前置点，测试两个调用路径。
- `LOADING` 仍接收真实进仓点，测试启动参数没有替换底盘目标。

### Task 1: Add approach-point geometry and navigation integration

**Files:**
- Modify: `src/rtk_nav/rtk_nav/rtk_nav.py:171-173, 439-442, 1083-1107, 2345-2363, 3792-3817`
- Test: `src/rtk_nav/test/test_loading_approach_point.py`

**Interfaces:**
- Consumes: `loading_gps` and `loading_approach_distance_m` ROS parameters.
- Produces: `loading_approach_waypoint` as an optional `(lon, lat, heading)` tuple for返仓追加和围栏桥接.

- [ ] **Step 1: Write the failing geometry and integration tests**

  Add tests for heading-positive offset at cardinal headings, zero-distance compatibility, invalid-distance fallback,返仓追加, and bridge endpoint selection.

- [ ] **Step 2: Run the focused tests and verify failure**

  Run `pytest src/rtk_nav/test/test_loading_approach_point.py -q`.

  Expected result is failure because the approach-distance parameter and approach waypoint do not exist.

- [ ] **Step 3: Implement the minimal navigation change**

  Parse `loading_approach_distance_m` with a non-negative fallback of `0.0`. Compute the approach waypoint from the real loading point using the heading-positive meter-to-latitude/longitude conversion. Use the computed approach waypoint for返仓追加 and the `route_end_to_loading` bridge endpoint while retaining `loading_waypoint` for all real docking and `loading_to_route_start` logic.

- [ ] **Step 4: Run the focused tests and verify success**

  Run `pytest src/rtk_nav/test/test_loading_approach_point.py -q`.

  Expected result is PASS.

### Task 2: Expose and propagate the launch parameter

**Files:**
- Modify: `src/rtk_nav/launch/run.launch.py:13-17, 191-218, 323-330`
- Test: `src/rtk_nav/test/test_loading_approach_point.py`

**Interfaces:**
- Consumes: `loading_approach_distance_m` launch argument.
- Produces: the same parameter on the RTK navigation node, while `loading_gps` remains unchanged for `motor_control`.

- [ ] **Step 1: Extend the launch contract test**

  Assert that `run.launch.py` declares `loading_approach_distance_m` with default `0.5`, passes it as a float to the RTK node, and keeps the original `loading_gps` parameter for the motor-control node.

- [ ] **Step 2: Run the launch contract test and verify failure**

  Run `pytest src/rtk_nav/test/test_loading_approach_point.py -q`.

  Expected result is failure because the launch argument is not declared or propagated.

- [ ] **Step 3: Implement the launch wiring**

  Add the argument declaration and include a `ParameterValue(LaunchConfiguration(...), value_type=float)` entry in the RTK navigation node parameters. Do not pass the approach point as a replacement for `loading_gps`.

- [ ] **Step 4: Run the focused and adjacent tests**

  Run `pytest src/rtk_nav/test/test_loading_approach_point.py src/rtk_nav/test/test_geofence_loading_bridges.py src/rtk_nav/test/test_brush_interval_contract.py -q`.

  Expected result is PASS.

### Task 3: Record the change and run repository checks

**Files:**
- Modify: `FIX_SUMMARY.md`

- [ ] **Step 1: Add a dated change entry**

  Record the new parameter, default distance, approach-point direction, and the offline test command. Leave现场验证 explicitly marked as pending because hardware is unavailable in this environment.

- [ ] **Step 2: Run broader RTK navigation checks**

  Run `pytest src/rtk_nav/test -q`.

  Expected result is PASS or only pre-existing failures unrelated to this change, which must be reported with their test names.
