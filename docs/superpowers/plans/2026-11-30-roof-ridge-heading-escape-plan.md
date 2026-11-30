# 屋脊航向校准脱困实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在自动导航航向校准中加入按目标点侧向选择首转方向、连续失败直行释放、反向转向和目标点回对准流程。

**Architecture:** 复用 `RTKNavControlNode.calibrate_heading_at_waypoint()` 作为唯一自动转向速度生成器，在生成器内部维护本次校准的阶段和方向预算。边界保护继续由外层 `_service_calibration_boundary()` 抢占，校准成功后的目标点偏移继续交给现有航点位置检查。

**Tech Stack:** ROS2 Python、pytest、AST 合约测试、现有 `rtk_nav.py` 导航状态机。

**Spec:** `docs/superpowers/specs/2026-11-30-roof-ridge-heading-escape-design.md`

## Global Constraints

- 仅自动导航校准阶段执行屋脊脱困。
- 速度由 `rtk_nav` 生成器返回给当前底盘控制链路。
- 转向进展使用环形角度差计算。
- 直行脱困后的目标点偏移沿用既有航点位置检查和回对准流程。
- 边界、定位和模式安全保护优先于脱困阶段。

## Review Focus

- 目标点跨越车头方向或 ±180° 时，首选转向方向必须稳定。
- 首选方向连续失败后必须先完成直行释放，再切换相反方向。
- 反向转向成功后不能绕过现有目标点距离确认。
- RTK 失效、边界触发或切出自动模式时不得继续输出脱困速度。
- 同一生成器结束后，脱困计数不能污染下一个航点。

---

### Task 1: Add direction and progress helpers

**Files:**
- Modify: `src/rtk_nav/rtk_nav/rtk_nav.py`
- Test: `src/rtk_nav/test/test_roof_ridge_heading_escape.py`

**Interfaces:**
- Produces `_select_roof_escape_direction(target_waypoint, target_heading) -> str`.
- Produces `_roof_heading_progress(start_heading, current_heading) -> float`.

- [ ] **Step 1: Write failing tests**

  Add tests proving that a target point to the right selects `RIGHT`, a target point to the left selects `LEFT`, and a wraparound heading change of `-179°` to `179°` reports `2°` progress.

- [ ] **Step 2: Run the focused tests**

  Run `pytest src/rtk_nav/test/test_roof_ridge_heading_escape.py -q`.

  Expected result is failure because the helpers do not exist.

- [ ] **Step 3: Implement the helpers**

  Use the existing UTM bearing and `normalize_angle` conventions. Use target-point bearing when its signed error magnitude is at least `5°`, then target-heading error, then deterministic `RIGHT`.

- [ ] **Step 4: Run the focused tests**

  Run `pytest src/rtk_nav/test/test_roof_ridge_heading_escape.py -q`.

  Expected result is pass for the helper tests.

### Task 2: Add the automatic escape state machine

**Files:**
- Modify: `src/rtk_nav/rtk_nav/rtk_nav.py`
- Test: `src/rtk_nav/test/test_roof_ridge_heading_escape.py`

**Interfaces:**
- Extends `calibrate_heading_at_waypoint(target_heading, target_waypoint=None)`.
- Uses constants for `3.0 s` turn observation, `3.0 s` straight escape, `2°` turn progress, `5°` straight progress, `0.3 s` settle, and `5` attempts per direction.

- [ ] **Step 1: Write failing state-machine tests**

  Add deterministic clock tests proving that a stalled preferred direction emits turn, zero settle, straight escape, then retries the same direction. Add a test proving the fifth failed preferred attempt switches to the opposite direction.

- [ ] **Step 2: Run the focused tests**

  Run `pytest src/rtk_nav/test/test_roof_ridge_heading_escape.py -q`.

  Expected result is failure because the calibration generator has no escape phases.

- [ ] **Step 3: Implement the minimal state machine**

  Track phase start time, attempt counts per direction, attempt baseline heading, preferred direction, and one-time direction switch. Preserve normal adaptive turn speed before a stall is observed. After a failed turn, yield zero speed for settle, yield equal positive wheel speed for straight escape, then resume heading calibration. Return `False` after both direction budgets are exhausted.

- [ ] **Step 4: Preserve safety gates**

  Check fresh Fixed RTK, finite heading, automatic control mode, and existing timeout on every phase. Return failure or zero output through the existing caller path when a safety condition is lost.

- [ ] **Step 5: Run the focused tests**

  Run `pytest src/rtk_nav/test/test_roof_ridge_heading_escape.py -q`.

  Expected result is pass for state transitions and failure limits.

### Task 3: Connect target-point re-alignment and regression coverage

**Files:**
- Modify: `src/rtk_nav/rtk_nav/rtk_nav.py`
- Modify: `FIX_SUMMARY.md`
- Test: `src/rtk_nav/test/test_roof_ridge_heading_escape.py`

**Interfaces:**
- Existing `multi_waypoint_nav_generator()` remains responsible for target-point distance validation after calibration.
- Existing `calib_realign_count`, `calib_slip_compensation_active`, and `calib_slip_compensation_failed` remain the position recovery path.

- [ ] **Step 1: Write failing integration-contract tests**

  Add source and generator tests proving that calibration receives the active target waypoint, successful escape still reaches the existing position-drift check, and the escape context is cleared when the generator completes or the waypoint changes.

- [ ] **Step 2: Run the focused and adjacent tests**

  Run `pytest src/rtk_nav/test/test_roof_ridge_heading_escape.py src/rtk_nav/test/test_calib_slip_compensation.py -q`.

  Expected result is failure for the new target-waypoint and cleanup assertions.

- [ ] **Step 3: Wire the active target waypoint**

  Pass the current target waypoint into calibration where available, while keeping the optional argument compatible with existing tests and callers. Keep all automatic escape state local to one generator invocation.

- [ ] **Step 4: Update the change summary**

  Add a dated entry to `FIX_SUMMARY.md` describing automatic roof-ridge escape, direction selection, straight release, opposite-direction retry, target-point re-alignment, and validation commands.

- [ ] **Step 5: Run focused tests**

  Run `pytest src/rtk_nav/test/test_roof_ridge_heading_escape.py src/rtk_nav/test/test_calib_slip_compensation.py -q`.

  Expected result is pass.

### Task 4: Verify the navigation package

**Files:**
- Modify: none

- [ ] **Step 1: Run the complete `rtk_nav` test suite**

  Run `pytest src/rtk_nav/test -q`.

- [ ] **Step 2: Run syntax and style checks**

  Run `python -m py_compile src/rtk_nav/rtk_nav/rtk_nav.py`.

- [ ] **Step 3: Review the diff**

  Run `git diff -- src/rtk_nav/rtk_nav/rtk_nav.py src/rtk_nav/test/test_roof_ridge_heading_escape.py FIX_SUMMARY.md docs/superpowers/specs/2026-11-30-roof-ridge-heading-escape-design.md docs/superpowers/plans/2026-11-30-roof-ridge-heading-escape-plan.md`.

  Confirm that pre-existing user changes remain intact and no manual control path publishes automatic escape speeds.
