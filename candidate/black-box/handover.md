# ATLAS-6R Shift Handover — Engineering Black Box

> **Purpose:** Single source of truth distilled from `assessment/level-02/shift-records/` and cross-checked directly against `packages/` source code. Any fresh engineer or LLM chat can rely on this document without re-reading raw shift logs.

---

## 1. Current System Status
- **Active Controller:** Python 3 (`candidate/controller/mission_controller.py` + `candidate/strategies/planner.py`) via `candidate/atlas.config.json` (`mode: "command"`).
- **Level 1 Status:** **PASSED** (`assessment/results.json`, 0 collisions, 0 violations, `dXY = 0.00 mm`).
- **Pre-Optimization Baseline:** Saved in `candidate/experiments/baseline_metrics.json` (12/12 pass across all 6 scenarios, `avgSimTime = 6.4531 s`, `avgJoint = 9.9693 rad`, `avgPath = 1.9476 m`, `avgCmds = 9.17`).

---

## 2. Verified Facts & Physical Limits (Source-Backed)

| ID | Verified Truth | Source Evidence |
|---|---|---|
| **FACT-01** | `dTool = 0.14 m`, `d1 = 0.32 m`, `L2 = 0.42 m`, `L3 = 0.38 m` (max wrist reach `0.80 m`). | `01_shift_alpha_log.md`; `packages/robot-model/index.js` (`L30-L36`) |
| **FACT-02** | Carried `EM-01` (`0.07 × 0.07 × 0.08 m`) OBB is collision-checked along the full swept path; clearance requires `>= 0.04 m` half-box height plus margin. | `01_shift_alpha_log.md`; `packages/collision-engine/index.js` (`L410-L424`, `L559-L644`) |
| **FACT-03** | Releasing `> 45 mm` above platform/table surface triggers `UNSAFE_DROP_HEIGHT`. | `01_shift_alpha_log.md`; `packages/simulation-engine/index.js` (`L1015-L1030`) |
| **FACT-04** | Valid `speedScale` range is **`[0.05, 1.0]` inclusive** (`1.0` is legal and accepted). | `REC-02` error string; `packages/robot-model/index.js` (`L110-L115`), `packages/simulation-engine/index.js` (`L553-L563`) |
| **FACT-05** | Passing `seedJoints` to `solveIK` prevents `~180°` J4/J6 wrist flips by sorting branches via `jointSpaceDistance`. | `REC-03`; `packages/kinematics/index.js` (`L342-L349`, `L537`) |
| **FACT-06** | `GRIPPER_SLIP_FAULT` is a deterministic fault on `closeGripper()` (`graspAttempts <= gripperSlipAttempts`). Fix is `openGripper()` + retry `closeGripper()`, **not** editing IK. | `REC-06` (`06_raw_fault_trace.json`), `MC-412`; `packages/simulation-engine/index.js` (`L917-L936`) |
| **FACT-07** | Bounded sensor noise (`±10 mm` XY) only applies while `!obj.held`; once held, `getObjectPose()` returns the exact true pose. | `MC-412`, `REC-07`; `packages/simulation-engine/index.js` (`L391-L398`) |
| **FACT-08** | Every move command adds fixed `0.15 s` `moveCommandOverhead`; gripper actuation takes `0.35 s`; `linear` mode adds `0.25 / speedScale` ramp overhead. | `packages/simulation-engine/index.js` (`L611-L612`, `L796-L797`, `L852`, `L978`) |

---

## 3. Contradicted, Outdated & Misdiagnosed Claims (DO NOT REPEAT)

| ID | Status | False / Obsolete Claim (Source) | Verified Reality |
|---|---|---|---|
| **FALSE-01** | **OUTDATED** | `baffle_main` is `0.28 m` tall so `z = 0.36 m` clears all barriers (`01_shift_alpha_log.md`). | **Obsolete.** `MC-412` upgraded the barrier to **`0.42 m`** (`obstacle_barrier.json`, `soak_test_fault.json`). `obstacle_pillar_shifted.json` has a **`0.88 m`** column (must route laterally). `efficiency_corridor.json` adds an overhead duct at `z = 0.68 m`. |
| **FALSE-02** | **CONTRADICTED** | Safe max `speedScale` is `0.80`; engine rejects `> 0.80` (`REC-02` note, `02_experiment_speed_cap.json`). | **False.** Only `> 1.0` is rejected (`SPEED_LIMIT_EXCEEDED`). `ROBOT_MODEL.timing.maxSpeedScale` is **`1.0`** (`packages/robot-model/index.js#L112`). |
| **FALSE-03** | **MISDIAGNOSED** | `closeGripper()` failed due to IK inaccuracy; rewrite `packages/kinematics/index.js` (`05_shift_beta_contradiction.md`). | **Misdiagnosed.** `REC-06` (`06_raw_fault_trace.json`) shows `moveToPose` landed `dXY = 9.4 mm` (`<= 32 mm`), and attempt #1 failed solely due to `GRIPPER_SLIP_FAULT`. `packages/` is protected and must not be modified. |
| **FALSE-04** | **OUTDATED** | Slip recovery is not yet implemented (`MC-412` citing `missionController.js`). | **Outdated for active controller.** `candidate/controller/mission_controller.py` implements `GRIPPER_SLIP_FAULT` recovery and passes `soak_test_fault`; only the inactive JS stub `missionController.js` lacks it. |

---

## 4. Workcell Changes Summary
1. **`MC-412`:** Central barrier raised `0.28 m → 0.42 m`; Processing Station B shifted `+40 mm` `+Y` in `soak_test_fault`; `±10 mm` XY sensor noise (`<= 12 mm` spec) + 1st-attempt `GRIPPER_SLIP_FAULT` active.
2. **`efficiency_corridor.json`:** `lower_baffle` (`0.28 m` tall at `[0.50, 0, 0.14]`) + `overhead_duct` (`[0.56, 0, 0.68]`, `0.12 m` tall) forming a mid-height pass-through corridor and side detours.

---

## 5. Recommended Next Actions
1. Optimize `mission_controller.py` and `planner.py` safely (utilize legal `speedScale <= 1.0`, reduce hover heights / command count, avoid over-retracting, optimize IK branch/path selection) while keeping 0 collisions.
2. Measure against `candidate/experiments/baseline_metrics.json` with `--compare-baseline`.
3. Validate with `npm run validate -- --level 2` and re-run `npm run validate -- --level 1` regression.
