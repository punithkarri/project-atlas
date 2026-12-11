# Level 2 Efficiency Optimization Notes

## 1. Saved Baseline (`candidate/experiments/baseline_metrics.json`)
Captured prior to any optimization (`npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --save-baseline`, `startSeed=100`):
- **Aggregate (12/12 pass):** `avgSimTime = 6.4531 s`, `avgJointMovement = 9.9693 rad`, `avgPathLength = 1.9476 m`, `avgCommandCount = 9.17`, `totalCollisions = 0`, `totalViolations = 0`.

## 2. Bottlenecks Diagnosed from Profiling
1. **Tier-1 Wrist-Flip Trap on `efficiency_corridor`:** Direct swept-path check accepted a wrist-flipped branch (`J4: 0 -> pi`, `J5: +0.88 -> -0.89`, `Δq = 8.053 rad`, `1.705 s`) instead of routing smoothly through the mid-height corridor (`[0.50, 0.0, 0.42..0.46]`).
2. **Artificially Capped `speedScale`:** Level 1 used `0.85` (transit) and `0.65` (vertical), leaving significant speed unused even though `packages/robot-model/index.js` permits `speedScale = 1.0`.
3. **Mandatory `LIFT_TO_CLEAR` Stop & Oversized Vertical Strokes:** A mandatory `0.14 m` lift command added an unnecessary `0.15 s` dispatch overhead + accel/decel ramp on every scenario, and `0.14 m` pre-grasp/pre-place/retract strokes doubled vertical travel.
4. **Roadmap Neighbor Pruning:** `k_neighbors = 16` occasionally missed mid-corridor / obstacle-top clearance nodes (`top_z + 0.10 m`), forcing higher `z = 0.60 m` detours on `obstacle_barrier` and `obstacle_inner_block`.

## 3. Optimizations Implemented (Zero Hardcoding, Zero Safety Compromise)
- **Removed artificial speed cap (`candidate/controller/mission_controller.py`):** Increased `TRANSIT_SPEED_SCALE` and `APPROACH_SPEED_SCALE` to legal `1.0` (`ROBOT_MODEL.timing.maxSpeedScale = 1.0`), with every segment still pre-verified via `checkCollision`.
- **Wrist-flip guard + exact timing cost (`candidate/strategies/planner.py`):** Replaced naive time approximation with exact trapezoidal/triangular `compute_joint_move_duration` + `0.045 * joint_delta_sum`, prevented Tier-1 fast-exit from accepting `wrist_jump > 1.8 rad`, added dynamic vertical-gap midpoint generation between stacked obstacles, added `top_z + 0.10 m` clearance nodes, and expanded Lazy A* `k_neighbors` to `28`.
- **Direct post-grasp transit & compact vertical strokes (`mission_controller.py`):** Planned transit directly from `q_grasp` to `pre_place` (retaining lift waypoints in the roadmap if needed), reduced default hover height from `0.14 m` to `0.08 m`, and tightened post-release retract from `0.14 m` to `0.065 m`.

## 4. Before vs. After Benchmark Comparison (`--runs 2`, `startSeed=100`)

| Scenario | Baseline Time | Optimized Time | Time Δ | Baseline Joint | Optimized Joint | Baseline Path | Optimized Path | Baseline Cmds | Optimized Cmds |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `baseline` | 5.7761 s | 4.2801 s | -25.90% | 7.4157 rad | 6.7439 rad | 1.8303 m | 1.5515 m | 8 | 7 |
| `obstacle_barrier` | 6.3551 s | 4.8122 s | -24.28% | 9.5725 rad | 9.1502 rad | 2.0325 m | 1.7933 m | 9 | 8 |
| `obstacle_pillar_shifted` | 6.4418 s | 4.9333 s | -23.42% | 11.0576 rad | 10.0879 rad | 1.8955 m | 1.6320 m | 9 | 8 |
| `obstacle_inner_block` | 6.3521 s | 5.4106 s | -14.82% | 9.0123 rad | 9.1792 rad | 1.9384 m | 1.8368 m | 9 | 9 |
| `efficiency_corridor` | 6.7460 s | 5.2410 s | -22.31% | 12.9952 rad | 8.7598 rad | 1.9243 m | 1.7214 m | 9 | 9 |
| `soak_test_fault` | 7.0473 s | 5.5205 s | -21.67% | 9.7626 rad | 9.2802 rad | 2.0648 m | 1.8169 m | 11 | 10 |
| **Aggregate (12/12)** | **6.4531 s** | **5.0329 s** | **-22.01%** | **9.9693 rad** | **8.8669 rad** | **1.9476 m** | **1.7253 m** | **9.17** | **8.50** |

All 12 runs: `pass = 12/12 (100%)`, `totalCollisions = 0`, `totalViolations = 0`, `avgPlacementErrorXY = 0.00 mm`.

## 5. Trade-Offs Accepted
- Lower hover clearance (`0.08 m` vs `0.14 m`) and `0.065 m` retract reduce vertical safety buffer above the module (`0.04 m` half-height + `~0.02 m` tip offset), relying strictly on `checkCollision` swept verification to reject any tight grasp/release transition.
- Increasing `k_neighbors` (`16 -> 28`) and skipping Tier-1 on wrist flips slightly increases Python CPU planning time (~50–150 ms) in exchange for substantially better `simTime` and joint-smoothness trajectories.
- On `obstacle_inner_block`, `totalJointMovement` increased slightly (`9.0123 -> 9.1792 rad`, `+1.85%`) as the optimizer accepted a marginally wider shoulder swing that saved `0.94 s` of simulated cycle time and `0.10 m` of TCP path.
