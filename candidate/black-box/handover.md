# ATLAS-6R Cell 04 — Persistent Engineering Handover

**Updated:** 2026-12-11
**Scope:** Levels 1–2 pick-and-place controller, obstacles, fault recovery, and throughput.
**Current implementation:** `candidate/controller/mission_controller.py`, run through `candidate/atlas.config.json` in Python command mode.

## Immediate operational summary

The controller dynamically reads the object, destination, workspace, and obstacles. It makes top-down targets, retains multiple seeded IK branches per waypoint, swept-checks every joint segment (including the payload once grasped), and executes the first verified route. It checks gripper state after every close; a `GRIPPER_SLIP_FAULT` triggers `openGripper()`, a fresh object reading, realignment, and a bounded retry.

Level 1 passed its local validator on 2026-12-11. Before the Level 2 speed optimization, the clean six-scenario baseline was 12/12 passes over two seeds per scenario; aggregate averages were **8.3039 s**, **13.9401 rad**, **3.4867 m**, and **8.33 commands**. The current controller uses legal `MOVE_SPEED = 1.0`; its measured after-state is 12/12 passes and **6.7887 s** aggregate average time (**18.25% faster**) with no added collisions or violations. See `candidate/experiments/baseline_metrics.json` and `candidate/experiments/OPTIMIZATION_NOTES.md`.

## Verified facts and physical limits

| Verified fact | Operational consequence | Evidence / citation |
|---|---|---|
| TCP tool offset is `dTool = 0.14 m`; EM-01 is 0.08 m tall. The carried object is part of collision checking. | Plan and swept-check the complete arm-plus-payload motion; do not judge clearance from TCP alone. | Shift Alpha; `packages/robot-model/index.js`; `packages/collision-engine/index.js` |
| Grasp needs a downward TCP within 32 mm XY and 28 mm Z. | Use `createTopDownPose`, read the live object pose, then inspect the gripper after closing. | `packages/robot-model/index.js`; MC-412 |
| Releasing more than 45 mm above its support is unsafe. | Descend to `destination.position` (module centre/resting height) before `openGripper()`. | Shift Alpha; `packages/simulation-engine/index.js` |
| The real speed envelope is **0.05 through 1.0 inclusive**. | `MOVE_SPEED = 1.0` is legal; values above 1.0 must never be used. | REC-02 records the 1.2 rejection; `packages/robot-model/index.js`; `packages/simulation-engine/index.js` |
| The central barrier was upgraded to 0.42 m; unheld object readings can have bounded XY error and first grip can slip. | Derive routes from live geometry and never add a guessed XY bias; verify and retry grip cleanly. | MC-412; REC-06; `packages/simulation-engine/index.js` |
| Seeding IK from the preceding joint configuration prevents avoidable wrist/shoulder branch flips. | Always call `solveIK(..., {seedJoints: previous})`, retain alternatives, and collision-check the selected segment. | REC-03; `packages/kinematics/index.js`; `packages/robot-tools/index.js` |

## Outdated, false, or contradicted claims — do not repeat

| Claim | Status and correction | Evidence / citation |
|---|---|---|
| “The baffle top is 0.28 m, so TCP z=0.36 m always clears any central barrier.” | **Obsolete and unsafe.** The partition was replaced by a 0.42 m barrier; payload thickness and safety clearance also matter. | Shift Alpha is superseded by MC-412; collision behaviour in `packages/collision-engine/index.js` |
| “The maximum safe speedScale is 0.80.” | **False.** REC-02 only proved 1.2 invalid. The source allows any value up to and including 1.0. | REC-02; `packages/robot-model/index.js` |
| “The Station A close failure is an IK error; rewrite the IK solver.” | **False diagnosis.** The raw trace shows an accurate, in-range TCP followed by `GRIPPER_SLIP_FAULT`; opening and retrying succeeds. Do not edit protected `packages/kinematics/index.js`. | Shift Beta contradicted by REC-06; `packages/simulation-engine/index.js` |
| “The candidate controller does not recover from a slip.” | **Outdated.** The active Python controller explicitly verifies holding state and retries after a clean open/re-read cycle. | REC-07 (open item); `candidate/controller/mission_controller.py` |

## Workcell and code map

- Maintenance change **MC-412**: 0.42 m central barrier, Station B shifted +40 mm Y in the fault scenario, bounded unheld-object sensing, intermittent first-attempt pneumatic slip.
- The released `efficiency_corridor` adds a lower baffle plus an overhead duct. The duct can block the *source-entry arm sweep* even though the source platform itself is clear; the controller therefore generates obstacle-derived source staging positions.
- Edit only `candidate/controller/mission_controller.py`, `candidate/strategies/` if helpers are needed, `candidate/experiments/`, and `candidate/black-box/`. Never modify `packages/`, public scenarios, or collision rules.

## Next engineer checklist

1. Run `npm run validate -- --level 2` after any controller change; all six scenarios must stay collision- and violation-free.
2. Compare controller changes to `candidate/experiments/baseline_metrics.json` with the six-scenario benchmark command before declaring an improvement.
3. Investigate an unseen layout by inspecting `getExecutionLogs()` and testing candidate routes with `solveIK` plus `checkCollision` **before** commanding motion.
4. Preserve source approach staging, seeded IK, gripper verification, and final low release; they are safety mechanisms, not optional performance overhead.
