# Level 2 Engineering Answers

## 1. Black Box Design

I used a persistent, human-readable Markdown handover at `candidate/black-box/handover.md`. It has an immediate state summary, tables of verified facts and disproven claims with citations, a workcell/code map, and a next-engineer checklist, so a new reader can act without parsing seven raw records.

## 2. Contradictions Caught

Shift Alpha's claim that a 0.28 m baffle made TCP z=0.36 m universally safe is obsolete: MC-412 records the 0.42 m barrier replacement, and payload collision is confirmed in `packages/collision-engine/index.js`. REC-02's “maximum safe speed is 0.80” is false because it tested only 1.2; `packages/robot-model/index.js` permits up to 1.0 inclusive. I also recorded that Shift Beta's IK-blame diagnosis is contradicted by REC-06's explicit `GRIPPER_SLIP_FAULT` trace.

## 3. Optimization Hypothesis & Result

The reliable pre-optimization baseline was 12/12 passes over two runs of all six scenarios, with 8.3039 s average simulated time, 13.9401 rad joint movement, 3.4867 m TCP path, and 8.33 commands. I raised only the collision-checked motion speed from 0.65 to the documented legal maximum of 1.0. The measured after-state remained 12/12, with 6.7887 s average time (18.25% faster), unchanged 13.9401 rad joint movement and 8.33 commands, and zero collisions or violations.

## 4. Trade-Offs & Continuity

The trade-off is that 1.0 uses all speed headroom, but it does not weaken the 3 mm planning clearance, payload collision checks, grip verification, or safe final descent. Reading only the Black Box tells a fresh engineer which controller is active, why seeded IK and source staging matter, the current benchmark result, the physical rules, and which old claims must not be repeated.
