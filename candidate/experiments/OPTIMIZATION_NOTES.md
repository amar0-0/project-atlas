# Level 2 Efficiency Optimization Notes

## Baseline captured before speed optimization

Command:

```powershell
npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --save-baseline
```

The reliable pre-optimization baseline (`candidate/experiments/baseline_metrics.json`) completed all 12 runs:

| Measure | Baseline |
|---|---:|
| Success rate | 12 / 12 (100%) |
| Average simulated time | 8.3039 s |
| Average joint movement | 13.9401 rad |
| Average TCP path length | 3.4867 m |
| Average command count | 8.33 |
| Collisions / violations | 0 / 0 |

## Hypothesis and change

The paths were already collision checked before execution, while the Level 1 controller used only `speedScale=0.65`. The simulator model permits `speedScale` from 0.05 to **1.0** (`packages/robot-model/index.js`; REC-02 confirms that 1.2—not 1.0—is rejected). Raising only `MOVE_SPEED` to 1.0 should reduce simulated motion duration without changing geometry, IK branch selection, command count, collision checking, gripper recovery, or release height.

## Measured result

Command:

```powershell
npm run benchmark -- --scenario baseline,obstacle_barrier,obstacle_pillar_shifted,obstacle_inner_block,efficiency_corridor,soak_test_fault --runs 2 --compare-baseline
```

| Measure | Before | After | Change |
|---|---:|---:|---:|
| Success rate | 12 / 12 | 12 / 12 | unchanged |
| Average simulated time | 8.3039 s | 6.7887 s | **18.25% faster** |
| Average joint movement | 13.9401 rad | 13.9401 rad | 0% |
| Average TCP path length | 3.4867 m | 3.4865 m | +0.01% reported improvement (rounding) |
| Average command count | 8.33 | 8.33 | 0% |
| Collisions / violations | 0 / 0 | 0 / 0 | unchanged |

The newly released `efficiency_corridor` remained fully safe and improved from 12.1755 s to 9.6355 s. Its overhead duct also required an obstacle-derived source-entry staging route; that reliability correction was completed before saving the clean six-scenario baseline and is not counted as the speed optimization.

## Trade-off

This change uses the highest permitted speed, so it deliberately leaves no additional speed headroom. It does **not** reduce the 3 mm planning margin, change the simulator collision checker, skip any motion verification, or compromise the bounded gripper-slip recovery.
