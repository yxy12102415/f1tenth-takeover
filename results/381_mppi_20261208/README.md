# 381 2.0 moving-opponent MPPI field trial

In a supervised trial on a 7.13 m straight route, F1 passed the moving lead vehicle on the right. It began returning to the reference line but stopped before reaching it or the goal. At rest, F1 was 44.1 cm short of the goal along the route and 10.4 cm to the right of the line. The straight-line distance to the goal was **45.3 cm**. The operator did not report whether contact occurred.

[![Route-relative trajectories, progress over time and stopping position](trajectory.png)](trajectory.pdf)

*Figure 1. Panel (a) expands the lateral axis to show the pass. Negative offsets indicate the right side of the route. The green diamond marks selection of the return plan. Panel (b) shows route progress from the start of the motion window. Panel (c) uses equal scales to show the distance from the final position to the goal.*

The blue curve shows particle-filter position estimates. It becomes dashed after the stop request. Orange circles show the lead vehicle only when LiDAR observations were available. The exported data contain no sampled return path, so the figure marks the planning decision without drawing a predicted trajectory.

[Vector PDF](trajectory.pdf) · [Trajectory CSV](trajectory.csv) · [Plotting script](plot_trajectory.py)

To regenerate both figures from the repository root with NumPy, Matplotlib and Pillow installed, run

```bash
python3 results/381_mppi_20261208/plot_trajectory.py
```

## Trial events

| Event | Field result |
|---|---:|
| Return plan selected | 5.95 s after opening the motion window |
| Estimated F1 rear clearance at return selection | 5.9 cm ahead of the lead's front |
| Return plan length | 1.40 m |
| Stop requested | 7.19 s after opening the motion window |
| Distance from endpoint after standstill | 45.3 cm |
| Rightward offset after standstill | 10.4 cm |

The last held return plan was about 23 cm from the estimated F1 pose at the check. The planner rejected the held path and found no steerable replacement in the remaining segment. The first rejection was `generic_no_feasible_path`. The final wheel-speed estimate was zero.

## Evidence

- [Results and source-log hashes](summary.json) record the field outcome, software scenarios and deployed fingerprint.
- [Trajectory coordinates](trajectory.csv) give the F1 particle-filter estimate and lead positions for frames with LiDAR association. Negative lateral offsets are to the right of the reference line.
- [Offline planner and controller source snapshot](../../real_vehicle/candidate_cpp_gpu_20260909/ground_381_2_0_clean_straight_mppi_20261208/) includes the separately recorded lead-occupancy rejection that preceded this trial.

All three software placements completed a pass, returned to the centerline and stopped. The simulated endpoint errors were 1.2–2.0 cm. The L1-release and scan-timeout cases passed their stopping checks.
