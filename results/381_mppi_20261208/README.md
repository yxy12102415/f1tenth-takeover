# 381 2.0 moving-opponent MPPI field trial

In a supervised 7.13 m straight-route trial, F1 completed a right-side pass and began rejoining the reference line. It stopped 45.3 cm short of the endpoint. The final lateral offset was 10.4 cm to the right. The result records a completed pass and an incomplete return and endpoint. Contact was unreported for this run.

![Planned and measured trajectories, including the final stop](trajectory.png)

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
