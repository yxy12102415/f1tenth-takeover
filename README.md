# F1TENTH Takeover

Fixed-route navigation, obstacle avoidance, and a moving-opponent overtaking
experiment on a real F1TENTH vehicle. The laptop simulation results are reported
separately.

**MPPI field trial · 381 2.0 · 8 December 2026.** On a 7.13 m straight route,
the F1TENTH car passed a moving vehicle on the right and began to return to the
reference line. It stopped 44.1 cm short of the goal along the route and 10.4 cm
to the right of the line. The straight-line distance to the goal was **45.3 cm**.

[![MPPI field trial showing the right-side pass, route progress and final stopping position](results/381_mppi_20261208/trajectory.png)](results/381_mppi_20261208/trajectory.pdf)

*Figure 1. The blue line shows the estimated vehicle position and becomes dashed
after the stop request. Orange circles mark LiDAR observations of the lead vehicle.
Panel (a) expands the lateral axis. Panel (c) uses equal scales.*

[Vector PDF](results/381_mppi_20261208/trajectory.pdf) · [Trajectory CSV](results/381_mppi_20261208/trajectory.csv) · [Plotting script](results/381_mppi_20261208/plot_trajectory.py) · [Trial details](results/381_mppi_20261208/) · [Controller and offline planner](real_vehicle/candidate_cpp_gpu_20260909/ground_381_2_0_clean_straight_mppi_20261208/)

**Earlier 381 checkpoint (2026-11-17).** C++ dynamic MPC completed the route
around a stationary lead, with no operator-reported contact. [Trial and trajectory](results/381_20261117/).

**Historical completed physical result: Dynamic MPC v8, Fitzpatrick, 2026-09-27.** One complete lap with two static obstacles; the operator reported no contact, minimal oscillation, and a natural stop. This is one successful run, not a repeated-trial reliability claim.

**Laptop update, 2026-11-06:** checked MPC rollback/re-solve and ahead-only
same-side control-feedback recovery are implemented in the simulation adapter.
The current paired screen and limitations are recorded in
[checked execution/recovery](docs/CONTROL_RECOVERY_20261106.md).
This is not full dynamic-overtaking acceptance or physical deployment approval.

**Earlier laptop update, 2026-11-05:** an opt-in speed-proposal/retiming experiment
improves some passing trials but is not a uniformly faster, stable release.
[Speed experiment and preserved failures](docs/SPEED_PROFILE_20261105.md) ·
[Why Frenet + spline + MPC, and alternatives](docs/PLANNING_CONTROL_TRADEOFFS.md) ·
[Earlier recovery evidence](docs/STABILITY_20261104.md).

## Onboard obstacle-avoidance demo

### MPC · Onboard view

[![Onboard MPC obstacle-avoidance demo](media/MPC_Avoidance_preview.gif)](media/MPC_Avoidance.mp4)

[Watch or download the full video](media/MPC_Avoidance.mp4) — 32.4 s, with original audio. The silent looping preview shows a 12-second excerpt; the MP4 preserves the complete recording.

### Frenet Lattice + Dynamic MPC (DMPC) · External view

Frenet Lattice plans a path around the stationary obstacles, and Dynamic MPC tracks it on the F1TENTH car.

[![External view of the F1TENTH car avoiding two obstacles](media/frenet-lattice-dmpc-avoidance.gif)](media/frenet-lattice-dmpc-avoidance.mp4)

[Full run with audio (MP4, 25.3 s)](media/frenet-lattice-dmpc-avoidance.mp4) · The preview combines two 6-second excerpts.

## Simulation overtaking demo

[![Completed overtaking maneuver in simulation](media/Simulation_Overtaking_Success_preview.gif)](media/Simulation_Overtaking_Success.mp4)

[Watch or download the successful passing maneuver](media/Simulation_Overtaking_Success.mp4) - 19.5 s, original speed, no audio. In this continuous excerpt from the final recorded attempt, the blue ego vehicle passes the orange opponent, rejoins the yellow reference route, and remains ahead through the end of the clip. Desktop/terminal footage, the battery notification, and RViz tool panels have been removed. The looping preview shows the first 14 seconds at original speed.

This simulation recording is separate from the physical v8 result below; it does not establish real-vehicle overtaking performance. [Editing details](media/README.md#simulation-overtaking)

## Fitzpatrick v8 field result

| Measure | Result |
|---|---:|
| Route length | 44.73 m |
| Time to completion | 27.98 s |
| Final position error | 7.45 cm |
| RMS error relative to the selected local path | 3.43 cm |
| Maximum commanded speed | 2.0 m/s |
| Active invalid controller messages | 0 |

![Reference path, measured trajectory and obstacles](results/fitzpatrick_v8_20260927/trajectory_overview_en.png)

[Obstacle A](results/fitzpatrick_v8_20260927/obstacle_A_trajectory_en.png) · [Obstacle B](results/fitzpatrick_v8_20260927/obstacle_B_trajectory_en.png) · [Recorded result](results/fitzpatrick_v8_20260927/analysis_summary.json)

## How Fitzpatrick v8 works

1. **Localize:** GPU-assisted particle filtering matches LiDAR against a saved map and uses wheel odometry.
2. **Detect:** filter known wall returns, cluster additional returns, and confirm obstacles across observations.
3. **Plan:** a 5 Hz Frenet planner samples smooth quintic lateral detours within an approximately 3.2 m local window. Collision, curvature and continuity checks select the path.
4. **Control:** 20 Hz dynamic MPC jointly optimizes acceleration and steering over 24 steps / 1.2 s, including lateral vehicle dynamics and actuator lag.
5. **Execute:** independent command supervision, freshness checks and the L1 deadman gate vehicle motion.

v8 carries lateral velocity/yaw-rate estimates continuously through the dynamic model. The predicted lateral-acceleration bound is 1.65 m/s²; curvature speed planning still uses 1.20 m/s². These lateral states are model estimates, not independent IMU measurements. Dynamic-obstacle prediction and overtaking are implemented in the separate laptop simulation and experimental 381 v5 candidate; they are not part of the commissioned v8 release. The simulation demo does not establish physical overtaking acceptance.

## Where to start

- [Current status and version boundaries](docs/STATUS.md)
- [Vehicle commands](docs/OPERATIONS.md)
- [Source/build scope and dependencies](docs/BUILD.md)
- [Curated real-vehicle source snapshot](real_vehicle/)
- [Latest 381 moving-opponent trial](results/381_mppi_20261208/)
- [Fitzpatrick v8 field evidence and English trajectory figures](results/fitzpatrick_v8_20260927/)
- [Risk-aware following simulation reference](Code/sim_ws/BASELINE_EVALUATION.md)
- [Laptop dynamic-overtaking setup and operation](docs/LAPTOP_TAKEOVER_SIM.md)
- [Current 15-trial overtaking report](results/takeover_sim_20261007/REPORT.md)
- [Historical materials and attribution](docs/HISTORY.md)

## Offline native checks

On Linux with a C++14 compiler, Eigen3, jsoncpp, Python dependencies in `tools/requirements-offline.txt`, and **acados v0.4.0** installed:

```bash
export ACADOS_INSTALL_DIR=/path/to/acados_install
bash tools/build_native.sh
bash tools/test_native.sh
```

These commands build a non-actuating probe and run model tests. They do not launch ROS drivers or move the car. The Git source export is not an already commissioned vehicle installation; see [BUILD.md](docs/BUILD.md).

## Repository scope

| Directory | Purpose |
|---|---|
| `real_vehicle/` | Vehicle source snapshots, routes, and 381 MPPI offline replay |
| `deployment/381_2_0/` | Current compact overtaking sources, diagnostics and selected field evidence |
| `oppVehicle/` | ESP32 lead-car control; two independent PS4 controllers |
| `results/` | Field evidence, trajectory figures, and recorded completion status |
| `media/` | Onboard obstacle-avoidance and simulation-overtaking videos with animated README previews |
| `tools/` | Non-actuating native build and model tests |
| `docs/` | Status, operation, build, provenance and cleanup records |
| `Code/sim_ws/` | Independent risk-aware following simulation and shadow-mode reference |
| `Code/f1tenth_stack/` | Hardware stack reference used by the simulation deployment documentation |

The `Code/` reference implementation is separate from the validated v8 Frenet/dynamic-MPC vehicle release. Its simulation/shadow status does not establish physical acceptance.

Compiled binaries, build/install caches and raw ROS logs are excluded. Original field logs and working vehicle releases remain on the Jetson. Obsolete photos/videos, old maps/trajectories, vision/raceline experiments, duplicate workspaces and hardware-design attachments have been removed from the current tree. [HISTORY.md](docs/HISTORY.md) links to the preserved prior revision; Git history has not been rewritten, so historical large objects still contribute to a full clone's size.

Retained source/package notices and acados, BLASFEO and HPIPM notices remain intact. No new blanket license is applied to third-party or legacy material.
