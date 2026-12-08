# Current status

## Vehicle checkpoint (2026-12-08)

The 381 2.0 C++ MPPI candidate completed a moving-opponent right pass and
started returning to the reference line. The planner rejected the final
return segment and the vehicle stopped 45.3 cm short of the endpoint.
Three software scenarios completed the pass, return, and stop. The
[trial record](../results/381_mppi_20261208/) includes the trajectory and
criteria for the field and software results.

## Vehicle checkpoint — 2026-11-17

Current C++ dMPC completed the original 381 2.0 open route past a stationary,
shell-covered lead; the operator confirmed no contact. Final endpoint distance
was 9.07 cm. Eight-view geometric template association is integrated with the
controlled-scene assumption that only the lead may move. PID and dMPC stationary
closed-loop software checks passed; this physical trial used dMPC. Return
oscillation remains (18.31 cm peak cross-track error). Continuous moving-opponent
overtaking is not qualified. [Source, evidence, limits and reproduction](VEHICLE_PROGRESS_20261117.md).

Earlier dated checkpoints below retain their original scope.

## Vehicle checkpoint — 2026-11-08

Current 381 2.0 compact v5 uses a fixed right passing path and C++ dynamic MPC.
Both cars moved, with no operator-reported contact; the latest logged run
stopped with `joint_mpc_solver_4` after about 2.98 s, 4.78 m before the endpoint.
Input-gate repair and zero/localization checks passed; full physical overtaking
remains incomplete. [Latest settings, source and evidence](VEHICLE_PROGRESS_20261108.md).

The sections below preserve earlier version-specific results. Statements such
as “no physical test” and “latest” in dated historical sections apply to those
checkpoints, not the current v5 experiment.

## Checked control feedback — 2026-11-06 (development, simulation only)

P0/P1 implementation adds a shared timed-reference contract, transactional
rollback of rejected MPC command/observer state, one fully checked cold solve,
and a new checked same-side continuation after an ahead-of-target control veto.
Clock/horizon, map/body, freshness, residual and deadline checks remain active.
The user position-50 GUI failure is retained; a later clean diagnostic does not
establish that the failure is fixed. Read the actual frozen-screen outcomes in
[CONTROL_RECOVERY_20261106.md](CONTROL_RECOVERY_20261106.md).
Planning remains synchronous; broader phase recovery, P2 and P3 are pending.
Real-v8 source/model are unchanged. No physical dynamic-overtaking approval.

2026-11-07 validation: ON nominal positions 00/25/50/75 were clean in the
complete eight-run paired screen; separate visible GUI position 50 completed
at 13.45 s without post-init stop. Live rejection-recovery was not naturally
exercised, and position 75 was slower. `v8_static` stopped before the obstacle
despite its old safety-only evaluator pass; static regression is NOT CLEAN.
Read [the full report, including failures](../results/control_recovery_20261107/REPORT.md).

## Laptop speed experiment — 2026-11-05 (opt-in)

Implemented checked speed-proposal search, physical-path braking distance and
separate geometric steerability versus timed lateral acceleration limits.
The retained dynamic MPC, hard collision/map tests and real-v8 deployment are
unchanged. Position 00 improved in the latest candidate comparison from
10.95 s to 8.70 s, but other positions still show slower completion, cancelled
attempts and occasional controller failures. This is not overall acceptance.
Defaults remain legacy; use the explicit experimental wrapper to reproduce.
See [experiment evidence](SPEED_PROFILE_20261105.md) and
[method choices/tradeoffs](PLANNING_CONTROL_TRADEOFFS.md).

## Laptop stability work — 2026-11-04 (not release acceptance)

Recovery fixes and opt-in progressive passing-speed/early-return experiments
have been implemented and actually tested. Repeated trials still expose
infeasible SQP corridors, recovery failures and an occasional SQP deadline
miss. Neither experimental policy is enabled by default. Dynamic overtaking
is **not fully accepted in simulation or on the physical vehicle**.
See [the current implementation and evidence](STABILITY_20261104.md).

## Historical source export — 2026-10-06

## Development snapshot — 2026-10-20 (not release acceptance)

Track-assisted prediction, time-indexed references to the retained v8 MPC,
cancel/rejoin recovery and control-clock freshness-triggered replanning are
implemented on `codex/track-aware-timed-mpc-20261016`. Latest evidence is from
2026-10-18, not a new physical test. The latest right-side dropout/noise trial
completed in full with zero collision, boundary violation or MPC failure.
The preceding 12-run campaign still contained a collision and an additional
fail-stop trial; both remain archived. Full multi-seed validation and static-v8
regressions on the latest code are **pending**. No real-car deployment approval.

See [the progress/evidence report](../results/track_aware_timed_20261018/REPORT.md)
and [the implementation contract](TRACK_AWARE_TIMED_CONTROL.md). Historical
results below describe their own code versions, not acceptance of this branch.

The most recent physical evidence in this workspace is dated **2026-09-27**, not the export date.

| Entry point on the commissioned Jetson | Active release | Evidence scope |
|---|---|---|
| `fitzpatrick_avoidance_dynamic_mpc.sh` | `ground_fitzpatrick_joint_20260927_v8` | One full Fitzpatrick A/B lap passed; operator confirmation saved. |
| `fitzpatrick_avoidance_pid.sh` | `ground_fitzpatrick_joint_20260927_v2` | Separate earlier PID branch. The recorded `20260927_212615` result has `passed=false`; do not count the v8 MPC run as PID acceptance. |

Historical PP/PID/MPC tests on the 381 map are separate experiments. They do not establish Fitzpatrick dual-obstacle acceptance for those controllers.

## Separate simulation demo

The [edited overtaking video](../media/Simulation_Overtaking_Success.mp4) is a 19.5-second continuous excerpt from the final attempt in a user-provided two-vehicle RViz simulation recording. The blue vehicle completes a pass, rejoins the reference route, and remains ahead to the end of the excerpt. This replaces the earlier excerpt from an unsuccessful attempt. It does not change the physical v8 acceptance scope or establish that the exported v8 code implements dynamic overtaking. See [media provenance and editing details](../media/README.md#simulation-overtaking).

## v8 change

A previous run stopped on the return from obstacle B with solver status 4. Replacing lateral velocity with zero and yaw rate with a kinematic estimate every tick was inconsistent with the optimizer's dynamic prediction. v8 propagates those estimates continuously using the same backward-Euler model. The user also authorized the lateral prediction bound to change from 1.50 to 1.65 m/s². Collision clearances, steering limits, L1 behavior, 500 ms input age and 45 ms compute deadline were retained.

## Evidence

- Unmodified recorded inputs: 220-frame and 428-frame fault replays passed; observer equation/reset checks passed.
- Four two-obstacle full-lap model cases and three actuator-response cases passed.
- Non-actuating ROS obstacle/fault checks and three endpoint checks passed.
- Field run `20260927_232018-closed-frenet-ground-attempt`: 44.7315 m in 27.9834 s, endpoint error 0.07453 m, no active invalid controller messages. Final ERPM/current/fault were zero.
- Operator: both obstacles passed without contact, little oscillation, natural stop.

B was passed on the opposite side from the previous failed trial. A single field run does not isolate the effects of state estimation, constraint margin and planner choice. Repeatability at other placements remains to be tested.

Published JSON files preserve selected original evidence. `RAW_LOG_HASHES.json` identifies the larger logs retained on the Jetson. Plots use PF-estimated vehicle positions and accumulated LiDAR returns; neither is an independent survey or a measurement of physical body clearance.

## Next work

1. Repeat the same configuration at unchanged A/B positions.
2. Test additional static-obstacle positions with adequate maneuvering space.
3. Evaluate PID separately before claiming comparable results.
4. Add moving-obstacle prediction and behavior selection before overtaking tests.

## Laptop simulation update — 2026-10-08

This does not replace or extend the physical evidence above. On the existing
Fitzpatrick map/route, the new headless simulation campaign ran two 15-trial
batches and preserved all failures. The final batch passed 13/15 configured
checks: route cruise 3/3, 1.5 m/s overtaking 3/3, 2.0 m/s overtaking 3/3,
follow/wait 3/3, dropout-plus-noise 1/3. All 15 were free of sampled collision
and boundary violation. The 2.0 m/s runs still each triggered one MPC fail-stop;
dropout recovery remains incomplete. This is **not** a physical overtaking gate.

See [the new report](../results/fitzpatrick_sim_20261008/REPORT.md), including
compressed raw trajectories/predictions and separate English plots. Prefer
`./run_takeover_trial.sh fitzpatrick_1p5 '' 1 my_trial false` from `Code/sim_ws`.
