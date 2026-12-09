# xArm6 Intelligent Manipulation Extension: Report

**Runtime of every experiment number below: GNU Octave 8.4.0 with an independent rigid-body plant (the "surrogate").**
Section 8 separately records the MATLAB R2026a Update 5 / Simulink / rigidBodyTree checks that were later run on the author's machine (`results/extension/matlab_verification.json`), including two that did not pass.
The research study (`results/data`, `six_dof_control.slx`, controllers, tuning, 40 recorded cases) and the live-control companion were **not modified**.

## 1. Audit: research simulator vs. interactive companion (read from source)

| | Research (`six_dof_control`) | Live companion (`xarm6_live_control`) |
|---|---|---|
| Plant | `models/plant_sfun.m`, torque + disturbance, fixed payload from `cfg.plant.payloadMass` | `interactive/live_plant_sfun.m`, torque only, zero payload |
| Controller | `controller_sfun`: PID, PID+g, nominal CTC, estimated-mass CTC; RLS-style mass estimator, anti-windup, sensor noise | `live_controller_sfun`: one nominal CTC PD, no estimator |
| Reference | scripted joint/Cartesian trajectories (1 rad/s, 2 rad/s² design bounds) | slider-driven governor (0.35 rad/s, 0.6 rad/s²) |
| Rates | controller 10 ms, plant `ode3` 5 ms | controller 20 ms, plant `ode3` 10 ms |
| Contexts | `simulation_context` | `live_context` |

Reusable and reused unchanged: `load_project_robot`, `control_output`, `control_update`, `project_config`, the Dashboard pattern.

## 2. Findings that affect interpretation

1. **Payload inertia convention in the research plant.** `rigidBody.Inertia` is relative to the body frame, so the as-built payload has about −0.0054 kg·m² per kg about its own COM. My dynamics reproduce recorded Simulink traces with residual ≤4.4e-4 N·m under this convention versus up to 7.2e-2 N·m under the physical one. The torque effect is under 0.3 %. The research was left untouched and the extension follows the as-built plant (`xarm6_payload_convention`).
2. **The assumed torque limits cannot hold the rated payload.** At the home pose joint 3 needs 29.7 N·m at 4 kg against a 32 N·m limit. With a 90 % margin the planning payload bound is 3 kg and a 5 kg plan is rejected statically.
3. **Torque is static-dominated.** At 3 kg, joint 2 needs 27.9 N·m statically of a 28.8 N·m peak, so retiming only matters in a narrow limit window.
4. **Estimator speed is a configuration limit.** The payload estimate ramps at the research configuration's mass-rate limit (≈2 kg/s), so convergence time is set by that parameter, not by data quality.

5. **S3 payload draw (corrected).** The first S3 version drew payloads from the project's LCG seeded 732..736; its first output is nearly linear in the seed, so every layout got about 0.51 kg and S3 did not test a range. S3 now uses the explicit list 0.8/2.6/1.4/2.9/0.6 kg, and runs 19-33 were re-executed. Earlier S3 figures (PID 4/5, nominal CTC 1/5) are superseded.

## 3. Implementation (all under `ext/`)

| Task | Files |
|---|---|
| Kinematics / dynamics (toolbox-free) | `core/xarm6_model, xarm6_fk, xarm6_jacobian, xarm6_dynamics, xarm6_friction, xarm6_payload_convention` |
| Cartesian IK | `kin/ext_ik`: damped least squares, multi-start, joint limits, reachability pre-test, singularity flag (σ_min < 0.05), continuous branch by distance to current q |
| Collision | `collision/ext_fit_link_spheres` (sphere covers of the real STL meshes, every sampled vertex covered), `ext_world` (table, ground, boxes, spheres), `ext_clearance` (signed separation, self-collision with sampled allowed-pair matrix) |
| Planning | `planning/ext_rrt_connect`, `ext_edge_valid` (conservative advancement), `ext_shortcut`, `ext_traj_build` (min-jerk, limits met analytically), `ext_traj_brake`, `ext_plan` |
| Feasibility, task | `execution/ext_check_trajectory` (dynamic torque via independent RNE + friction), `ext_task` (plan, brake, replan, resume, fail) |
| Simulation, experiments | `sim/ext_sim_run`, `experiments/*` (runs the unmodified research controllers) |
| MATLAB / Simulink (headless checks executed in R2026a; see section 8) | `simulink/*` (workcell model builder, S-functions, 3-D view), `tests/matlab/verify_workcell.m`, `scripts/probe_capabilities.m` |

Assumptions: obstacle poses are known exactly (simulated perception with a 0.1 s delay); collision geometry is a sphere cover and therefore conservative; the TCP is the link6 flange; planning limits are the live model's verified joint envelope; torque limits are the study's assumed values; unknown payloads lie in 0–3 kg.

## 4. Automated tests (24 pass, 0 fail, 0 skip, Octave)

| ID | Criterion | Status |
|---|---|---|
| CORE-01 | URDF parse: 6 revolute joints, limits equal MATLAB joint_coordinates.csv | PASS |
| CORE-02 | FK equals MATLAB getTransform home transform (<1e-9) | PASS |
| CORE-03 | Jacobian equals numerical FK differences (<1e-6) | PASS |
| CORE-04 | mass matrix SPD/symmetric; gravity = potential gradient; inverse/forward consistent | PASS |
| CORE-05 | payload torque affine in mass (estimator regressor property) | PASS |
| CORE-06 | free-motion energy conserved (RK4, <1e-4 relative) | PASS |
| CORE-07 | dynamics vs recorded Simulink plant traces (0/2/4 kg, rms residual) | PASS |
| IK-01 | solves >=95% of poses reachable by construction from far seeds (pos<1e-4, ori<1e-3) | PASS |
| IK-02 | solutions respect joint limits; unreachable target rejected | PASS |
| IK-03 | continuous branch selection along a Cartesian line (no jump >0.5 rad) | PASS |
| IK-04 | wrist singularity flagged near_singular | PASS |
| COL-01 | sphere covers contain every mesh vertex/centroid of every link | PASS |
| COL-02 | clearance exact for analytic sphere/box/plane cases (<1e-9) | PASS |
| COL-03 | conservative-advancement edge check has zero false-safe vs 2 mrad dense sampling | PASS |
| COL-04 | table, ground and self-collision are detected; home pose is collision free | PASS |
| PLAN-01 | free-space plan: ok, limits satisfied analytically, endpoints reached | PASS |
| PLAN-02 | blocked straight path: collision-free detour, clearance >= planning padding | PASS |
| PLAN-03 | rejection: unreachable, below-table, goal-in-collision, start-in-collision, wall-blocked goal (no_path itself is NOT demonstrated) | PASS |
| PLAN-04 | torque retiming: peak torque <= 90% limit, slowdown >1 when needed; static overload rejected | PASS |
| PLAN-05 | determinism: identical seed gives identical path | PASS |
| TRAJ-01 | min-jerk/brake derivatives analytic == numeric; brake ends at rest | PASS |
| SIM-01 | closed loop (unmodified research CTC) tracks plan: joint RMSE <1e-3 rad, no collision | PASS |
| SIM-02 | new obstacle: brake, replan, resume to goal with zero collisions | PASS |
| SIM-03 | adaptive estimate converges to within 0.1 kg+5% of a 2 kg payload (truth is plant-only by construction, not tested here) | PASS |

## 5. Experiments: 63 executed runs (identical worlds, goals and seeds per controller)

Success = state machine finished **and** final joint error < 0.03 rad after a 1 s settle. Tracking and safety columns average over all executed runs (failures included); completion time over successes. S7 runs are rejections, which is the correct outcome there.

| Group | Controller | Runs | Executed | Success | Rejected | Runs with collision | Joint RMSE [rad] | TCP RMSE [m] | Min sep. [m] | Peak τ ratio | Final goal err [rad] | Time [s] | Payload err [kg] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1 | PID | 1 | 1 | 0 | 0 | 0 | 2.6e-02 | 3.2e-02 | 0.117 | 0.47 | 3.0e-02 | – | – |
| S1 | CTC_nominal | 1 | 1 | 1 | 0 | 0 | 8.1e-05 | 1.8e-05 | 0.117 | 0.39 | 2.2e-10 | 1.4 | – |
| S1 | Payload_adaptive_CTC | 1 | 1 | 1 | 0 | 0 | 1.1e-04 | 2.4e-05 | 0.117 | 0.39 | 2.2e-05 | 1.4 | 0.000 |
| S2 | PID | 5 | 5 | 3 | 0 | 0 | 2.4e-02 | 2.7e-02 | 0.020 | 0.47 | 2.3e-02 | 3.1 | – |
| S2 | CTC_nominal | 5 | 5 | 5 | 0 | 0 | 8.5e-05 | 2.0e-05 | 0.021 | 0.39 | 4.4e-10 | 2.4 | – |
| S2 | Payload_adaptive_CTC | 5 | 5 | 5 | 0 | 0 | 1.0e-04 | 2.4e-05 | 0.021 | 0.39 | 2.3e-05 | 2.4 | 0.000 |
| S3 | PID | 5 | 5 | 3 | 0 | 2 | 4.3e-02 | 3.7e-02 | -0.022 | 0.80 | 3.9e-02 | 2.6 | – |
| S3 | CTC_nominal | 5 | 5 | 0 | 0 | 0 | 8.0e-02 | 1.6e-02 | 0.007 | 0.66 | 1.9e-01 | – | – |
| S3 | Payload_adaptive_CTC | 5 | 5 | 5 | 0 | 0 | 2.1e-02 | 5.0e-03 | 0.017 | 0.66 | 1.5e-06 | 3.6 | 0.000 |
| S4 | PID | 1 | 1 | 0 | 0 | 0 | 5.0e-02 | 2.7e-02 | 0.024 | 0.78 | 3.2e-02 | – | – |
| S4 | CTC_nominal | 1 | 1 | 0 | 0 | 1 | 1.3e-01 | 2.2e-02 | -0.008 | 0.65 | 2.4e-01 | – | – |
| S4 | Payload_adaptive_CTC | 1 | 1 | 1 | 0 | 0 | 1.3e-02 | 3.0e-03 | 0.028 | 0.65 | 7.7e-07 | 10.5 | 0.000 |
| S4_ablation | Payload_adaptive_CTC | 1 | 1 | 1 | 0 | 1 | 2.3e-02 | 5.4e-03 | -0.076 | 0.63 | 3.2e-07 | 2.5 | 0.000 |
| S5 | PID | 1 | 1 | 0 | 0 | 0 | 5.3e-02 | 5.6e-02 | 0.080 | 1.00 | 5.0e-02 | – | – |
| S5 | CTC_nominal | 1 | 1 | 0 | 0 | 0 | 7.5e-02 | 2.1e-02 | 0.106 | 0.87 | 1.6e-01 | – | – |
| S5 | Payload_adaptive_CTC | 1 | 1 | 1 | 0 | 0 | 4.1e-02 | 1.0e-02 | 0.117 | 0.89 | 3.6e-06 | 2.3 | 0.000 |
| S5_ablation | CTC_nominal | 1 | 1 | 0 | 0 | 0 | 7.9e-02 | 2.0e-02 | 0.106 | 0.89 | 1.6e-01 | – | – |
| S5_ablation | Payload_adaptive_CTC | 1 | 1 | 1 | 0 | 0 | 5.2e-02 | 1.2e-02 | 0.117 | 0.91 | 2.5e-07 | 1.4 | 0.000 |
| S6 | PID | 5 | 5 | 0 | 0 | 0 | 4.7e-02 | 5.0e-02 | 0.048 | 0.79 | 5.7e-02 | – | – |
| S6 | CTC_nominal | 5 | 5 | 0 | 0 | 0 | 5.3e-02 | 1.4e-02 | 0.106 | 0.69 | 1.2e-01 | – | – |
| S6 | Payload_adaptive_CTC | 5 | 5 | 5 | 0 | 0 | 2.9e-02 | 6.7e-03 | 0.117 | 0.69 | 9.8e-05 | 1.4 | 0.014 |
| S7 | Payload_adaptive_CTC | 6 | 0 | 0 | 6 | 0 | – | – | – | – | – | – | – |

Groups: S1 no obstacles, 0 kg; S2 static obstacles (pillar + 4 seeded layouts), 0 kg; S3 same layouts, unknown payloads 0.8/2.6/1.4/2.9/0.6 kg (one per layout); S4 obstacle appearing mid-motion, 1.5 kg (`S4_ablation` = same event with no reaction); S5 reduced joint-2 limit (31.5 N·m), 3 kg (`S5_ablation` = feasibility check skipped); S6 payload sweep and an unannounced 0.5→2.5 kg step; S7 goals that must be rejected.

S7 outcomes:

| Scenario | Status | Correct |
|---|---|---|
| unreachable_goal | rejected:ik_unreachable | yes |
| goal_below_table | rejected:ik_violates_joint_limits | yes |
| goal_inside_obstacle | rejected:goal_in_collision | yes |
| start_inside_obstacle | rejected:start_in_collision | yes |
| static_torque_infeasible_5kg | rejected:infeasible_static_torque | yes |
| near_singular_orientation_goal | rejected:ik_near_singular | yes |

Figures: `results/extension/figures/fig1_controller_comparison.png`, `fig2_payload_variation.png`, `fig3_min_separation.png`. Video: `results/extension/demo/xarm6_workcell_demo_surrogate.mp4` (rendered from exported run logs, left = no reaction, right = replanning).

## 6. What the results support

* Only the payload-adaptive controller reaches the goal in every executed scenario with an unknown or changing payload; nominal CTC and PID fail the goal criterion with payload mismatch, and PID collides in 2 of 5 S3 layouts. These are research controllers used as designed and tuned.
* With no payload mismatch nominal CTC and adaptive CTC are equivalent (joint RMSE ≈1e-4 rad). PID at 0 kg lands exactly at the criterion boundary (final error 3.0e-2 rad), so its "failure" in S1 is marginal.
* Collision-aware reaction works in the S4 case: the no-reaction ablation penetrates the obstacle cover by 7.6 cm while the reactive run keeps +2.8 cm and reaches a replanned goal. This is **one** event, one obstacle and one seed.
* **Null result:** skipping the torque-feasibility check (S5 ablation) produced no saturation, so retiming (×1.6) only added 0.8 s here without demonstrably preventing a violation.
* Every unreachable, in-collision, statically infeasible and near-singular goal was rejected with no motion (6/6).

## 7. Limitations

* Trajectories stop at every waypoint (min-jerk segments); replanned detours take up to 10.5 s. No blending.
* `no_path` was never triggered; the failure mode "no path found within the RRT budget" is implemented but not demonstrated.
* Five layouts, one goal family, one seeded payload per layout: failure *rates* have wide uncertainty.
* Collision margins are relative to sphere covers, not true meshes; an 8 mm cover penetration appears in the nominal-CTC S4 run.
* The estimator was only tested within its configured bounds; sensor noise was not enabled in these runs.
* Planning cost in Octave is seconds per plan; real-time replanning behavior in Simulink is unknown.
* Simulated checks only: nothing here is a hardware-certified protective function.

## 8. Verified vs. unverified

**Octave 8.4 (executed):** everything in sections 4-6.

**MATLAB R2026a Update 5 (executed by the author, `results/extension/matlab_verification.json`):**

| Check | Result |
|---|---|
| FK vs `rigidBodyTree.getTransform` | PASS, max diff 3.3e-16 |
| `inverseDynamics` vs `xarm6_dynamics`, as-implemented payload convention | PASS, max 4.3e-14 N·m |
| `inverseDynamics` vs `xarm6_dynamics`, physical payload convention | **FAIL**, max 0.217 N·m. The research plant implements the as-implemented convention (finding 1), so a mismatch against the physical one is expected; it is recorded, not hidden |
| Plant mass-affine acceleration vs `forwardDynamics` | PASS, max 2.3e-12 rad/s² |
| Simulink Cartesian move, PID, 1.5 kg | PASS (TCP error 1.0 mm, torque ratio 0.78) |
| Simulink Cartesian move, nominal CTC, 1.5 kg | **FAIL** against the 10 mm TCP criterion (11.0 mm). The controller does not know the payload; this matches the Octave finding that nominal CTC degrades with payload mismatch |
| Simulink Cartesian move, adaptive CTC, 1.5 kg | PASS (TCP error ~0, estimate 1.50 kg) |

**Still not verified:** the interactive Dashboard bindings, the live 3-D view, obstacle-insertion and replanning inside Simulink, the capability probe (no output file present), and a demo video recorded from Simulink. The video in `results/extension/demo` comes from the Octave surrogate.
