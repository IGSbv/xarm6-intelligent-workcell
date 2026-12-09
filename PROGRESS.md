# Progress and verification log

Project: Trajectory Tracking and Payload-Adaptive Control of a 6-DOF Robotic Manipulator

**Final status:** implementation and numerical execution/reproduction checks completed; 35 feasible cases and 5 explicitly infeasible failure outcomes. See the final completion section below. Earlier entries are a chronological development record.

## 2026-10-31 (Asia/Calcutta)

- Workspace inspected: `C:\Users\SBV\Desktop\6dof`; initially contains only `.codex/`.
- Windows host; MATLAB R2026a executable found on PATH. Execution, licenses, and installed products are being checked.
- Git 2.53.0 available; Python launchers available. ROS and Xacro are not on PATH.
- Started bounded robot-source discovery and comparison of three official candidates.
- MATLAB execution confirmed: R2026a Update 5, Windows x64. MATLAB, Simulink, Robotics System Toolbox, Simscape, Simscape Multibody, and Control System Toolbox license tests passed.
- Selected official UFACTORY xArm6 at commit `ac736c92b02de7ca7e0be6f737d77d46707464d8`; vendor source/configuration/license and 8 meshes preserved. Gen3 Lite rejected after terminal inertial-data review; UR5e also evaluated.
- Static URDF checks passed: 6 revolute joints, 7 positive inertial bodies, principal-inertia plausibility, 14 resolved geometry references. Geometry-free dynamics URDF is semantically identical in joints/inertial parameters.
- MATLAB robot validation passed: minimum sampled mass-matrix eigenvalue about `1.36e-4`; symmetry error zero; inverse/forward error `<1e-13`; potential-gradient gravity error `<1.3e-8`; payload-affine torque residual `<1.1e-14`.
- Executable `models/six_dof_control.slx` built, opened, updated, and simulated successfully in normal mode. MATLAB S-function callbacks avoid code-generation assumptions.
- Initial build failed because controller context was prepared after block initialization; corrected builder initialization order.
- Initial diagnostic exposed excessive distal PID gains and overly stiff assumed friction relative to the source's small terminal inertia. Those exploratory runs were rejected; revised SI parameters and inertia-aware joint gain scales are recorded in `config/project_config.m`.
- Revised 4-second diagnostics: no NaN/Inf or saturation; nominal CTC maximum tracking error `0.0035661 rad`, estimated-mass CTC `0.0036424 rad`, zero-payload estimate ending `0.0002877 kg`. These are smoke diagnostics, not held-out comparison findings.
- Full tuning and 40-run held-out matrix launched with seed 731, 10 ms controller sampling, Simulink `ode3` at 5 ms. Evaluation and final sensitivity checks are **in progress**.

## Executed commands and logs

- `matlab -batch "run('scripts/inspect_environment.m')"`: execution and license inspection passed (`results/logs/environment.txt`).
- `py -3.12 robot/build_xarm6_urdf.py` and `py -3.12 robot/validate_urdf_static.py`: portable model generation and static source checks passed.
- `matlab -batch "addpath('scripts'); smoke_test"`: first build failed; corrected rerun passed (`results/logs/smoke_launch.log`).
- `matlab -batch "addpath('scripts'); diagnose_smoke"`: initial diagnostic showed instability; task-owned diagnostic process stopped after evidence was captured. Revised diagnostic completed (`results/logs/diagnostic_revised_launch.log`).
- `matlab -batch "addpath('scripts'); run_all_experiments"`: active full project verification (`results/logs/full_run_launch.log`, `results/logs/experiments.txt`).
- Full runner first stopped on MATLAB's schema mismatch when assigning into an untyped empty structure. Typed record schemas/first-record initialization fixed tuning, run checkpoints, summary rows, and sensitivity records. The restarted run is `results/logs/full_run_revised_launch.log`.
- The first provisional comparison showed unstable PID behavior on the no-payload held-out case. Its tuning had used only 1 kg and the PID output used the previous filtered velocity rather than incorporating the current sample. Those provisional files are archived under `results/rejected_runs/` and excluded from accepted figures/analysis.
- Corrected the current-sample derivative filter. Exact MATLAB sampled local linearization (including filter, integral, ZOH, and nominal friction) gives largest pole magnitude `0.9938` at the nominal pose; half derivative gains give `0.9940`. This is a local screen, not a nonlinear stability proof.
- Restarted robust training with **both 0 and 1 kg** on a separate 6-second trajectory. PID uses scales `[0.75,1,1.3]`; nominal CTC uses wider bandwidth scales `[1,4,9,16]` so its baseline is not restricted to a weak low-bandwidth setting. Adaptive CTC shares the selected nominal-CTC gains. Current full run log: `results/logs/accepted_run_launch.log`.
- Robust tuning completed successfully; selected PID and gravity-PID scale 1.3, CTC scale 16 (nominal acceleration bandwidth 32 rad/s). Training costs and raw training runs are saved in `tuning_summary.csv` and `tuning.mat`.
- Corrected held-out no-payload results are stable and unsaturated: mean joint RMSE PID `0.0113962`, gravity PID `0.00113655`, nominal CTC `2.61066e-5`, estimated-payload CTC `2.62116e-5` rad. These are accepted comparison records, still pending full-matrix verification.
- To shorten runtime, the accepted serial runner was stopped at a saved case boundary and remaining **disjoint scenarios** assigned to two separate local MATLAB processes via `run_experiment_worker(1,2)` / `(2,2)`. Each process runs the actual normal-mode Simulink model with identical seed/configuration; there is no Python numerical substitute. Collector rebuilds the same forty-run dataset and runs the same checks. The default clean-session entry point remains serial and reproducible.
- Further development runs exposed a **material adaptive-controller failure** at 4 kg and in the severe saturation case: fast RLS mass changes multiplied a virtual-acceleration integral correction by a different inertia, producing large transients and source-speed violations. Correct mass convergence did not imply acceptable tracking. These runs are archived under `results/development_integral_ctc/`; their measured findings are preserved in `docs/development_findings.md`. They are excluded from final accepted metrics.
- Replaced both computed-torque laws with standard PD computed torque (no integral state), preserving PID anti-windup. The estimator now projects into `[0,5] kg` and limits its applied update to `2 kg/s`. Covariance remains at its prediction during rate clipping so it does not collapse before the parameter step is actually applied.
- Final robust training covers 0, 1 and 4 kg. The unchanged PID 0/1 kg training data are reused and extended with 4 kg; CTC is rerun at all masses. Each CTC candidate also undergoes a 4 kg adaptive training-speed check against 3.14 rad/s. A fresh joint evaluation trajectory (`heldout_joint_v2`) is reserved after this development correction; the Cartesian circle remains separate. Active command: `matlab -batch "addpath('scripts'); retune_after_development"` (`results/logs/robust_retune_launch.log`).
- Final study gains were strengthened after initial stable diagnostics, then selected by the training grid. The held-out matrix will use the saved tuned gains, not the earlier diagnostic gains. The reduced-limit test adds an 8 N·m, 0.3 s joint-3 pulse to exercise bounded saturation and recovery.
- An attempted read of the installed S-function example used an incorrect directory. The actual template locations were found under MATLAB `toolbox/simulink/sfuntemplates`; release-specific official documentation was checked.

## Final completion and verification

- All 40 final comparison runs executed in MATLAB/Simulink with finite logged signals and enforced torque bounds. Canonical datasets: `results/data/all_runs.mat`, per-case MAT/CSV histories, and `metrics_summary.csv`.
- **35/40 cases meet the monitored feasibility criteria; 5 are INFEASIBLE.** The 4 kg adaptive case violates source speeds. All four reduced-torque cases violate position bounds; both CTC variants also overspeed. Those metrics are failure diagnostics and mathematical extrapolations outside the joint domain, not successful physical tracking claims. Hard-stop/contact and a velocity governor are omitted.
- Robot static/inertial/dynamic validation, MATLAB controller isolation audit, projected/rate-bounded estimator, actual torque clipping, and PID anti-windup math checks passed.
- Four feasible 2 kg comparisons were rerun at 2.5 ms versus 5 ms integration with unchanged 10 ms sampling. Maximum relative RMSE change `2.016e-6` (fraction); largest path difference `8.713e-6 rad`.
- Four representative infeasible cases were rerun with the smaller integration step. All four failure classifications persisted; the failed outcomes are not coarse-step artifacts.
- Anti-windup diagnostic: peak integral norm `1.27967` enabled versus `4.56012` disabled. This is an algorithmic diagnostic in the stressed case, not a feasible tracking claim.
- Fresh MATLAB session ran setup, robot validation, model open/update, and the noisy adaptive case. Replayed q/torque/mass arrays matched the saved run **exactly (maximum difference 0)**.
- Figures were regenerated from saved data and visually inspected. The arm replay was exported to MP4 using the preserved meshes and explicit assumed payload visual.
- Final MATLAB execution/reproduction status: `PASS_WITH_INFEASIBLE_RUNS` in `results/data/final_verification.json`. Numerical execution and reproducibility passed; controller feasibility across the full test matrix did not.
- Technical report, automatically generated measured tables/analysis, source/license notes, presentation outline, viva questions, and clean-session instructions are supplied.
- VideoReader opened the exported H.264 MP4 and decoded its first frame: 12.1 s, 10 fps, 1126 × 878 pixels (`video_validation.json`). Codec padding to an even frame size is benign.
- No missing software/license/resource blocker remains. Hardware validation, a formal adaptive-stability proof, and optional pickup/contact dynamics were not performed and are outside this simulation's claims.

## Final commands

- `run_experiment_worker(1,2)` / `(2,2)`: all forty final per-case files produced (`final_worker_*_launch.log`).
- `collect_experiment_workers`: canonical collection, feasibility classification, four solver checks, anti-windup ablation, saved-data figures and animation; exit 0 (`collection_launch.log`).
- `verify_failure_sensitivity`: four failed-case integration refinements; exit 0, four classifications persist (`failure_sensitivity_launch.log`).
- `final_verification`: fresh-session validation, exact seeded replay, figure/video regeneration and Code Analyzer inspection of 38 files; exit 0 (`final_verification_launch.log`). Only nonfatal style/unused warnings were reported; the unused controller variable was subsequently removed and checked.
- `docs/build_results_report.py --require-complete`: all forty rows and canonical feasibility metadata used to build the written analysis.
- `scripts/package_project.py`: source/archive SHA-256 manifests generated and the complete ZIP's CRC verified. Archive path: `deliverables/6dof_control_project.zip`; final archive size/hash are recorded in `results/data/package_validation.json`.

Detailed execution output, including rejected attempts, is retained in `results/logs/` and the clearly labeled development folders.

## Resumed final-packaging audit

- Preserved the completed source, tuning, forty-run dataset, and five infeasible outcomes. No tuning or full plant experiment matrix was repeated.
- Read and reconciled README, report, source/license records, current source, saved configurations, worker logs and final verification metadata.
- `audit_final_dataset` passed on all forty unique scenario/controller keys. Per-case MAT records equal the aggregate and final scenario configurations. Current controller torque requests, mass histories and reference signals replayed exactly (maximum differences zero) on every saved sample. Per-case/current-source/configuration hashes are saved in `resume_controller_replay_audit.csv` and `resume_dataset_audit.json`. Original runs did not stamp source hashes; this establishes behavioral correspondence rather than inventing a historical attestation.
- The two final worker logs have forty unique RUN records, forty matching DONE records, and zero reused cases. No stale rejected case was found in the canonical matrix.
- Independent saved-data recomputation confirmed 35 feasible and five infeasible cases, all finite signals and enforced assumed torque limits; headline values are 82.8680% and 3.765705 mm. The exact sampled criteria and all five violations are documented in `docs/release_audit.md`.
- Runtime asset/model lookup now derives from each script's project location; saved absolute `cfg.root` fields remain historical metadata and are rebased automatically. No controller equations, numerical tuning or final recorded responses were changed.
- Packaging now uses an explicit allowlist: final cases, required source/assets, validation records, figures/video, selected labeled development failures and licenses. Caches, duplicate log captures, temporary files and superseded raw matrices are omitted from distribution while workspace originals remain preserved.
- `scripts/verify_zip_extraction.py` is the final exact-archive check: CRC/SHA-256 verification, safe separate temporary extraction, mesh resolution and one representative MATLAB simulation plus model-rebuild check. It records its observed result and the tested ZIP hash externally in `results/data/package_smoke_validation.json`.

### Exact packaged extraction: completed

- Curated archive: 297 files, 83,148,909 bytes. CRC passed and all 296 manifest-listed file hashes matched after extraction (the manifest itself is the additional archive member).
- Tested ZIP SHA-256: `9bfc1fe0e454c91372a354040c3a2d7e01a7948cf429a0f6c48a415cdd1f51ab`. The ZIP was kept unchanged after this test.
- Separate temporary project: `C:\Users\SBV\AppData\Local\Temp\xarm6_release_verify_ipqr9kxz\6dof`. All 14 mesh references resolved to eight included assets and the six-axis visual model imported.
- Fresh MATLAB R2026a Update 5 loaded/updated the shipped model from the extraction, simulated the saved 12-second noisy adaptive case, and matched saved q/dq/requested torque/applied torque/mass arrays exactly (maximum difference 0). The model rebuild and update also passed there.
- This deliberately retained the old `cfg.root` metadata while runtime resources resolved only inside the extraction. Evidence: `results/data/package_smoke_validation.json` and `results/logs/resume_extracted_smoke_launch.log`.
- The post-package validation record and this mutable progress-log update are external to the immutable tested ZIP. The ZIP includes the audit scripts needed to repeat them. No tuning, full plant matrix, or infeasible-case replacement was performed on resume.

## Interactive live-control companion (2026-10-31)

Separate from the 40-case study; the research ZIP, forty recorded cases and tuned gains were not touched.

- Added `models/xarm6_live_control.slx` (built by `interactive/build_live_model.m`): native Dashboard sliders for six joint targets in degrees, MOVE/HOLD and MANUAL/HOME switches, a rate- and acceleration-limited reference governor (0.35 rad/s, 0.6 rad/s²), nominal zero-payload computed-torque PD with actuator saturation, status displays/scopes, and a separate 3-D arm figure at 5 Hz. Launch with `start_live_control.m`.
- Early builder failures (`deleteContents` misuse; Scope `MaxDataPoints` type) are kept in `results/logs/live_initial_smoke*.log` and were repaired before the final verification.
- Solver choice: 5 s runs of `ode3` at 5 ms (reference), `ode3` at 10 ms and `ode4` at 10 ms; the 10 ms `ode3` plant differed by at most 7.5e-4 in state and 6.0e-6 N·m in torque, so `ode3` at 10 ms is the live setting (`solver_comparison.json`).
- Final MATLAB R2026a verification (`results/interactive/live_verification.json`): `PASS`. Six native slider bindings; four runtime target changes while the simulation ran; all six joints moved; HOLD, MOVE and HOME exercised (home error 3.5e-4 rad); constraint-stop test passed; peak speed 0.242 rad/s; max tracking error 0.278 deg; live 3-D view passed.
- Pacing: 1× requested; about 0.70× achieved (0.79× with graphics). Soft real time only, no deadline guarantee.
- Documentation corrected to match the final evidence: the README and `docs/interactive_control.md` previously quoted a 0.005 s plant step and 0.53× pace from an earlier build.
- Scope: simulation only. No hardware I/O, e-stop or safety-rated supervision.
- Companion archive: `scripts/package_live_control.py` writes `deliverables/xarm6_live_control.zip` (SHA-256 manifest, CRC check, safe extraction). Its extracted-package MATLAB smoke test (`interactive/verify_live_package.m`) needs MATLAB R2026a; see `results/interactive/package_validation.json` for whether that test ran for a given archive.

## Intelligent workcell extension

Added under `ext/` (no existing file modified by this extension): independent kinematics/dynamics, Cartesian IK, sphere-cover collision checking from the real STL meshes, RRT-Connect planning with time parameterisation and torque feasibility, a shared task state machine, an Octave surrogate simulator running the unmodified research controllers, 24 automated tests (24 pass in Octave 8.4), 63 executed experiment runs, figures and a video. The author later ran `verify_workcell` in MATLAB R2026a Update 5 (5 PASS, 2 FAIL, explained in `ext/docs/VERIFICATION_STATUS.md`) and the headless Simulink workcell simulations ran; the interactive Dashboard, 3-D view and capability probe are not verified. S3 payloads were corrected and runs 19-33 re-executed.
