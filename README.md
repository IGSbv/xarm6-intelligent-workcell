# Trajectory Tracking and Payload-Adaptive Control of a 6-DOF Robotic Manipulator

This MATLAB/Simulink project compares independent PID, PID with nominal gravity, nominal computed torque, and computed torque with a bounded online payload-mass estimate on an official UFACTORY xArm6 model. The investigation uses identical actuator constraints, separate true and nominal dynamics, smooth references, held-out trajectories, disturbances, sensor noise, and parameter mismatch.

Verified in MATLAB R2026a Update 5: forty actual Simulink comparison runs, robot/dynamics validation, integration-step refinement, PID anti-windup checks, saved-data plot/video generation, and an exactly repeatable noisy-case replay (maximum difference zero). **35/40 cases satisfy the checked feasibility criteria; five are flagged infeasible** in `results/data/feasibility_summary.csv`. The 4 kg adaptive case overspeeds, and all four severely reduced-torque cases cross position bounds. These are retained failure outcomes, not successful tracking claims. Final execution/reproduction status is `PASS_WITH_INFEASIBLE_RUNS`.

The canonical simulation screen flags a run for any source joint-position-bound crossing, speed above 3.14 rad/s, or peak absolute joint error at or above 2 rad. The 2 rad threshold is a gross tracking-error guard, not a stability test. Finite-value checks, assumed torque saturation, and estimator projection/rate bounds are separate verification assertions. These simulation checks do not establish hardware safety.

For the feasible 2 kg ideal-sensor joint trajectory, estimated-payload CTC reduces mean joint RMSE from 0.05270 to 0.009028 rad against nominal CTC (82.87%). The adaptive circle has 3.77 mm Cartesian RMSE. A separately labeled seeded noise case is included. These findings apply to the configured model and study constraints; the report includes transient, bias, saturation and feasibility limits.

## Run from a clean MATLAB session

MATLAB R2026a, Simulink, and Robotics System Toolbox are required. Simscape, Simscape Multibody, and Control System Toolbox are installed here but are optional for this project. No ROS, Xacro runtime, Python package, compiler, or downloaded MATLAB add-on is required to run the supplied model.

```matlab
% First set MATLAB's Current Folder to the extracted top-level `6dof` folder.
run('run_project.m')
```

That entry point initializes the project, validates the robot, rebuilds and updates `models/six_dof_control.slx`, tunes the baselines on a separate training trajectory, runs the comparison matrix, checks solver sensitivity and anti-windup, and exports measured data, figures, and a replay video. A full run takes several minutes or longer depending on the computer. All noise is seeded (`731`). Existing generated results are replaced. Robot source copies are never modified.

### Interactive arm control in Simulink

To jog the simulated arm from native Dashboard sliders, run this in a clean MATLAB session with Current Folder set to the extracted project root:

```matlab
run('start_live_control.m')
```

Press Run in the opened `models/xarm6_live_control.slx`. Six degree-valued joint sliders, MOVE/HOLD, and MANUAL/HOME switches operate the reference governor; Simulink displays and scopes show actual/reference positions, tracking error, speed, and torque. The nominal computed-torque PD controller and plant both use a **known zero-payload** model. Commands update at 50 Hz, the fixed-step `ode3` plant solver step is 0.01 s (checked against 0.005 s; see `results/interactive/solver_comparison.json`), and a separate MATLAB figure displays the arm from Simulink plant state at 5 Hz. Pacing targets 1× wall time; the final verification measured about 0.70× while running (about 0.79× with the 3-D figure open, both excluding the first second), so this desktop model does not guarantee real-time deadlines. It controls a simulation only: no physical-arm connection, hardware I/O, or hardware safety certification is provided. See [docs/interactive_control.md](docs/interactive_control.md) and [results/interactive/live_verification.json](results/interactive/live_verification.json).

To inspect the model or run one case:

```matlab
addpath('scripts'); cfg = setup_project;
build_model(cfg);
open_system('six_dof_control');
cfg.plant.payloadMass = 2;          % plant only, kg
data = simulate_case(cfg,4);        % 1 PID, 2 PID+g, 3 CTC, 4 estimated-mass CTC
```

Use `run_all_experiments(true)` to resume saved tuning/comparison runs after an interrupted run **only if source and configuration have not changed**. Use the default full run to regenerate results after edits. `generate_figures(pwd)` redraws plots entirely from saved MAT/CSV files. `animate_saved_run(pwd)` replays saved joint coordinates with the supplied meshes.

An optional faster continuation is available after tuning and a first comparison checkpoint: in two separate MATLAB processes run `run_experiment_worker(1,2)` and `run_experiment_worker(2,2)`, then run `collect_experiment_workers` after both finish. Workers own disjoint scenarios and reuse existing per-case files. Use this only with unchanged source/configuration. It needs enough memory and simultaneous MATLAB license availability; it does not require Parallel Computing Toolbox. The supplied accepted dataset was executed this way. Run `final_verification` in a fresh MATLAB session afterward for a seeded noisy-case replay and figure regeneration check.

## Files

- `robot/original/`: pinned vendor Xacro/configuration and BSD license; `robot/meshes/`: licensed STL assets.
- `robot/processed/xarm6.urdf`: portable visual model; `xarm6_dynamics.urdf`: identical joint/inertial model without geometry for faster simulation.
- `config/project_config.m`: centralized SI parameters, gains, sensor models, solver, payload shape, and assumed actuator bounds.
- `models/six_dof_control.slx`: executable Simulink model; Level-2 MATLAB S-functions use normal simulation mode.
- `controllers/`: PID/CTC, aligned anti-windup, filtered projected scalar RLS, and controller math checks.
- `scripts/`: setup, model builder, validation, reference generation, tuning, experiment runner, metrics, figures, and replay.
- `results/data/`: raw MAT/CSV histories, metrics, robot/IK checks, solver sensitivity, and anti-windup verification.
- `results/figures/`: plots and animation generated from saved runs.
- `docs/technical_report.md`, `docs/presentation_outline.md`, `docs/viva_questions.md`: project report and teaching material.
- `PROGRESS.md`: completed work, failures, commands, and verification status.
- `sources_and_licenses.md`: exact robot commit, primary references, and redistribution conditions.

## Modeling scope

The arm has six revolute joints, `joint1` through `joint6`, in radians; gravity is world −z and the tool frame is `link6`. The payload is a rigid body with known COM `[0,0,0.08] m` and inertia per kilogram `[.001,.001,.001,0,0,0] m²` at the flange, consistent with an assumed 50 mm radius sphere. Only its scalar mass is estimated, projected to `[0,5] kg` with a 2 kg/s update bound. Payload geometry is an explicit study assumption. Friction, noise, continuous study torque bounds `[50,50,32,20,20,20] N m`, and their stress variants are assumptions, distinct from vendor ROS configured peak effort values.

The estimator uses measured position/velocity and delayed applied actuator torque; acceleration is a filtered velocity difference. All cases except `noisy_sensors` have zero injected sensor noise and are ideal-sensor simulations. The noisy case uses the configured encoder and torque noise and fixed seed 731. The estimator receives neither true acceleration nor plant payload mass; a simulated applied-torque sensor is assumed. Both computed-torque laws use standard PD acceleration feedback; integral action and anti-windup belong to the PID baselines. The implementation combines online estimation and computed torque; it makes no formal adaptive-stability claim. Link elasticity, motor electrical dynamics, backlash, thermal constraints, contact, grasp impact, and pickup/release are omitted. No hardware validation is claimed.

The MATLAB S-function contexts support one simulation per MATLAB process. Use normal mode; accelerator, generated real-time code, and concurrent simulations within one process are unsupported. The optional worker workflow uses independent processes. The model builder is the portable source of the `.slx` file.

## Release audit and relocation

The resumed release audit replays the current controller against every saved state/torque history. All 40 torque requests, payload-estimate histories, and references reproduce exactly; per-case MAT files match the aggregate and final configurations. See `results/data/resume_dataset_audit.json` and `docs/release_audit.md`. Original executions did not record per-run source hashes; this release binds the saved data to current source hashes through the behavioral replay and final-worker logs.

From the extracted `6dof/` folder, verify one saved case without retuning or running the matrix:

```matlab
addpath('scripts')
verify_packaged_project
```

This runs setup, imports the included visual robot, updates and simulates the shipped model for the saved noisy adaptive case, compares it with saved data, and checks model rebuilding. `audit_final_dataset` instead replays all saved controller histories without plant simulation. Full regeneration remains `run('run_project.m')`.

Runtime robot/model paths resolve from the location of the project code. Absolute paths in older MAT configurations and logs are historical metadata; the runtime rebases them automatically. Optional workers use separate MATLAB processes; concurrent simulations inside a single process are unsupported. The curated ZIP omits caches, superseded raw matrices and temporary files, while retaining all five final infeasible cases, selected labeled development failures, and license notices. Manifests describe the archive snapshot. `scripts/verify_zip_extraction.py` creates a separate temporary extraction and writes an external smoke-validation report bound to that exact ZIP's SHA-256.

See the report and progress log for the final measured findings and verification limits. Integral squared torque is a control-effort metric, **not energy**.


## Intelligent workcell extension (added, simulation only)

See `ext/docs/EXTENSION_REPORT.md`, `ext/docs/VERIFICATION_STATUS.md` and `ext/docs/ACCEPTANCE.md`. Research models, controllers, configuration and results are unchanged. Tested core: `addpath('ext/tests'); ext_run_tests` (MATLAB or Octave). Simulink workcell: `start_workcell` (**not yet executed in MATLAB**; run `ext/scripts/probe_capabilities` and `ext/tests/matlab/verify_workcell` first).
