# Static reproducibility audit

Audit date: 2026-10-31. This is a source and documentation review only; it is not a substitute for the active MATLAB experiment run.

## Static checks

- The portable clean-session entry point is root-level `run_project.m`; it invokes the `scripts/run_all_experiments.m` function, which builds and simulates `models/six_dof_control.slx`, writes run data and `results/data/metrics_summary.csv`, then generates figure/animation outputs.
- `config/project_config.m` sets a 10 ms controller sample time and fixed-step `ode3` integration at 5 ms. The separate study torque and speed bounds are labeled assumptions; the xArm6 vendor limits are retained separately as source values.
- Tuning is separate from held-out evaluation: PID and gravity-PID are tested at three gain scales for both 0 and 1 kg training payloads; nominal CTC uses scales 1, 4, 9, and 16, with adaptive CTC sharing the selected CTC gains. The scenario matrix contains 10 cases and 4 controllers, giving 40 evaluation runs.
- Controller source interfaces separate nominal dynamics/context from the true plant payload. The estimator uses simulated measured torque, encoder-derived acceleration, filtering, excitation gating, and bounded mass projection; its controller context does not contain the true payload value.
- Robot provenance and caveats are recorded in `sources_and_licenses.md` and `docs/robot_selection.md`, including xArm6 selection, UR5/UR5e comparison, Kinova rejection, vendor revision/license, payload rating, inertia sources, joint limits, and approximation caveats.
- The static URDF validator checks six revolute joints, inertial values and geometry paths; the mesh-free dynamics URDF is intended to preserve the same kinematics and inertial data as the visual URDF.

## Items to preserve in final reporting

- Runtime results remain pending until the active MATLAB run and verification finish. Do not treat smoke diagnostics as held-out comparison results.
- `scripts/verify_experiments.m` performs an integration-step sensitivity check by halving the `ode3` step from 5 ms to 2.5 ms while retaining the 10 ms controller sample time. It is not a solver-tolerance sensitivity study.
- The end-to-end anti-windup ablation saves enabled/disabled integral norms but does not itself assert which is smaller. Report the observed output; the separate controller math check provides a synthetic anti-windup verification.
- `docs/robot_selection.md` gives an example initial configuration `[0,-0.7,-1.3,0,0.8,0]`, while the actual experiment configuration is `[0,-0.5,-0.5,0,0.8,0]` in `config/project_config.m`. The former is not the study's configured initial pose.
- `PROGRESS.md` retains chronological development notes, some of which describe intermediate work as active or pending. Its final completion section supersedes those historical entries and records the accepted run and failure evidence.

## Runtime status

No MATLAB execution or numerical-result validation was performed by this audit. The parent task's active accepted run and its final logs/results remain the authority for runtime status. Completion claims should wait for setup, model update/simulation, all 40 evaluation cases, verification, saved-data/figure regeneration, and the final checks to finish successfully.

## Final runtime follow-up

The final verification record `results/data/final_verification.json` records exact seeded reproduction (maximum difference zero), regenerated figures, and four persisting failure classifications under step refinement. Execution/reproduction passed; five of forty runs fail the simulation feasibility screen and are explicitly retained as failure diagnostics. The screen flags URDF joint-position bound violations, speed above 3.14 rad/s, or peak absolute tracking error at or above 2 rad; the latter is a gross-tracking guard, not a stability test. Finite signals, torque saturation, and estimator projection/rate bounds are checked separately. These results are not a hardware-safety finding. This follow-up supersedes the pending runtime notes above; the static audit itself remains separate from the numerical evidence.
