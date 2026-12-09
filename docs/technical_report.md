# Trajectory Tracking and Payload-Adaptive Control of a 6-DOF Manipulator

**Undergraduate control systems project — technical report**  
**Status:** The 40-run MATLAB/Simulink comparison, clean-session replay, robot/controller checks, numerical sensitivity checks, and saved-data figure/video regeneration completed. Final verification reports `executionAndReproducibility: PASS`, a seeded replay maximum difference of 0, and overall status `PASS_WITH_INFEASIBLE_RUNS`: 35 runs are feasible and five are retained as constraint-failure diagnostics. See [final verification record](../results/data/final_verification.json).

## Abstract

This project compares four torque-control strategies on a six-revolute-joint xArm6 rigid-body model: independent joint PID with saturation anti-windup, PID plus nominal gravity compensation, computed torque using a fixed nominal payload, and computed torque using an online estimate of one unknown payload mass. All controllers share reference, plant, sample time, disturbance, sensor model, and actuator bounds. The estimator uses a unit-payload inverse-dynamics regressor and a projected scalar recursive least-squares update. Across the held-out 2 kg scenario, adaptive computed torque reduced mean joint RMSE from 0.05270 to 0.009028 rad (82.87%) under the configured limits. In the separate Cartesian-circle scenario, adaptive Cartesian position RMSE was 3.766 mm. These are simulation results for this model and fixed seed, not hardware evidence or statistical robustness claims. Five runs violated documented constraints and are excluded from feasible tracking comparisons. Final verification passed the clean-session seeded replay with maximum difference zero and regenerated figures and video from saved data.

## 1. Objective and research question

The engineering objective is to evaluate the effect of payload mismatch on six-axis trajectory tracking under fixed, explicitly assumed simulation torque limits and a reproducible solver setup. The central question is:

> How does an unknown payload affect trajectory tracking, and how much can payload estimation improve performance under the same actuator constraints?

The comparison is limited to the selected model, configured payloads, trajectories, sensor assumptions, actuator bounds, and numerical solver. It does not establish universal controller rankings or hardware safety.

## 2. Robot and coordinate conventions

The selected model is the UFACTORY xArm6 fixed-base arm with six actuated revolute joints, imported from the preserved official robot-description source into MATLAB `rigidBodyTree`. The current study configuration uses the nominal joint vector `[0, -0.5, -0.5, 0, 0.8, 0] rad` and tool frame `link6`. Joint coordinates are the six URDF actuated joints in imported tree order, in radians; rates and accelerations use rad/s and rad/s². Positive directions, axes, limits, body inertias, source revision, and mesh licensing are listed in `sources_and_licenses.md` and the robot validation output.

The base gravity vector is configured as `[0 0 -9.81] m/s²`. The tool frame used by kinematics and the study payload attachment is `link6`. The simulated payload has a known fixed transform and center of mass in this frame. Its scalar mass varies by scenario; inertia per kilogram is held fixed so the rigid-body contribution is affine in mass. Visual and collision meshes are not used to infer mass or inertia.

URDF values and project assumptions must remain distinguishable: inertial tags are the imported nominal rigid-body data, whereas payload geometry, friction, actuator torque bounds, sensor noise, and any plant parameter scaling are study parameters unless the source notes document otherwise. Torque limits in `config/project_config.m` are simulation assumptions unless a matching manufacturer limit is explicitly evidenced in `sources_and_licenses.md`.

## 3. Dynamic model

The plant is simulated with the rigid-body equation

\[
M_p(q)\ddot q+C_p(q,\dot q)\dot q+g_p(q)+f_p(\dot q)
=\tau_{act}+\tau_d.
\]

Here `q` is the six-joint position vector, `M` is the inertia matrix, `C qdot` represents velocity-dependent rigid-body torque, `g` is gravity torque, `f` is modeled friction, `tau_act` is the torque after saturation, and `tau_d` is an external joint-torque disturbance. The plant is integrated by the solver selected in the project configuration. For a given configuration and payload attachment, the model is assembled separately for the plant and controllers so the controllers do not observe the plant's true scenario mass.

For zero-payload model `B` and a rigid attachment carrying one kilogram with the configured center and inertia per kilogram `U`, inverse dynamics are affine in mass under the stated fixed-geometry assumption:

\[
ID(q,\dot q,\ddot q;m)=ID_B(q,\dot q,\ddot q)
+m\bigl(ID_U(q,\dot q,\ddot q)-ID_B(q,\dot q,\ddot q)\bigr).
\]

Friction uses the configured smooth approximation

\[
f(\dot q)=b\odot\dot q+f_c\odot\tanh(\dot q/v_s),
\]

with elementwise multiplication and smoothing velocity `v_s`. The nominal and plant friction coefficients can differ in the documented mismatch case.

## 4. Controller equations

Let `q_r`, `qdot_r`, and `qddot_r` denote the reference; define `e=q_r-q` and `edot=qdot_r-qdot`. The integral state `xi` is used by PID modes only. All feedback gains are diagonal six-joint vectors.

### 4.1 Independent PID with anti-windup

\[
\tau_{PID}=K_{p,p}e+K_{i,p}\xi+K_{d,p}(\dot q_r-\dot q_f),
\]

where `qdot_f` is the filtered measured joint velocity. The PID integrator uses error feedback plus back-calculation from the difference between previously applied and requested torque. This lets it unwind while the actuator is saturated.

### 4.2 PID with nominal gravity compensation

\[
\tau_{PID+g}=\tau_{PID}+g_n(q;m_n).
\]

The nominal payload `m_n` is a controller configuration value. The true plant payload is not passed into this calculation.

### 4.3 Nominal computed torque

Computed torque uses a standard PD virtual acceleration and has no integral term:

\[
a=\ddot q_r+K_{d,c}\dot e+K_{p,c}e.
\]

Then

\[
\tau_{CT}=ID_n(q,\dot q,a;m_n)+f_n(\dot q).
\]

There is no computed-torque integral state to wind up. Saturation still limits the torque request. The same PD gains are used by mode 4. No formal adaptive-stability claim is made for this implementation.

### 4.4 Computed torque with payload estimate

The controller substitutes its projected estimate `mhat` for `m_n`, using the same PD virtual acceleration:

\[
\tau_{CT,\hat m}=ID_B(q,\dot q,a)
+\hat m\left[ID_U(q,\dot q,a)-ID_B(q,\dot q,a)\right]+f_n(\dot q).
\]

The controller receives `mhat`, the nominal models, measured encoder signals, and delayed applied torque. It cannot access the plant context or true scenario payload. This is an online parameter estimator combined with a model-based controller; it is not presented as a proven adaptive controller.

### 4.5 Actuator saturation

Each requested joint torque is clipped by the same configured native Simulink saturation block for all controllers:

\[
\tau_{act,i}=\operatorname{clip}(\tau_{raw,i},-\tau_{lim,i},\tau_{lim,i}).
\]

PID modes back-calculate their integral state from applied-versus-requested torque. Computed-torque modes have no integral state; peak torque and saturation fraction are calculated from saved requested and applied signals.

## 5. Payload estimator

The payload mass is one unknown scalar. The known attachment transform, center of mass, and inertia-per-kilogram model make payload torque linear in that scalar. Using measured joint state, filtered finite-difference acceleration, measured applied actuator torque, nominal inverse dynamics and friction, form

\[
y=\tau_{meas}-ID_B(q,\dot q,\widehat{\ddot q})-f_n(\dot q),
\qquad
\phi=ID_U(q,\dot q,\widehat{\ddot q})-ID_B(q,\dot q,\widehat{\ddot q}).
\]

Ideally, `y = phi*m + noise`. Low-pass filtering is applied to residual and regressor. After filter warm-up and an excitation threshold check, the scalar RLS proposal is

\[
P^- = \min(P_{max},P/\lambda),\qquad
K=P^-\phi_f/(R+P^-\phi_f^T\phi_f),\qquad
\tilde m=\Pi_{[0,5]\,\mathrm{kg}}\left(\hat m+K^T(y_f-\phi_f\hat m)\right).
\]

The projected proposal is rate-limited before application:

\[
\hat m^+=\hat m+\operatorname{clip}(\tilde m-\hat m,
-\dot m_{max}T_s,\dot m_{max}T_s),\qquad \dot m_{max}=2~\mathrm{kg/s}.
\]

When the rate cap is active, the scalar RLS weighting state is held at its predicted value, \(P^+=P^-\); otherwise it uses \(P^+=\max(P_{min},(1-K^T\phi_f)P^-)\). The physical projection interval is 0–5 kg. The excitation gate can freeze adaptation when the regressor magnitude is too small. These safeguards do not guarantee convergence. The scalar \(P\) is an internal algorithm state, not a formal statistical covariance: filtered sensor signals and the regressor do not satisfy the ideal white-noise RLS assumptions. Encoder noise enters both velocity and acceleration estimates; external disturbance torque, friction mismatch, and torque bias can also look like payload torque. The estimator is not given the disturbance input, so the pulse can temporarily bias the estimate. Rich motion can improve robustness to noise and model mismatch, but is not always necessary for scalar mass identification: at a static pose, a nonzero gravity-torque regressor can identify mass under ideal sensing and an exact model. A pose/trajectory with negligible regressor, or a setup where the mass effect is confounded with bias and modeling error, cannot reliably identify it. The estimate uses applied torque (plus configured sensor noise) and filtered velocity-derived acceleration; these are simulation sensor assumptions, not claims about an xArm sensor interface.

## 6. Reference and experiment design

The tuning reference is the six-second `training_joint_v1` sinusoidal trajectory. Evaluation uses a distinct twelve-second `heldout_joint_v2` with new amplitudes, frequencies, and phases. Both use quintic endpoint ramps. This held-out trajectory is not used to choose gains.

The optional Cartesian reference is a small circle in the initial tool plane that passes through the forward-kinematics pose at the nominal joint configuration, so the robot starts and ends at its initial pose. Inverse kinematics is seeded from the preceding solution and uses the fixed tool orientation. One clamped cubic spline per joint interpolates the dense IK path with zero endpoint velocity. Velocity and acceleration are evaluated by differentiating those exact piecewise polynomials, and the simulation reference uses the same splines. Endpoint acceleration, joint-step continuity, forward-kinematics residuals, and Jacobian singular values are checked. The runner then checks joint position, velocity, and acceleration bounds before simulation.

The held-out matrix covers nominal/no payload; fixed 0.5, 2, and 4 kg payloads; a 1 kg nominal controller payload against a true 2 kg payload; a bounded torque pulse; reduced actuator limits with a joint-3 load pulse; noisy sensors; 5% plant mass/inertia and 15% friction mismatch; and a 25 mm Cartesian circle. The Cartesian circle is generated separately from the `heldout_joint_v2` joint evaluation trajectory. All ten scenarios use all four controllers, giving forty comparison runs. Pickup/release is omitted.

All cases except `noisy_sensors` are **ideal-sensor simulations**: encoder and actuator-torque noise standard deviations are zero. Acceleration is still estimated by filtered velocity differences, rather than read from the plant. The noisy case uses independent zero-mean Gaussian position noise of `1e-4 rad`, velocity noise of `0.002 rad/s`, and torque noise of `0.05 N m`, with seed 731. Velocity, acceleration, and residual/regressor filter cutoffs are 30, 12 and 6 Hz. These are assumed sensor characteristics, not manufacturer specifications. Every controller receives the same seeded encoder noise; the estimator uses the noisy torque measurement while anti-windup uses the known applied saturation command.

PID gains were selected on the separate training trajectory at 0 and 1 kg, then kept unchanged when the 4 kg payload was added to the PID robustness check. The fresh computed-torque tuning considered 0, 1, and 4 kg; its objective minimized the worst of the three mean-squared joint errors plus (10^{-5}) times mean squared applied torque normalized by the study limits. Nominal and payload-estimated computed torque share the same selected PD gains. A candidate CTC gain set is eligible only when the 4 kg training run for both CTC modes stays below the 3.14 rad/s joint-speed ceiling. PID gain scales are 0.75, 1, and 1.3. CTC scales are 1, 4, 9, and 16, with matching proportional/derivative scaling. This is a documented finite tuning grid, not a claim of globally optimal tuning. The held-out joint trajectory and separate Cartesian circle are not used in that tuning.

## 7. Numerical settings and reproducibility

The saved configuration records MATLAB release, solver, controller sample time, random seed, robot source revision, payload assumptions, gain values, and scenario parameters. Installed products and feature-license checks are recorded separately in the environment log. The fixed-step Simulink solver is `ode3` with 5 ms integration and a 10 ms controller/sensor interval. Sensitivity halves integration to 2.5 ms while retaining sampling and seed. Noise is generated reproducibly from seed 731. The experiment runner saves raw time histories in MAT and CSV and a summary CSV. Figures and the arm video are regenerated from those saved files. Separate local MATLAB processes may own disjoint scenarios for faster execution; the default reproduction entry point is serial. A clean-session run and seeded replay are recorded in `results/data/final_verification.json`.

The saved verification record covers robot validation, Simulink model build/open/update/simulation, finite-value and joint-limit checks, torque saturation and anti-windup checks, controller isolation from true mass, and solver-step sensitivity. Detailed outcomes and command logs are in `results/data/verification.json`, the sensitivity CSVs, `PROGRESS.md`, and `results/logs/`. The clean-session seeded replay is recorded in `results/data/final_verification.json` and matched the saved noisy case exactly.

## 8. Metrics

For each joint, tracking RMSE is

\[
RMSE_i=\sqrt{\frac{1}{T}\int_0^T(q_i-q_{r,i})^2dt}.
\]

The report also uses maximum absolute joint error, Cartesian position RMSE, rotation-geodesic orientation RMSE, peak applied torque, per-joint and any-joint saturation fraction, and disturbance recovery time. Recovery is the first time after the configured disturbance ends that the maximum absolute joint error remains below the configured threshold continuously for the configured hold interval. If it never occurs in the saved run, the metric is `NaN`.

Control effort is reported as the integral of squared applied torque,

\[
J_{\tau^2}=\int_0^T\tau_{act}^T\tau_{act}\,dt,
\]

not as energy. Payload estimator error is evaluated offline against plant truth and includes time-history RMSE, final 10% tail-average error, and the first time after which the estimate remains inside the configured tolerance for the rest of the run. If the estimate leaves the tolerance later, convergence time is `NaN`. This truth comparison is performed after simulation; it is not available to the estimator.

## 9. Results

The primary experiment runner saved all 40 controller/scenario runs. The verification record reports finite logged values, observed saturation, controller isolation from the plant's true payload mass, and status `PASS_WITH_INFEASIBLE_RUNS`. The canonical feasibility summary marks a run `INFEASIBLE` if any of three screening conditions is met: any joint position crosses its xArm6 URDF position bounds, any joint speed exceeds the vendor description's 3.14 rad/s source-speed limit, or the peak absolute joint tracking error reaches 2 rad. The 2 rad criterion is a gross-tracking-error guard, not a formal stability test. Separately, all logged state/torque/estimate signals are checked for finite values, torque is checked against the configured study saturation bounds, and the estimate is checked against its mass projection and update-rate bounds; these are verification assertions, not the three status criteria. This is simulation screening, not a hardware-safety assessment. Feasibility and tracking-error summaries are in [the generated results analysis](results_analysis.md), which is built from saved CSV data; raw histories, verification, solver sensitivity, and failure sensitivity are in `results/data/`.

### Held-out payload tracking

On the feasible held-out 2 kg case, nominal computed torque had mean joint RMSE 0.0526956 rad; estimated-payload computed torque had 0.00902779 rad, an 82.87% reduction. The adaptive controller's Cartesian position RMSE on this case was 3.605 mm. Both rows remained within the recorded position and speed constraints, with no actuator saturation. In the nominal no-payload case, the adaptive controller was slightly worse than nominal CTC: 3.0962e-5 versus 3.0403e-5 rad joint RMSE. The result therefore supports a payload-dependent benefit for this tested case, not a universal ranking.

For the separate feasible 25 mm Cartesian-circle scenario, estimated-payload CTC achieved 3.766 mm Cartesian position RMSE versus 17.273 mm for nominal CTC (78.20% lower); the IK circle is a separate evaluation path and the RMSE should not be conflated with joint_v2 results. With a true 2 kg payload and a controller nominal payload of 1 kg, adaptive joint RMSE was 0.0008780 rad versus 0.0080473 rad for nominal CTC. Under the configured 5% plant mass/inertia and 15% friction mismatch, the adaptive final mass estimate remained biased by 0.12331 kg; payload estimation did not remove all model-mismatch error.

### Constraint failures and estimation

The held-out 4 kg adaptive case converged to a final mass error of 0.00335 kg, with sustained convergence at 2.38 s, but reached 7.1425 rad/s and exceeded the 3.14 rad/s source speed limit for 21 logged samples. It is infeasible; its joint and Cartesian errors are mathematical extrapolations outside the documented joint domain and are not a valid tracking comparison. All four reduced-torque runs exceeded joint-position bounds: 37 samples for PID, 35 for gravity PID, 102 for nominal CTC, and 104 for adaptive CTC. The two computed-torque runs also exceeded the source speed limit. The model has no hard-stop contact or velocity governor, so these outcomes diagnose the controller/trajectory under the unconstrained mathematical plant; they do not simulate physical behavior beyond robot limits. Half-step failure sensitivity confirmed these classifications persisted.

In the explicit anti-windup diagnostic, peak PID integral norm was 1.27967 with anti-windup and 4.56012 without it under the same saturation check. This is a controller-state diagnostic, not a closed-loop performance claim. The estimator uses no plant-truth mass input; verification reports a payload-affine torque residual of 3.55e-15 N m and confirms truth isolation. Disturbance and noise comparisons, mass-estimation traces, recovery definitions, peak torque, saturation, and integral squared torque are itemized in [results_analysis.md](results_analysis.md).

### Numerical sensitivity and verification status

The solver sensitivity check compared `ode3` integration steps of 5 ms and 2.5 ms while retaining the 10 ms controller/sample interval. Across the four controllers, relative joint-RMSE change was at most 2.016e-6 (fraction), and maximum joint-path difference was 8.713e-6 rad. The four saved infeasible-case sensitivity checks (4 kg adaptive and reduced-torque PID, CTC, adaptive CTC) retained their failure classifications at the finer step. The primary verification record reports 40 runs, finite values, saturation observed, and no controller access to ground-truth mass. The clean-session seeded replay completed with maximum difference zero, and all figures/video were regenerated from saved data. The final verification record is [results/data/final_verification.json](../results/data/final_verification.json).

All figures and tables should be read as fixed-seed simulation evidence, not statistical robustness results. No formal adaptive stability proof is claimed, and no hardware performance or safety conclusion follows from this study.

## 10. Limitations

- Results describe the imported URDF dynamics and configured simulation assumptions, not measured hardware behavior.
- Actuator torque limits, friction, noise, estimator tuning, payload center/inertia, and any mass/inertia scale factors must be labeled with their actual provenance.
- Rigid-body simulation omits motor current loops, gearbox elasticity/backlash, structural flexibility, thermal limits, and unmodeled contact unless those are added explicitly.
- The payload model assumes a known attachment transform, fixed center of mass, and inertia proportional to mass. A real unknown object's center and rotational inertia may violate that model.
- Acceleration inferred by differentiating noisy velocity can bias the estimator. Torque and encoder filtering introduce delay.
- Saturation prevents exact computed-torque cancellation. The projected estimator is not a formal stability or convergence proof.
- A Cartesian circle is only a kinematic demonstration. Workspace, joint limits, Jacobian conditioning, and torque feasibility need to be reported for its selected radius and configuration.
- Numerical completion does not establish hardware safety or physical feasibility. Under the three screening criteria stated in Section 9, five controller/scenario runs are infeasible: the held-out 4 kg payload-adaptive run exceeds the xArm6 source speed limit, and all four reduced-torque runs exceed joint-position bounds; the computed-torque modes also exceed speed limits, and the reduced-torque adaptive CTC also crosses the 2 rad peak-error guard. Their joint and Cartesian RMSE values are mathematical extrapolations outside the documented joint domain where position bounds are crossed, not validated robot behavior. The model has no hard-stop contact or velocity governor, so those trajectories are retained as failure diagnostics only and excluded from feasible tracking comparisons. The held-out 4 kg controller is not retuned.
- A pickup/release with instantaneous mass change omits contact and grasp impact unless stationary dwell and impact dynamics are modeled.

## 11. References

1. UFACTORY, official xArm ROS description package and model files. Source revision, license, direct repository URL, and accessed commit are recorded in `sources_and_licenses.md`.
2. MathWorks, *Robotics System Toolbox*, `rigidBodyTree`, `inverseDynamics`, `forwardDynamics`, `massMatrix`, `inverseKinematics`, and `geometricJacobian` documentation for the installed MATLAB release: [R2026a documentation](https://www.mathworks.com/help/releases/R2026a/robotics/).
3. MathWorks, *Simulink*, Level-2 MATLAB S-Function and fixed-step solver documentation for R2026a: [R2026a Simulink documentation](https://www.mathworks.com/help/releases/R2026a/simulink/).
4. M. W. Spong, S. Hutchinson, and M. Vidyasagar, *Robot Modeling and Control*, Wiley, 2006.
5. B. Siciliano, L. Sciavicco, L. Villani, and G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009.
6. L. Ljung, *System Identification: Theory for the User*, 2nd ed., Prentice Hall, 1999 (least-squares estimation background).

## Appendix A. Reproduction entry point

From a clean MATLAB R2026a session with the extracted top-level project folder as Current Folder, run `run('run_project.m')`. This entry point invokes `run_all_experiments`, which sets up and validates the robot, rebuilds and simulates `models/six_dof_control.slx`, saves raw and summary data under `results/data/`, and generates figures under `results/figures/`. See `README.md` for toolbox requirements. Verify outputs against `PROGRESS.md` and the saved logs; an existing file alone does not prove a successful run.
