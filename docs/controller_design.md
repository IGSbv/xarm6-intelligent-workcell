# Controller and payload-estimator design

All signals use SI units and column vectors. Each call controls six revolute arm joints. Modes 1–4 use the same plant, reference, sample time and native Simulink torque saturation. `control_output` returns the unsaturated request. The model feeds the applied (saturated) actuator torque back to `control_update` one sample later, avoiding an algebraic loop.

## Tracking laws

Let (e=q_r-q). PID uses six independent loops:

\[
\tau_{PID}=K_{p,p}e+K_{i,p}\xi+K_{d,p}(\dot q_r-\dot q_f),
\quad \dot\xi=e.
\]

The measured velocity (\dot q_f) is low-pass filtered using the current sample in the controller output; that exact filter update is committed to state once per controller tick. This avoids adding an extra discrete delay to derivative feedback. Mode 2 adds static gravity from the nominal model, including the explicitly selected nominal payload: (\tau=\tau_{PID}+g_n(q)). It does not use the plant's true payload.

For modes 3 and 4, computed torque forms the virtual acceleration with the standard PD tracking law and no integral acceleration state:

\[
a=\ddot q_r+K_{d,c}(\dot q_r-\dot q)+K_{p,c}e.
\]

Mode 3 requests (ID(q,\dot q,a;m_n)+\tau_f(\dot q)), using the fixed nominal payload (m_n). Mode 4 uses the bounded estimated mass (\hat m) in that same nominal rigid-body model. For a zero-payload model (B) and unit-mass attachment model (U), the evaluated torque is (ID_B+\hat m(ID_U-ID_B)+\tau_f). This interpolation is exact in mass when the attachment transform, center of mass, and per-unit rotational inertia remain fixed. Neither controller receives ground-truth payload mass.

Here `inverseDynamics` returns the rigid-body torque (M(q)\ddot q+C(q,\dot q)\dot q+g(q)). The smooth friction approximation is (\tau_f=b\dot q+f_c\tanh(\dot q/0.02)), using documented simulation coefficients rather than a claim about a manufacturer's identified friction. The plant may independently use perturbed friction values.

## Saturation and anti-windup

PID uses discrete back-calculation anti-windup. Let (\Delta\tau=\tau_{applied,k-1}-\tau_{raw,k-1}). State stores the previous raw request, so both terms refer to the same sample despite the one-sample Unit Delay on applied actuator torque. Its correction is (\dot\xi=e_k+K_{aw}\Delta\tau/K_{i,p}) joint by joint where the integral gain is nonzero. Computed torque has no integral state and therefore no computed-torque integral anti-windup path. The model logs both requested and applied torque so saturation can be checked.

## Payload estimation

The estimated quantity is one scalar payload mass. The tool attachment transform and center of mass are fixed and known. Payload rotational inertia is parameterized per kilogram as a compact rigid-body shape about the same center; thus all payload inertia components scale linearly with mass. Estimator inputs are measured joint position, measured velocity, measured actuator torque, the filtered finite-difference acceleration, nominal robot models, nominal friction coefficients, and configured sensor/filter constants. The estimator has no interface to the plant's true payload setting.

For filtered measured data, the regressor uses midpoint pose/velocity over the latest sample interval and the low-pass acceleration estimate; this aligns it with the previous-sample torque measurement. Define

\[
y=\tau_{meas}-ID_B(q_m,\dot q_m,\widehat{\ddot q})-\tau_f(\dot q_m),\qquad
\phi=ID_U(q_m,\dot q_m,\widehat{\ddot q})-ID_B(q_m,\dot q_m,\widehat{\ddot q}).
\]

Then (y\simeq\phi m+\epsilon). A first-order low-pass filter is applied separately to (y) and (\phi) before an excitation-gated scalar recursive least-squares step:

\[
P^- = \min(P_{max},P/\lambda),\quad
K=P^-\phi_f/(R+P^-\phi_f^T\phi_f),\quad
\hat m^+=\Pi_{[m_{min},m_{max}]}(\hat m+K^T(y_f-\phi_f\hat m)),
\]

with (P^+=\max(P_{min},(1-K^T\phi_f)P^-)). The update is frozen until the configured filter warm-up time has elapsed and (\|\phi_f\|\) exceeds the configured threshold. Projection enforces the physical payload interval. This is a parameter estimator used inside a computed-torque law; it is not, by itself, a formal adaptive-stability result.

An online implementation needs torque and acceleration measurements. Anti-windup uses the exact simulated actuator signal. The estimator may use that signal plus configured torque sensor noise. Acceleration comes from the measured velocity difference, filtered in discrete time. It uses midpoint pose and velocity with that acceleration estimate to align the regressor with the previous-sample torque measurement. This is a simulation sensor assumption, not a hardware sensor specification.

The RLS estimate is sensitive to errors in both the measured torque residual and the regressor. Encoder noise enters the velocity and acceleration estimates and therefore the regressor itself, so this is an errors-in-variables problem; low-pass filters reduce high-frequency noise but do not remove the resulting bias or colored-noise correlation. The scalar RLS weighting is a practical noise scale, not a formal covariance model after filtering. Unmodeled friction, link-parameter mismatch, torque bias, compliance, or an external disturbance torque can also appear as payload torque and bias the estimate. In particular, the bounded disturbance pulse is not provided to the estimator, so its transient may perturb the mass estimate. Joint velocity and torque noise are enabled in the noisy evaluation case. No convergence claim is made when the trajectory lacks excitation. Metrics include an offline planned-trajectory regressor squared integral and RMS to check scalar observability; these are not the internal filtered measurement regressor or a statistical covariance. The saved mass history and convergence checks show actual estimator behavior.

In this implementation, the proposed RLS mass is first projected to the configured physical interval and then rate-limited relative to its previous value to (± maxMassRate*Ts), with a default of 2 kg/s. When this rate cap clips a proposal, covariance is held at its predicted value instead of being reduced as if the full RLS correction had been applied; otherwise the standard covariance update is used. The bounded, rate-limited estimate is both logged and used for adaptive computed-torque compensation. The project default for `cfg.estimator.maxMassRate` is 2 kg/s; the controller function uses the same fallback when the field is absent.

## Function interface and state layout

`initial_controller_state(q0,cfg)` returns a numeric 45x1 vector. `control_output(mode,q,dq,ref,state,nom,cfg)` returns the raw 6x1 torque. `control_update(mode,qMeasured,dqMeasured,tauApplied,ref,state,nom,cfg,tauSensor)` returns the next state and diagnostics; the final sensor-torque argument is optional and defaults to `tauApplied`. `nom.base` and `nom.unit` are `rigidBodyTree` objects with zero and one kilogram respectively at the known tool attachment.

The state stores the PID error integral (1:6), previous velocity (7:12), filtered acceleration estimate (13:18), filtered velocity (19:24), bounded rate-limited mass estimate (25), scalar RLS covariance (26), filtered residual (27:32), filtered regressor (33:38), estimator warm-up clock (39), and previous unsaturated torque request (40:45). The estimator is updated only in mode 4; the other controllers retain the initial estimate state for common logging. Function defaults are initial covariance 25 kg², forgetting factor 0.995, measurement variance 0.04 (N·m)², covariance bounds 1e-8 to 1e4, excitation threshold 1e-5 N·m/kg, filter warm-up 0.25 s, and maximum mass rate 2 kg/s; project configuration values override those defaults.

Run `verify_controller_math(cfg,nom)` to check torque-regressor affine dependence on the attached mass over a representative configuration, nonzero stacked payload sensitivity, PID anti-windup saturation response, and the rate-limited mass step. The end-to-end robot and Simulink checks remain in the project validation runner.
