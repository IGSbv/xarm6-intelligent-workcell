# Presentation outline (10–12 minutes)

1. **Problem and question (1 min)** — Explain why changing payload mass changes gravity and inertial torque. Ask how much the unknown payload changes tracking under the same actuator limits, and whether estimating one scalar mass helps.
2. **Robot and assumptions (1 min)** — Show the chosen six-revolute-joint robot, joint order, payload attachment frame, documented versus estimated physical parameters, and simulation-only actuator assumptions.
3. **Plant model (1 min)** — Present `M(q)q̈ + C(q,q̇)q̇ + g(q) + f(q̇) = τ + τ_d`; distinguish true plant payload from each controller's nominal model.
4. **Four controllers (2 min)** — Joint PID with anti-windup; PID plus nominal gravity; nominal computed torque; computed torque with bounded scalar payload estimate. State controller equations and identical saturation limits.
5. **Estimator and identifiability (1 min)** — Explain the unit-mass torque regressor, measured torque/filtered acceleration inputs, excitation condition, projection bounds, noise, and trajectories where mass is unidentifiable.
6. **Experiments (1 min)** — Show tuning versus held-out trajectory and the scenario matrix: nominal, fixed payload, nominal-mass mismatch, disturbance, saturation, sensor noise, and plant mismatch.
7. **Measured results (2 min)** — Present the saved results analysis. On the feasible held-out 2 kg case, adaptive CTC reduced joint RMSE from 0.05270 to 0.009028 rad (82.87%); on the separate 25 mm Cartesian circle, its position RMSE was 3.766 mm. State that no improvement appeared in the no-payload case, the 1 kg nominal/2 kg true mismatch estimate retained 0.12331 kg final bias, and the held-out 4 kg adaptive run was infeasible despite mass convergence. The canonical summary has 35 feasible and five infeasible runs. Solver halving changed RMSE by at most 2.016e-6 fraction and path by 8.713e-6 rad. Report that clean-session seeded replay passed with maximum difference zero and that plots/video were regenerated from saved data. Treat this as one-seed simulation evidence, not a statistical or hardware claim.
8. **Limits and conclusion (1 min)** — Separate numerical completion from physical feasibility and simulated evidence from hardware claims. Show the canonical feasibility summary: five of forty controller/scenario runs violate a source position or speed constraint. The 4 kg adaptive run exceeds 3.14 rad/s; all four reduced-torque runs exceed position bounds. Their errors are extrapolations beyond the modeled valid joint domain because hard-stop contact and a velocity governor are absent. Report mass convergence as an estimator result, not proof of feasible tracking. Note model/contact omissions, estimator assumptions, solver sensitivity, and cases where estimation did not converge.

## Suggested figures

- One frame from the arm animation and a labeled joint coordinate diagram.
- Joint error traces for every controller on the same disturbance/payload scenario.
- Estimated versus true payload mass for each adaptive case.
- Torque and saturation trace with the disturbance interval marked.
- One table of held-out metrics generated from saved results, with feasibility status and source-speed violations shown alongside RMSE.
