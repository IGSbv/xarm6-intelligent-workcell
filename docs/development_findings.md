# Rejected development run: integral computed-torque saturation failure

## Status and disposition

The first full comparison used an integral term in computed-torque control (CTC). It is **rejected development data**, archived under `results/development_integral_ctc/`. Do not merge these values into the accepted controller comparison or use them as final evidence. The accepted results report is reset to pending until the revised controller matrix completes.

## What the development run exposed

The run revealed a useful failure mode at the 4 kg payload and reduced actuator limits. In the 4 kg case, the archived CTC baseline had mean joint RMSE 0.065404 rad and Cartesian position RMSE 0.021264 m. The integral computed-torque variant with online mass estimation had mean joint RMSE 0.207347 rad and Cartesian RMSE 0.035270 m. Its saturation fraction was 0.1025, compared with 0.011667 for nominal CTC, and its maximum joint error reached 1.2241 rad, compared with 0.3753 rad. The estimated mass ended near 3.9968 kg (0.003214 kg final error), yet tracking was worse while saturation occurred. Estimation convergence alone did not ensure that the actuator could deliver the requested compensation.

In the reduced-torque case, which used a 2 kg plant payload, archived joint RMSE was 0.439900 rad for nominal CTC and 0.471775 rad for estimated CTC (+7.25%). Cartesian RMSE was 0.24347 m and 0.23712 m respectively (−2.61%); saturation fractions were 0.25833 and 0.26083. The estimator's final mass error was 0.032696 kg and it did not meet the archived convergence criterion. These stress-run values are diagnostic, not accepted performance claims.

## Cause and correction

The review traced the severe 4 kg behavior to the virtual integral state inside the CTC law. Under payload mismatch and torque clipping, the integral state can request an infeasible virtual acceleration; changing the payload mass then rescales the inverse-dynamics torque associated with that state. Saturation and integral windup can therefore amplify the requested torque and tracking error, even when the mass estimate approaches the true mass. The development implementation also produced excessive joint speed in the stress cases, which violated the intended trajectory/actuator comparison assumptions.

The revised implementation removes the integral term from both CTC modes 3 and 4 and uses standard PD computed torque. The payload-mass RLS update is rate-bounded, and covariance updates freeze when the rate bound clips a requested change. PID integral anti-windup remains a separate feature for PID modes. The revised controller and estimator are being re-tuned across 0 kg and 1 kg training payloads before evaluation on held-out masses and trajectories.

## Evidence files

- Archived controller/scenario metrics: `results/development_integral_ctc/metrics_summary.csv` and per-case `*_metrics.csv` files.
- Archived raw traces: matching per-case `*_trace.csv` and MAT files in the same directory.
- Revised experiment outputs: pending in `results/data/`; they will be reported separately in `docs/results_analysis.md` after all checks pass.

The observations above describe why the earlier implementation was rejected. They do not establish performance of the revised standard-PD CTC or rate-bounded estimator.

## Final-study follow-up

The revised design was tuned at 0, 1 and 4 kg, then evaluated on a fresh joint trajectory and a separate Cartesian circle. Its forty-run dataset is in `results/data/`, with explicit feasibility classifications. The final PD design also has infeasible held-out 4 kg and severe reduced-torque outcomes. Thus the earlier source-review mechanism is not proof of a sole cause: saturation, actuator margin, and tuning generalization remain material limits. The final results and numerical checks in `docs/results_analysis.md` and `docs/measured_results.md` supersede the pending-status notes in this development history.
