# Results analysis

This report is generated only from saved aggregate/per-case metric CSVs and, when present, robot_validation.json. It contains no simulated or manually entered performance values.

**Run status:** 40 saved controller/scenario rows across 10 scenarios; expected 40 rows across 10 scenarios. **Complete**.

**Canonical feasibility summary:** 35 of 40 controller/scenario runs are feasible; 5 are infeasible. Position-limit and speed-limit violations are reported separately below.

The adaptive comparison below is against nominal computed torque (CTC). Relative change is `(adaptive − nominal CTC) / nominal CTC × 100%`; a negative value indicates a smaller error. The runner marks a run `INFEASIBLE` if any joint position crosses its source bound, any speed exceeds 3.14 rad/s, or peak absolute joint error reaches 2 rad. The 2 rad criterion is a gross-tracking-error screening guard, not a stability test. A run violating these simulation criteria is not thereby classified for hardware safety. Where position bounds are crossed, its RMSE is an extrapolation outside the documented joint domain and is excluded from valid tracking comparisons. The plant has no hard-stop contact or velocity governor to make such extrapolated motion physical. Numerical execution success and the simulation feasibility screen are separate outcomes. Finite signals, torque clipping, and estimator projection/rate checks are separate verification assertions and do not define the canonical feasibility status.

## Adaptive computed torque versus nominal CTC

| Scenario | Feasibility | Position violations CTC → adaptive | Joint RMSE: CTC | Joint RMSE: adaptive | Change (%) | Cartesian RMSE: CTC (m) | Cartesian RMSE: adaptive (m) | Change (%) | Peak actual speed CTC → adaptive (rad/s) | Speed violation samples CTC → adaptive | Adaptive estimate RMSE (kg) | Final mass error (kg) | Convergence (s) | Regressor RMS (N m/kg) | Saturation fraction: CTC → adaptive |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `nominal_no_payload` | feasible | 0 → 0 | 3.0403e-05 | 3.0962e-05 | 1.837 | 6.1482e-06 | 6.4571e-06 | 5.024 | 0.24834 → 0.24842 | 0 → 0 | 0.00028138 | 2.5719e-05 | 0 | 5.4738 | 0 → 0 |
| `payload_0p5kg` | feasible | 0 → 0 | 0.016288 | 0.0023572 | -85.53 | 0.005288 | 0.00096858 | -81.68 | 0.50938 → 0.50938 | 0 → 0 | 0.099312 | 3.3378e-05 | 0.63 | 5.4738 | 0 → 0 |
| `payload_2kg` | feasible | 0 → 0 | 0.052696 | 0.0090278 | -82.87 | 0.01781 | 0.0036046 | -79.76 | 1.3598 → 1.3598 | 0 → 0 | 0.49104 | 4.904e-05 | 1.38 | 5.4738 | 0 → 0 |
| `payload_4kg` | INFEASIBLE | 0 → 0 | 0.081901 | 0.11266 | n/a (constraint infeasible) | 0.029718 | 0.021911 | n/a (constraint infeasible) | 1.9004 → 7.1425 | 0 → 21 | 1.187 | 0.003348 | 2.38 | 5.4738 | 0.01 → 0.25417 |
| `wrong_nominal_payload` | feasible | 0 → 0 | 0.0080473 | 0.000878 | -89.09 | 0.0031334 | 0.00062954 | -79.91 | 0.23631 → 0.24812 | 0 → 0 | 0.21539 | 1.8746e-05 | 0.88 | 5.4738 | 0 → 0 |
| `disturbance_pulse` | feasible | 0 → 0 | 0.054178 | 0.013019 | -75.97 | 0.017813 | 0.0036245 | -79.65 | 1.3944 → 1.7013 | 0 → 0 | 0.49104 | 0.0010002 | 1.38 | 5.4738 | 0 → 0 |
| `reduced_torque_limits` | INFEASIBLE | 102 → 104 | 0.32746 | 0.31764 | n/a (constraint infeasible) | 0.13392 | 0.13694 | n/a (constraint infeasible) | 9.522 → 10.406 | 248 → 143 | 0.49212 | 0.021764 | 10.74 | 5.4738 | 0.59875 → 0.60708 |
| `noisy_sensors` | feasible | 0 → 0 | 0.052698 | 0.0090279 | -82.87 | 0.01781 | 0.003602 | -79.78 | 1.3544 → 1.3544 | 0 → 0 | 0.49104 | 0.00069073 | 1.38 | 5.4738 | 0 → 0 |
| `plant_parameter_mismatch` | feasible | 0 → 0 | 0.052599 | 0.0094448 | -82.04 | 0.018202 | 0.0037006 | -79.67 | 1.3495 → 1.3495 | 0 → 0 | 0.50529 | 0.12331 | — | 5.4738 | 0 → 0 |
| `cartesian_circle` | feasible | 0 → 0 | 0.038786 | 0.009047 | -76.67 | 0.017273 | 0.0037657 | -78.2 | 1.3676 → 1.3676 | 0 → 0 | 0.49104 | 1.3294e-06 | 1.38 | 5.5458 | 0 → 0 |

A missing value means the CSV field is absent or the metric was not defined for that run (for example, recovery time outside an active disturbance case). In infeasible pairs, percent changes are deliberately withheld: the raw RMSEs do not establish feasible tracking quality. Any position-bound or source-speed violation, or a peak tracking error at or above 2 rad, triggers the documented simulation screening failure even if the numerical simulation completed.

## Measured rows by scenario

### `nominal_no_payload`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.012114 | 0.011454 | 0.080624 | 14.987 | 0 | 2340.5 | — | — | — | — | — | FEASIBLE | 0 | 1.0499 | 0 |
| PID_gravity | 0.0012227 | 0.00039477 | 0.010284 | 12.948 | 0 | 2346.1 | — | — | — | — | — | FEASIBLE | 0 | 0.24975 | 0 |
| Computed_torque | 3.0403e-05 | 6.1482e-06 | 0.00039202 | 12.948 | 0 | 2346.4 | — | — | — | — | — | FEASIBLE | 0 | 0.24834 | 0 |
| Estimated_payload_CTC | 3.0962e-05 | 6.4571e-06 | 0.00039425 | 12.948 | 0 | 2346.4 | — | 0.00028138 | 2.5719e-05 | 2.5719e-05 | 0 | FEASIBLE | 0 | 0.24842 | 0 |

### `payload_0p5kg`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.014186 | 0.01393 | 0.12775 | 18.433 | 0 | 3304.2 | — | — | — | — | — | FEASIBLE | 0 | 1.3729 | 0 |
| PID_gravity | 0.0044336 | 0.0029239 | 0.038647 | 15.438 | 0 | 3321.2 | — | — | — | — | — | FEASIBLE | 0 | 0.37326 | 0 |
| Computed_torque | 0.016288 | 0.005288 | 0.08491 | 15.409 | 0 | 3303 | — | — | — | — | — | FEASIBLE | 0 | 0.50938 | 0 |
| Estimated_payload_CTC | 0.0023572 | 0.00096858 | 0.049886 | 15.442 | 0 | 3323.6 | — | 0.099312 | 0.50003 | 3.3378e-05 | 0.63 | FEASIBLE | 0 | 0.50938 | 0 |

### `payload_2kg`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.023168 | 0.021492 | 0.23575 | 27.627 | 0 | 7200.6 | — | — | — | — | — | FEASIBLE | 0 | 1.761 | 0 |
| PID_gravity | 0.014676 | 0.011572 | 0.15127 | 24.306 | 0 | 7275.6 | — | — | — | — | — | FEASIBLE | 0 | 0.99053 | 0 |
| Computed_torque | 0.052696 | 0.01781 | 0.2768 | 22.562 | 0 | 6964.7 | — | — | — | — | — | FEASIBLE | 0 | 1.3598 | 0 |
| Estimated_payload_CTC | 0.0090278 | 0.0036046 | 0.18958 | 22.986 | 0 | 7319.3 | — | 0.49104 | 2 | 4.904e-05 | 1.38 | FEASIBLE | 0 | 1.3598 | 0 |

### `payload_4kg`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.03959 | 0.043029 | 0.26014 | 32 | 0.14917 | 14049 | — | — | — | — | — | FEASIBLE | 0 | 1.9021 | 0 |
| PID_gravity | 0.032123 | 0.033429 | 0.22773 | 32 | 0.15583 | 14309 | — | — | — | — | — | FEASIBLE | 0 | 1.3507 | 0 |
| Computed_torque | 0.081901 | 0.029718 | 0.42019 | 32 | 0.01 | 13505 | — | — | — | — | — | FEASIBLE | 0 | 1.9004 | 0 |
| Estimated_payload_CTC | 0.11266 | 0.021911 | 1.1336 | 36.373 | 0.25417 | 15031 | — | 1.187 | 3.9967 | 0.003348 | 2.38 | INFEASIBLE | 0 | 7.1425 | 21 |

### `wrong_nominal_payload`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.023168 | 0.021492 | 0.23575 | 27.627 | 0 | 7200.6 | — | — | — | — | — | FEASIBLE | 0 | 1.761 | 0 |
| PID_gravity | 0.0081867 | 0.0059063 | 0.083908 | 22.941 | 0 | 7303.3 | — | — | — | — | — | FEASIBLE | 0 | 0.53078 | 0 |
| Computed_torque | 0.0080473 | 0.0031334 | 0.04001 | 22.915 | 0 | 7286.4 | — | — | — | — | — | FEASIBLE | 0 | 0.23631 | 0 |
| Estimated_payload_CTC | 0.000878 | 0.00062954 | 0.015488 | 22.986 | 0 | 7334.4 | — | 0.21539 | 2 | 1.8746e-05 | 0.88 | FEASIBLE | 0 | 0.24812 | 0 |

### `disturbance_pulse`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.024443 | 0.021494 | 0.23575 | 27.627 | 0 | 7199.3 | 4.85 | — | — | — | — | FEASIBLE | 0 | 1.761 | 0 |
| PID_gravity | 0.016591 | 0.011592 | 0.15127 | 24.306 | 0 | 7274.4 | 1.49 | — | — | — | — | FEASIBLE | 0 | 1.5355 | 0 |
| Computed_torque | 0.054178 | 0.017813 | 0.32759 | 22.898 | 0 | 6961.9 | — | — | — | — | — | FEASIBLE | 0 | 1.3944 | 0 |
| Estimated_payload_CTC | 0.013019 | 0.0036245 | 0.18958 | 23.233 | 0 | 7317.6 | 0.1 | 0.49104 | 2.001 | 0.0010002 | 1.38 | FEASIBLE | 0 | 1.7013 | 0 |

### `reduced_torque_limits`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.070441 | 0.15345 | 0.9689 | 20 | 0.34708 | 5381.4 | — | — | — | — | — | INFEASIBLE | 37 | 1.9482 | 0 |
| PID_gravity | 0.065814 | 0.14774 | 0.9658 | 20 | 0.36292 | 5571 | — | — | — | — | — | INFEASIBLE | 35 | 1.9715 | 0 |
| Computed_torque | 0.32746 | 0.13392 | 1.5346 | 20 | 0.59875 | 6089.6 | — | — | — | — | — | INFEASIBLE | 102 | 9.522 | 248 |
| Estimated_payload_CTC | 0.31764 | 0.13694 | 2.0376 | 20 | 0.60708 | 6340 | 2.5 | 0.49212 | 2.0218 | 0.021764 | 10.74 | INFEASIBLE | 104 | 10.406 | 143 |

### `noisy_sensors`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.023169 | 0.02149 | 0.23587 | 27.708 | 0 | 7200.8 | — | — | — | — | — | FEASIBLE | 0 | 1.766 | 0 |
| PID_gravity | 0.014678 | 0.011571 | 0.15139 | 24.385 | 0 | 7275.7 | — | — | — | — | — | FEASIBLE | 0 | 0.98911 | 0 |
| Computed_torque | 0.052698 | 0.01781 | 0.27689 | 22.715 | 0 | 6965 | — | — | — | — | — | FEASIBLE | 0 | 1.3544 | 0 |
| Estimated_payload_CTC | 0.0090279 | 0.003602 | 0.1896 | 23.858 | 0 | 7320.5 | — | 0.49104 | 1.9993 | 0.00069073 | 1.38 | FEASIBLE | 0 | 1.3544 | 0 |

### `plant_parameter_mismatch`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.023715 | 0.021999 | 0.23877 | 28.403 | 0 | 7609.5 | — | — | — | — | — | FEASIBLE | 0 | 1.7765 | 0 |
| PID_gravity | 0.015151 | 0.012048 | 0.15514 | 25.077 | 0 | 7687.5 | — | — | — | — | — | FEASIBLE | 0 | 1.015 | 0 |
| Computed_torque | 0.052599 | 0.018202 | 0.27437 | 23.231 | 0 | 7367.1 | — | — | — | — | — | FEASIBLE | 0 | 1.3495 | 0 |
| Estimated_payload_CTC | 0.0094448 | 0.0037006 | 0.18733 | 23.646 | 0 | 7738.9 | — | 0.50529 | 2.1233 | 0.12331 | — | FEASIBLE | 0 | 1.3495 | 0 |

### `cartesian_circle`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.017117 | 0.022141 | 0.2391 | 27.873 | 0 | 7182.1 | — | — | — | — | — | FEASIBLE | 0 | 1.7667 | 0 |
| PID_gravity | 0.0095212 | 0.011183 | 0.15433 | 24.555 | 0 | 7256.3 | — | — | — | — | — | FEASIBLE | 0 | 0.99498 | 0 |
| Computed_torque | 0.038786 | 0.017273 | 0.19297 | 22.749 | 0 | 6927.6 | — | — | — | — | — | FEASIBLE | 0 | 1.3676 | 0 |
| Estimated_payload_CTC | 0.009047 | 0.0037657 | 0.19297 | 22.749 | 0 | 7328 | — | 0.49104 | 2 | 1.3294e-06 | 1.38 | FEASIBLE | 0 | 1.3676 | 0 |

## Noise and plant-mismatch observations

- Sensor-noise scenario (`noisy_sensors`): joint RMSE CTC 0.052698 rad, adaptive 0.0090279 rad; adaptive estimate RMSE 0.49104 kg, final mass error 0.00069073 kg, saturation fraction 0. These observations apply to this configured run only.
- Plant-parameter mismatch scenario (`plant_parameter_mismatch`): joint RMSE CTC 0.052599 rad, adaptive 0.0094448 rad; adaptive estimate RMSE 0.50529 kg, final mass error 0.12331 kg, saturation fraction 0. These observations apply to this configured run only.

## Disturbance recovery and actuator constraints

### `disturbance_pulse`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.024443 | 0.021494 | 0.23575 | 27.627 | 0 | 7199.3 | 4.85 | — | — | — | — | FEASIBLE | 0 | 1.761 | 0 |
| PID_gravity | 0.016591 | 0.011592 | 0.15127 | 24.306 | 0 | 7274.4 | 1.49 | — | — | — | — | FEASIBLE | 0 | 1.5355 | 0 |
| Computed_torque | 0.054178 | 0.017813 | 0.32759 | 22.898 | 0 | 6961.9 | — | — | — | — | — | FEASIBLE | 0 | 1.3944 | 0 |
| Estimated_payload_CTC | 0.013019 | 0.0036245 | 0.18958 | 23.233 | 0 | 7317.6 | 0.1 | 0.49104 | 2.001 | 0.0010002 | 1.38 | FEASIBLE | 0 | 1.7013 | 0 |

### `reduced_torque_limits`

| Controller | Joint RMSE (rad) | Cartesian RMSE (m) | Max error (rad) | Peak torque (N m) | Saturation | ∫τ²dt (N²m²s) | Recovery (s) | Payload RMSE (kg) | Final mass (kg) | Final mass error (kg) | Convergence (s) | Feasibility | Position violations | Peak actual speed (rad/s) | Source speed exceedance |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| PID | 0.070441 | 0.15345 | 0.9689 | 20 | 0.34708 | 5381.4 | — | — | — | — | — | INFEASIBLE | 37 | 1.9482 | 0 |
| PID_gravity | 0.065814 | 0.14774 | 0.9658 | 20 | 0.36292 | 5571 | — | — | — | — | — | INFEASIBLE | 35 | 1.9715 | 0 |
| Computed_torque | 0.32746 | 0.13392 | 1.5346 | 20 | 0.59875 | 6089.6 | — | — | — | — | — | INFEASIBLE | 102 | 9.522 | 248 |
| Estimated_payload_CTC | 0.31764 | 0.13694 | 2.0376 | 20 | 0.60708 | 6340 | 2.5 | 0.49212 | 2.0218 | 0.021764 | 10.74 | INFEASIBLE | 104 | 10.406 | 143 |


## Robot-dynamics validation record

- MATLAB release: `26.1.0.3346908 (R2026a) Update 5`
- Seed: `731`
- Minimum sampled mass-matrix eigenvalue: `0.00013566025748261643`
- Mass-matrix symmetry error: `0`
- Inverse/forward-dynamics consistency error: `4.9404924595819466e-14`
- Potential-gradient gravity error: `7.0878707347787895e-09`
- Payload-affine torque error: `1.0658141036401503e-14`

## Solver-step sensitivity

The table reports the saved coarse and fine integration results. Controller and sensor sample times are interpreted from the experiment configuration; integration step is the sensitivity variable.

| Controller | Coarse joint RMSE (rad) | Fine joint RMSE (rad) | Maximum path difference (rad) |
|---|---:|---:|---:|
| PID | 0.023168 | 0.023168 | 8.713e-06 |
| PID_gravity | 0.014676 | 0.014676 | 7.8311e-07 |
| Computed_torque | 0.052696 | 0.052696 | 1.6531e-06 |
| Estimated_payload_CTC | 0.0090278 | 0.0090278 | 1.6531e-06 |

## Clean-session reproduction

Final verification status: **PASS_WITH_INFEASIBLE_RUNS**; execution and reproducibility: **PASS**.
Seeded replay maximum difference: `0`; comparison runs: `40`; seed: `731`.
The final record lists 16 regenerated figure files. The report is built from saved data; see [final_verification.json](../results/data/final_verification.json).

## Interpretation limits

- Joint RMSE and Cartesian RMSE are different measures; summarize both and avoid treating a smaller joint-space error as proof of better Cartesian performance.
- Integral squared torque is a control-effort measure, not mechanical energy.
- The payload estimator uses the configured torque/encoder-derived signals. Its convergence and any benefit are conditional on excitation, filtering, parameter assumptions, and torque saturation.
- These values describe the simulated model and test matrix, not physical xArm6 performance.
- Numerical solver-step sensitivity is summarized above only if results/data/solver_sensitivity.csv is present.
