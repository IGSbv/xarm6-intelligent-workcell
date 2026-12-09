# Measured MATLAB/Simulink results

Generated from `results/data/metrics_summary.csv` (40 held-out runs). Joint RMSE is the mean of six individual joint RMSEs. All controller and plant settings are saved per run.

35/40 cases meet the checked position/speed/tracking criteria; 5 are **INFEASIBLE** failure outcomes. Torque saturation is enforced; hard-stop contact and a velocity governor are omitted. Values beyond the joint domain are diagnostic mathematical extrapolations, not physically verified tracking.

| Scenario | Controller | Status | Joint RMSE (rad) | Cartesian RMSE (mm) | Max joint error (rad) | Saturation fraction | Final mass error (kg) |
|---|---|---|---:|---:|---:|---:|---:|
| nominal_no_payload | PID | FEASIBLE | 0.0121136 | 11.4537 | 0.0806243 | 0 | NaN |
| nominal_no_payload | PID_gravity | FEASIBLE | 0.00122266 | 0.39477 | 0.0102844 | 0 | NaN |
| nominal_no_payload | Computed_torque | FEASIBLE | 3.04035e-05 | 0.00614823 | 0.000392023 | 0 | NaN |
| nominal_no_payload | Estimated_payload_CTC | FEASIBLE | 3.0962e-05 | 0.00645714 | 0.000394251 | 0 | 2.5719e-05 |
| payload_0p5kg | PID | FEASIBLE | 0.0141863 | 13.9305 | 0.127752 | 0 | NaN |
| payload_0p5kg | PID_gravity | FEASIBLE | 0.00443363 | 2.92388 | 0.0386467 | 0 | NaN |
| payload_0p5kg | Computed_torque | FEASIBLE | 0.0162877 | 5.28798 | 0.0849099 | 0 | NaN |
| payload_0p5kg | Estimated_payload_CTC | FEASIBLE | 0.00235721 | 0.968585 | 0.0498859 | 0 | 3.33776e-05 |
| payload_2kg | PID | FEASIBLE | 0.0231676 | 21.4917 | 0.235752 | 0 | NaN |
| payload_2kg | PID_gravity | FEASIBLE | 0.0146765 | 11.5715 | 0.151273 | 0 | NaN |
| payload_2kg | Computed_torque | FEASIBLE | 0.0526956 | 17.81 | 0.2768 | 0 | NaN |
| payload_2kg | Estimated_payload_CTC | FEASIBLE | 0.00902779 | 3.60458 | 0.189584 | 0 | 4.90403e-05 |
| payload_4kg | PID | FEASIBLE | 0.0395903 | 43.0287 | 0.260136 | 0.14917 | NaN |
| payload_4kg | PID_gravity | FEASIBLE | 0.0321227 | 33.4286 | 0.227727 | 0.15583 | NaN |
| payload_4kg | Computed_torque | FEASIBLE | 0.0819013 | 29.7184 | 0.420188 | 0.01 | NaN |
| payload_4kg | Estimated_payload_CTC | INFEASIBLE | 0.112663 | 21.9114 | 1.13358 | 0.25417 | 0.00334796 |
| wrong_nominal_payload | PID | FEASIBLE | 0.0231676 | 21.4917 | 0.235752 | 0 | NaN |
| wrong_nominal_payload | PID_gravity | FEASIBLE | 0.00818674 | 5.90629 | 0.0839077 | 0 | NaN |
| wrong_nominal_payload | Computed_torque | FEASIBLE | 0.00804732 | 3.1334 | 0.0400104 | 0 | NaN |
| wrong_nominal_payload | Estimated_payload_CTC | FEASIBLE | 0.000878 | 0.629544 | 0.015488 | 0 | 1.87455e-05 |
| disturbance_pulse | PID | FEASIBLE | 0.0244428 | 21.4944 | 0.235752 | 0 | NaN |
| disturbance_pulse | PID_gravity | FEASIBLE | 0.0165909 | 11.5924 | 0.151273 | 0 | NaN |
| disturbance_pulse | Computed_torque | FEASIBLE | 0.0541784 | 17.8135 | 0.327592 | 0 | NaN |
| disturbance_pulse | Estimated_payload_CTC | FEASIBLE | 0.0130186 | 3.62447 | 0.189584 | 0 | 0.00100015 |
| reduced_torque_limits | PID | INFEASIBLE | 0.0704413 | 153.446 | 0.968896 | 0.34708 | NaN |
| reduced_torque_limits | PID_gravity | INFEASIBLE | 0.0658145 | 147.74 | 0.965803 | 0.36292 | NaN |
| reduced_torque_limits | Computed_torque | INFEASIBLE | 0.32746 | 133.918 | 1.53457 | 0.59875 | NaN |
| reduced_torque_limits | Estimated_payload_CTC | INFEASIBLE | 0.317638 | 136.939 | 2.03763 | 0.60708 | 0.0217642 |
| noisy_sensors | PID | FEASIBLE | 0.0231687 | 21.4902 | 0.235869 | 0 | NaN |
| noisy_sensors | PID_gravity | FEASIBLE | 0.0146784 | 11.5706 | 0.151388 | 0 | NaN |
| noisy_sensors | Computed_torque | FEASIBLE | 0.0526976 | 17.8098 | 0.276888 | 0 | NaN |
| noisy_sensors | Estimated_payload_CTC | FEASIBLE | 0.00902793 | 3.60201 | 0.189605 | 0 | 0.00069073 |
| plant_parameter_mismatch | PID | FEASIBLE | 0.0237147 | 21.9987 | 0.238765 | 0 | NaN |
| plant_parameter_mismatch | PID_gravity | FEASIBLE | 0.015151 | 12.048 | 0.15514 | 0 | NaN |
| plant_parameter_mismatch | Computed_torque | FEASIBLE | 0.0525994 | 18.2017 | 0.274373 | 0 | NaN |
| plant_parameter_mismatch | Estimated_payload_CTC | FEASIBLE | 0.00944476 | 3.70063 | 0.187326 | 0 | 0.123311 |
| cartesian_circle | PID | FEASIBLE | 0.0171168 | 22.141 | 0.239104 | 0 | NaN |
| cartesian_circle | PID_gravity | FEASIBLE | 0.00952122 | 11.1827 | 0.154331 | 0 | NaN |
| cartesian_circle | Computed_torque | FEASIBLE | 0.0387858 | 17.2729 | 0.192972 | 0 | NaN |
| cartesian_circle | Estimated_payload_CTC | FEASIBLE | 0.00904702 | 3.76571 | 0.192972 | 0 | 1.32942e-06 |

## Failure-case step refinement

| Scenario | Controller | Peak speed at 5 ms (rad/s) | Peak speed at 2.5 ms (rad/s) | Failure persists |
|---|---|---:|---:|---:|
| payload_4kg | Estimated_payload_CTC | 7.14254 | 7.14025 | 1 |
| reduced_torque_limits | PID | 1.94825 | 1.94821 | 1 |
| reduced_torque_limits | Computed_torque | 9.52196 | 9.52204 | 1 |
| reduced_torque_limits | Estimated_payload_CTC | 10.4064 | 10.4068 | 1 |

`NaN` mass metrics belong to controllers without an online mass estimator. Recovery is only evaluated for a nonzero disturbance and requires all six errors below 0.02 rad for 0.5 s. Payload convergence requires error below 0.025 kg through the remaining run for at least 0.5 s.

## Solver sensitivity

Same 10 ms controller/sensor sampling and seed; only the continuous solver integration step is halved.

| Controller | RMSE at coarse step | RMSE at fine step | Maximum path difference (rad) |
|---|---:|---:|---:|
| PID | 0.0231676 | 0.0231676 | 8.71298e-06 |
| PID_gravity | 0.0146765 | 0.0146765 | 7.83107e-07 |
| Computed_torque | 0.0526956 | 0.0526956 | 1.65311e-06 |
| Estimated_payload_CTC | 0.00902779 | 0.00902781 | 1.65311e-06 |

Squared torque integral is a control-effort index, not energy. Estimator confidence and convergence are conditional on the nominal model, torque/encoder sensor assumptions, payload attachment and excitation. See `results_analysis.md` and the technical report for interpretation and limitations.
