# Resumed release audit

The existing experiments were preserved. No tuning or forty-case plant matrix was repeated during this audit.

## Dataset and implementation provenance

The dataset has exactly ten scenarios × four controllers = **40 unique combinations**. Each per-case MAT record agrees with `all_runs.mat`, the final scenario configuration, and the metrics/feasibility tables. All use `heldout_joint_v2` (with the separately generated Cartesian path), 10 ms sampling, `ode3` at 5 ms, standard PD computed torque, and a projected 2 kg/s-bounded mass update. Final worker logs have forty unique `RUN` and forty matching `DONE` records, with no reused cases.

`audit_final_dataset` replayed the current controller functions on every recorded sample using the saved seeded sensor model and delayed applied torque. All torque requests, payload-estimate histories and reference signals matched **exactly**. The independently recomputed headline metrics differed from saved CSV values by at most `5.0e-16`. Current controller/model/robot hashes, per-case hashes and configuration hashes are recorded in `resume_dataset_audit.json` and `resume_controller_replay_audit.csv`.

The original runs did not stamp per-case source hashes. The release audit establishes behavioral correspondence to the final code, configuration/data consistency, and matching execution logs; it does not invent a historical cryptographic attestation. No affected case required a plant rerun.

## What “feasible” means here

At the recorded 10 ms samples, the saved status screen flags a case if any of these occur:

- Joint position outside its URDF interval, with `1e-6 rad` tolerance.
- Any actual joint speed above `3.14 + 1e-9 rad/s`, using the vendor ROS description's speed bound.
- Maximum absolute joint tracking error at least `2 rad`, a gross-error guard rather than a stability proof.

Separate checks confirm finite logged signals, exact per-joint torque clipping to the **assumed study bounds**, payload estimates in `[0,5] kg`, and the 2 kg/s mass-update cap. Reference design bounds are 1 rad/s and 2 rad/s²; these are not implemented as actual-motion governors. Hard-stop contact and a velocity governor are omitted. This is a simulation screen, **not hardware-safety validation**.

There are **35 feasible and five infeasible cases**. All forty have finite saved signals and applied torque within the configured bounds. Infeasible rows are retained as failure diagnostics:

| Scenario/controller | Position-violation samples | Speed-violation samples | Peak speed (rad/s) |
|---|---:|---:|---:|
| 4 kg / estimated-payload CTC | 0 | 21 | 7.14254 |
| Reduced torque / PID | 37 | 0 | 1.94825 |
| Reduced torque / gravity PID | 35 | 0 | 1.97147 |
| Reduced torque / nominal CTC | 102 | 248 | 9.52196 |
| Reduced torque / estimated-payload CTC | 104 | 143 | 10.40638 |

The last case also crosses the 2 rad guard. Violation counts overlap and must not be added as case counts. Results beyond the joint domain are mathematical extrapolations, not valid physical tracking performance. Estimation does not create actuator authority or ensure superiority.

## Directly recomputed results

The joint metric is the arithmetic mean of six time-integrated joint RMSE values. For the feasible 2 kg ideal-sensor case, nominal CTC gives `0.0526955638801922 rad` and estimated-payload CTC gives `0.00902779049701987 rad`, a reduction of **82.8680% (82.9%)**. The adaptive Cartesian circle gives `0.00376570504292147 m`, or **3.7657 mm (3.77 mm)**.

The controller receives only nominal zero/unit-payload dynamics, declared nominal mass, measured position/velocity, and delayed applied-torque sensing. Its configuration whitelist has no plant mass or evaluation truth. `trueMass` labels are created after simulation for evaluation. This is code/dataflow isolation, not an operating-system security sandbox.

## Packaging verification

The release ZIP has a single `6dof/` top-level folder and SHA-256 manifests. Packaging uses a curated allowlist for source/assets, the forty final cases, validation outputs, figures/video, selected labeled failure diagnostics, and required notices. Caches, temporary files, unrelated files, duplicate log captures and superseded raw matrices are excluded; the workspace originals remain preserved.

Run `py -3.12 scripts/verify_zip_extraction.py` to check the exact ZIP's CRC and manifest, extract it into a separate temporary directory, resolve all fourteen mesh references to eight included meshes, and run a representative MATLAB smoke simulation plus model-rebuild check. Its externally generated `results/data/package_smoke_validation.json` records the tested ZIP hash and observed outcome. Historical machine paths in saved metadata are not used for runtime resolution.
