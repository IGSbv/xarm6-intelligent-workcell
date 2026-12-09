# Acceptance criteria by module (all tested by `ext/tests/ext_run_tests.m`)

| Module | Acceptance criterion | Test | Runtime executed |
|---|---|---|---|
| Model/FK | six revolute joints, limits equal MATLAB `joint_coordinates.csv`; home FK equals MATLAB `getTransform` to <1e-9 | CORE-01/02 | Octave |
| Dynamics | SPD/symmetric M, gravity equals potential gradient, forward/inverse consistent, mass-affine, energy conserved, residual vs recorded Simulink traces <5e-3 N·m at 0/2/4 kg | CORE-04..07 | Octave |
| IK | >=95 % of poses reachable by construction solved from far seeds; limits respected; far target rejected; continuous along a line; wrist singularity flagged | IK-01..04 | Octave |
| Collision | covers contain every mesh sample; clearance exact on analytic cases; edge checker has zero false-safe vs 2 mrad dense sampling; table/ground/self detected | COL-01..04 | Octave |
| Planning | free plan meets velocity/acceleration limits; blocked path gives a detour with clearance; unreachable/in-collision/overloaded goals rejected; deterministic | PLAN-01..05 | Octave |
| Trajectory | analytic derivatives equal numeric; braking ends at rest within the deceleration limit | TRAJ-01 | Octave |
| Closed loop | unmodified research CTC tracks with joint RMSE <1e-3 rad and no collision; obstacle event gives brake, replan, resume without collision; estimate converges within 0.1 kg + 5 % | SIM-01..03 | Octave (surrogate plant) |
| Simulink workcell, viewer, probe | FK/dynamics vs real rigidBodyTree, plant mass-affinity, headless Cartesian runs for three controllers | `ext/tests/matlab/verify_workcell.m` | **Executed in MATLAB R2026a Update 5: 5 PASS, 2 FAIL** (see `VERIFICATION_STATUS.md`; interactive Dashboard/3-D view not covered) |
