# Verification status

| Component | Status |
|---|---|
| Toolbox-free core, IK, collision, planner, task logic, surrogate simulator, 63-run matrix, figures, video | **Executed** in GNU Octave 8.4 (24 tests; results in `results/extension`). S3 was re-run with a corrected payload list, see `EXTENSION_REPORT.md` finding 5 |
| Agreement with research data | **Executed**: FK equals MATLAB home transform (5.6e-17); dynamics reproduce the recorded Simulink traces (<=4.4e-4 N·m) |
| `ext/tests/matlab/verify_workcell.m` in MATLAB R2026a Update 5 | **Executed by the author**: 5 PASS, 2 FAIL (`results/extension/matlab_verification.json`) |
| `models/xarm6_workcell.slx`, `ext/simulink/*` | **Built and simulated headless** (three controllers, 8 s Cartesian move). Interactive Dashboard, 3-D view and in-model obstacle events not separately verified |
| `ext/scripts/probe_capabilities.m` | **No output file present**: not shown to have run |
| Demo video | Rendered from Octave surrogate logs, not a Simulink recording |

The two MATLAB FAILs: (1) inverseDynamics vs the *physical* payload-inertia convention differs by 0.217 N·m. The research plant uses the as-implemented convention, which matches to 4e-14; the mismatch is the documented convention difference. (2) Nominal CTC with an unmodelled 1.5 kg payload misses the 10 mm TCP criterion (11 mm); the same controller family fails payload-mismatch cases in the Octave study.
