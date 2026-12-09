# Interactive Simulink jog mode

The live control model is a real-time-paced **simulation** of the six-axis xArm6, separate from the 40-case research comparison. It uses zero payload in both plant and controller and a nominal computed-torque PD law. The controller requests

```text
tau = inverseDynamics(q, dq, ddq_ref + Kd*(dq_ref - dq) + Kp*(q_ref - q)) + nominal_friction
```

The request passes through the model's actuator saturation before driving the simulated rigid-body plant. The visualization is a separate MATLAB figure updated from the Simulink plant state.

## Start

From a clean MATLAB session, set Current Folder to the extracted project root and run:

```matlab
run('start_live_control.m')
```

This opens `models/xarm6_live_control.slx`; press its Run button to start the infinite-duration simulation. The command rebuilds the model if it is missing. The desktop simulation requires MATLAB R2026a, Simulink, and Robotics System Toolbox. It uses normal simulation mode and MATLAB Level-2 S-functions.

## Controls and displays

- **J1–J6 sliders** set joint targets in degrees. The model converts commands to radians and clips them to the configured joint envelopes.
- **MOVE/HOLD switch** enables motion or decelerates the reference to a stop at its current braking point. HOLD is not an emergency stop.
- **MANUAL/HOME switch** selects the live slider targets or `cfg.q0`. HOME returns to the initial pose only when MOVE is enabled.
- The Simulink displays show actual joint angles, maximum tracking error, peak joint speed, torque saturation, and the constraint-stop state. Scopes show actual and commanded angles plus requested and applied torque.
- The separate MATLAB window shows the arm driven by the current simulated plant positions. Close it to free desktop resources; disable `cfg.interactive.visualize` in `interactive/live_config.m` to keep it closed on the next model build.

The command/reference loop updates at **50 Hz** (`Ts = 0.02 s`); the continuous plant uses fixed-step `ode3` at 0.01 s. Against a 0.005 s reference over 5 s, the 0.01 s plant differed by at most 7.5e-4 (state) and 6.0e-6 N·m (torque); `ode4` at 0.01 s differed by 1.3e-3 and 1.3e-5 N·m (`results/interactive/solver_comparison.json`). The 3-D MATLAB figure refreshes at **5 Hz**. The model requests a **1× pacing target** (one simulation second per wall-clock second). The final verification recorded about **0.70×** while running and about **0.79×** with the 3-D figure open, both measured after the first second; this is computation-limited desktop pacing, not a deterministic deadline. Startup, graphics, and computer load affect observed speed.

## Reference governor and bounds

`interactive/jog_reference_step.m` stores state as `state = [qref; dqref; ddqref]` (18-by-1, SI units) and advances one `cfg.Ts` interval. The desired velocity is

```text
v_des = sign(target - q) * min(v_max, sqrt(2*a_max*abs(target - q)), k_ref*abs(target - q))
```

The governor clips acceleration and velocity to configured limits and integrates position with trapezoidal integration. With MOVE off, the reference decelerates without a position discontinuity. Slider targets are clipped to the configured envelope; reference positions are only clipped at a joint envelope boundary to correct numerical overshoot. It does not snap or teleport to a target. `cfg.interactive.refK` is a positive speed-gain setting.

The live configuration sets a 0 kg payload, 0.35 rad/s reference speed, and 0.6 rad/s² reference acceleration. The constraint monitor stops simulation on nonfinite values, physical joint-limit crossing, speed above the vendor-description speed bound, or tracking error above the configured 0.5 rad limit. The study torque limits are assumed simulation bounds; they are not manufacturer-certified actuator ratings. These checks are simulation constraints, not hardware safety verification.

## Companion package contents

To open or rebuild the live model, retain these project-relative files and folders together:

- `start_live_control.m` and the required runtime files under `interactive/`.
- `models/xarm6_live_control.slx` and `interactive/build_live_model.m`.
- `config/project_config.m` and `scripts/load_project_robot.m`.
- `robot/processed/xarm6.urdf`, `robot/processed/xarm6_dynamics.urdf`, and every STL referenced by the visual URDF under `robot/meshes/`.
- `robot/original/LICENSE` and `sources_and_licenses.md` for the asset notices and provenance.

The model uses MATLAB's standard Simulink and Robotics System Toolbox functions; no physical robot driver or network package is needed. The project root can be relocated because the launcher resolves its location from its own file.

## Scope and limitations

This feature controls a simulated arm only. It has no physical xArm6 connection, hardware I/O driver, communications transport, emergency stop, collision detection, or safety-rated torque/velocity supervision. The zero-payload nominal controller is not the payload-adaptive estimator/controller evaluated in the research runs. The live simulation's torque saturation and limit checks do not establish hardware safety. Desktop pacing is soft real time and makes no deadline guarantee; there is no hard real-time target build here. Do not connect this model to physical equipment as-is.
