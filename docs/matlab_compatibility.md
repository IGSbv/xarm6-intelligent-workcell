# MATLAB release and execution architecture

The execution environment is Windows x64, MATLAB R2026a Update 5 (`26.1.0.3346908`). The project uses documented R2026a `rigidBodyTree` methods with `DataFormat='column'`, gravity explicitly set, and MATLAB simulation callbacks. Method availability is tested by execution, since `which('massMatrix')` without an object does not resolve class-dispatched methods.

Primary installed-release documentation checked on 2026-10-31:

- [inverseDynamics R2026a](https://www.mathworks.com/help/releases/R2026a/robotics/ref/rigidbodytree.inversedynamics.html): column-vector dynamic inputs; inverse dynamics for static and moving configurations.
- [Level-2 MATLAB S-functions R2026a](https://www.mathworks.com/help/releases/R2026a/simulink/sfg/writing-level-2-matlab-s-functions.html): continuous plant states in `ContStates`, sampled controller states in DWork, callbacks for Outputs/Update/Derivatives.
- [Level-2 MATLAB S-Function block R2026a](https://www.mathworks.com/help/releases/R2026a/simulink/slref/level2matlabsfunction.html): block `FunctionName`/`Parameters`; code generation requires an appropriate TLC implementation.
- [addVisual R2026a](https://www.mathworks.com/help/releases/R2026a/robotics/ref/rigidbody.addvisual.html): primitive sphere with transform/color for the explicitly assumed study payload in the replay. This visual does not define its dynamics.
- [massMatrix](https://www.mathworks.com/help/robotics/ref/rigidbodytree.massmatrix.html) and [rigidBodyTree](https://www.mathworks.com/help/robotics/ref/rigidbodytree.html): inertial ordering and dynamics conventions, cross-checked in installed MATLAB by the validation script.

The continuous plant calls `forwardDynamics` from a Level-2 MATLAB S-function. The sampled controller calls `inverseDynamics` and `massMatrix` in MATLAB, with native Simulink saturation and delayed applied-torque feedback. Reference, disturbance, continuous integration, sampling, and logging all execute inside the actual Simulink model. No unsupported assumption about MATLAB Function block code generation is made.

`results/logs/environment.txt` records installed products, license feature checks, relevant function locations, and actual block loading. License tests show availability at inspection time; the simulation run is the stronger evidence that required features execute. ROS/Xacro are absent from PATH. Git 2.53.0 and Python launchers 3.11/3.12/3.14 are available; standalone URDF regeneration uses Python standard library only.
