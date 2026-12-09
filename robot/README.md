# xArm6 model files

`processed/xarm6.urdf` is the full arm description for MATLAB import and visualization. `processed/xarm6_dynamics.urdf` contains the same world/base frame, six joint frames and limits, and all seven vendor inertial bodies, with visual and collision geometry removed. It has identical inertial and joint data to the full URDF; only geometry and its material declarations are absent. It is a mesh-free copy of the same robot, not a simplified kinematic or dynamic model.

Regenerate both files from the preserved Xacro and parameter files with:

```powershell
py -3.12 robot/build_xarm6_urdf.py
py -3.12 robot/validate_urdf_static.py
```

Use Python 3.9 or newer. The MATLAB project itself does not require Python.

The generator uses Python's standard library only. It applies the vendor's default xArm6 profile (`robot_type=xarm`, six DOF, no serial-specific override, `limited=false`, `mesh_suffix=stl`, and empty calibration suffix). Joint frame RPY values retain the default kinematics YAML precision, including `±1.5708`. Visual and collision frames use the vendor link macros' zero origins. The static validator checks these source values and verifies that removing geometry preserves every inertial and joint field.
