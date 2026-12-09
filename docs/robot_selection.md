# Robot selection and model provenance

## Selected model

The project uses UFACTORY xArm6. It has six revolute arm joints and includes a positive-mass inertial body after joint 6, which makes it suitable for a six-axis torque-control plant. The source repository supplies the joint kinematics, a default six-link inertial parameter file, joint effort limits, and visual/collision meshes. UFACTORY documents six degrees of freedom, a 5 kg maximum payload, 700 mm reach, 180 degrees/s maximum joint speed, and the joint ranges used in the generated URDF.

The selected source is `xArm-Developer/xarm_ros2`, branch `humble`, commit `ac736c92b02de7ca7e0be6f737d77d46707464d8`. The expanded project model is [xarm6.urdf](../robot/processed/xarm6.urdf), generated from the preserved vendor files by [build_xarm6_urdf.py](../robot/build_xarm6_urdf.py). The model has a fixed base, no gripper joints, six revolute joints in order `joint1` through `joint6`, and flange frame `link6`. Angles are radians, positions metres, masses kilograms, inertia kg·m², torque N·m, and gravity is downward along world z.

The source Xacro uses default kinematic and inertial profiles when no robot serial number or calibration suffix is supplied. The inertia profile is `xarm6_type6_HT_BR2`; it has mass and inertia for the base and links 1 through 6, including a 0.17 kg link 6. These are vendor-provided model parameters, but the repository does not establish that they are calibrated for a particular physical serial number. Treat the plant as a documented nominal model and include parameter mismatch in the experiments.

The seven inertial bodies sum to 12.05164 kg. UFACTORY's current product page lists 12.5 kg body weight; the 0.44836 kg (3.6%) discrepancy is kept visible rather than hidden by changing a link mass or inertia. Payload capacity is 5 kg at the TCP; include any tooling in that limit when choosing experiments.

## Joint parameters

The generated model uses the vendor Xacro's default unrestricted ranges (also consistent with UFACTORY's xArm6 manual), `3.14 rad/s` velocity limits, and the maximum effort values from its ROS2 joint-limit YAML. The effort values are based in the source comments on motor torque constant × gear ratio × overload factor. They are simulation actuator bounds taken from the vendor configuration, not independently measured torque curves.

| Joint | Lower (rad) | Upper (rad) | Max velocity (rad/s) | Max effort (N·m) |
|---|---:|---:|---:|---:|
| joint1 | −6.28319 | 6.28319 | 3.14 | 163.2 |
| joint2 | −2.05900 | 2.09440 | 3.14 | 163.2 |
| joint3 | −3.92700 | 0.19198 | 3.14 | 81.6 |
| joint4 | −6.28319 | 6.28319 | 3.14 | 81.6 |
| joint5 | −1.69297 | 3.14159 | 3.14 | 30.6 |
| joint6 | −6.28319 | 6.28319 | 3.14 | 30.6 |

A useful initial configuration inside all six ranges is `[0, -0.7, -1.3, 0, 0.8, 0]` rad. It is a simulation starting point, not a manufacturer-certified collision-free pose. The base joint origins and local +z axes come from the default kinematics YAML; the world-to-base joint is fixed at the origin.

## Candidate comparison

| Candidate and official source | Arm joints / meshes | Dynamic data | License and decision |
|---|---|---|---|
| UFACTORY xArm6, [xarm_ros2](https://github.com/xArm-Developer/xarm_ros2/tree/humble), Humble branch commit `ac736c92b02de7ca7e0be6f737d77d46707464d8` | Six revolute joints in the xarm6 macro; six link meshes plus base and flange collision mesh | Default kinematics and inertia YAMLs cover base plus all six moving links; effort and speed limits are present | BSD-3-Clause repository license. **Selected:** complete distal inertia, full link tensors, official 5 kg payload, MATLAB-ready after deterministic Xacro expansion. Parameters are vendor defaults, not a serial-calibrated record. |
| Universal Robots UR5e, [Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/rolling), branch commit `81f7c9fe003c2f0e02eec5a7253f1b262ad38b61` | Six revolute joints; six link visuals/collisions and base meshes | Complete base plus six link mass/CoM/inertia data and joint effort/position/speed limits. The package computes inertia tensors using cylinder approximations; default kinematics are explicitly not calibrated to a particular unit. The base mass is marked as possibly incorrect in the physical parameter file. | UR5e meshes and parameters are in the BSD-3-Clause portion of the repo (the separate graphical-documentation terms apply to other, named newer model meshes). **Viable** as a nominal model with stated inertia and calibration uncertainty. |
| Universal Robots UR5 classic/CB3, same official description repo and commit above, [ur5 physical parameters](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/81f7c9fe003c2f0e02eec5a7253f1b262ad38b61/config/ur5/physical_parameters.yaml) | Six revolute joints; seven visual meshes and seven collision meshes in the official `meshes/ur5` tree | Six arm links have mass, CoM, and inertia. Inertia tensors use cylinder approximations. Link masses and CoMs correspond to the official UR5 DH/dynamics article, but `base_mass: 4.0` has the source comment “This mass might be incorrect.” The joint-limit YAML cites the UR5 CB3 manual and max-torque documentation; it lists 150 N·m for joints 1–3, 28 N·m for joints 4–6, and 180°/s. Elbow position is deliberately narrowed to ±180° for planning. | UR5 model assets are within the repo's BSD-3-Clause scope. **Viable** as an approximate nominal dynamics model, with an explicit base-mass caveat. |
| Kinova Gen3 Lite, [ros2_kortex](https://github.com/Kinovarobotics/ros2_kortex/tree/main), commit `b2aa46b29ae8fadd5b293c57e3500925c61eb8e8` | Six revolute arm joints; six STL meshes | Masses/inertias are provided through the upper-wrist link, but the joint-6 child `end_effector_link` is massless in the pre-expanded vendor URDF | BSD-3-Clause source license. Rejected for the torque study because the terminal actuated link lacks an inertial body; documented payload is 0.5 kg. |

The UR5 source is explicit about model limitations: its physical parameter file marks the base mass as possibly incorrect, the macro computes link tensors from cylinder approximations, and `ur_macro.xacro` says default kinematics do not correspond to any particular physical unit. The model is viable as a published nominal candidate, not a calibrated benchmark. The selected xArm6 also uses a vendor default profile, but supplies full tensors for every arm link and a complete distal body; the project reports its measured-versus-nominal mass discrepancy.

The workspace contained no robot URDF/Xacro or mesh asset before this project. MATLAB's `importrobot` compatibility and rigid-body dynamic consistency are being checked by the MATLAB project validation scripts; the static checks here only establish the selected URDF structure, paths, and inertia plausibility.
