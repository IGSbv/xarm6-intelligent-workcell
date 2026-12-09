function tau = inverseDynamics(robot,q,dq,ddq)
%INVERSEDYNAMICS OCTAVE-ONLY SHIM backed by xarm6_dynamics (never add this folder to the MATLAB path).
% Lets the unmodified research controllers (controllers/control_output.m, control_update.m) run where
% the Robotics System Toolbox does not exist. 'robot' is a struct from ext_make_nominal.
if ~exist('OCTAVE_VERSION','builtin'), error('ext:shim','Octave-only shim must not be used in MATLAB.'); end
tau=xarm6_dynamics('inverse',robot.extModel,q(:),dq(:),ddq(:),robot.mass);
end
