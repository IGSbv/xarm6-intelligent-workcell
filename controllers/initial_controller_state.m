function state = initial_controller_state(q0,cfg)
%INITIAL_CONTROLLER_STATE Numeric states for control_update/control_output.
% Layout (all internal computations use column vectors):
%  1:6   integral of joint tracking error (rad*s)
%  7:12  previous measured velocity (rad/s)
% 13:18  low-pass joint acceleration estimate (rad/s^2)
% 19:24  low-pass measured velocity for PID derivative action (rad/s)
%    25  payload-mass estimate (kg)
%    26  scalar RLS covariance (kg^2 / torque-observation units)
% 27:32  filtered torque residual for the payload regression
% 33:38  filtered payload regressor
%    39  estimator filter warm-up clock (s)
% 40:45  previous sample's unsaturated torque request (N*m)
q0 = q0(:); %#ok<NASGU>
if numel(q0) ~= 6, error('sixdof:controller:StateDimension','q0 must contain six joints.'); end
if isfield(cfg,'estimator') && isfield(cfg.estimator,'initialMass')
    m0 = cfg.estimator.initialMass;
elseif isfield(cfg,'controller') && isfield(cfg.controller,'nominalPayload')
    m0 = cfg.controller.nominalPayload;
else
    m0 = 0;
end
if isfield(cfg,'estimator') && isfield(cfg.estimator,'minMass')
    m0=max(cfg.estimator.minMass,m0);
end
if isfield(cfg,'estimator') && isfield(cfg.estimator,'maxMass')
    m0=min(cfg.estimator.maxMass,m0);
end
if isfield(cfg,'estimator') && isfield(cfg.estimator,'initialCovariance')
    P0 = cfg.estimator.initialCovariance;
else
    P0 = 25;
end
state = [zeros(18,1); zeros(6,1); m0; P0; zeros(12,1); 0; zeros(6,1)];
end
