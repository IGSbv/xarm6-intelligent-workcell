function [cmd,diag] = control_output(mode,q,dq,ref,state,nom,cfg)
%CONTROL_OUTPUT Unsaturated 6-joint torque command for modes 1..4.
% mode: 1 PID; 2 PID + nominal gravity; 3 nominal computed torque;
%       4 computed torque using the bounded online payload estimate.
% ref = [q_ref; dq_ref; ddq_ref] (18x1). Output is 6x1 N*m.
% Saturation is intentionally external to this function.
q=q(:); dq=dq(:); ref=ref(:); state=state(:);
check_inputs(q,dq,ref,state,mode);
e = ref(1:6)-q;
xi = state(1:6);
dqf = state(19:24);
% Use this sample's measured velocity in the low-pass derivative estimate.
% The same update is committed by control_update, so output evaluation does
% not add an avoidable one-sample lag to derivative feedback.
alphaV=0;
if isfield(cfg,'sensor')&&isfield(cfg.sensor,'velocityFilterHz')
    alphaV=1-exp(-2*pi*cfg.sensor.velocityFilterHz*cfg.Ts);
end
dqf=dqf+alphaV*(dq-dqf);
fric = friction_torque(dq,cfg);
diag = struct('error',e,'payloadEstimate',state(25),'frictionCompensation',zeros(6,1));

switch mode
    case {1,2}
        kp = gain(cfg.controller,'pidKp');
        ki = gain(cfg.controller,'pidKi');
        kd = gain(cfg.controller,'pidKd');
        cmd = kp.*e + ki.*xi + kd.*(ref(7:12)-dqf);
        if mode==2
            % Nominal gravity only; use static inverse dynamics at the
            % declared nominal controller payload.
            mnom = cfg.controller.nominalPayload;
            g0 = inverseDynamics(nom.base,q,zeros(6,1),zeros(6,1));
            gu = inverseDynamics(nom.unit,q,zeros(6,1),zeros(6,1));
            cmd = cmd + g0 + mnom*(gu-g0);
        end
    case {3,4}
        kp = gain(cfg.controller,'ctcKp');
        kd = gain(cfg.controller,'ctcKd');
        if mode==3, mass = cfg.controller.nominalPayload; else, mass=state(25); end
        % Standard computed-torque PD law. Omitting an integral acceleration
        % state keeps payload-model changes from multiplying a stored
        % integral by a changing inertia matrix.
        v = ref(13:18) + kd.*(ref(7:12)-dq) + kp.*e;
        tau0 = inverseDynamics(nom.base,q,dq,v);
        tau1 = inverseDynamics(nom.unit,q,dq,v);
        diag.frictionCompensation = fric;
        cmd = tau0 + mass*(tau1-tau0) + fric;
    otherwise
        error('sixdof:controller:Mode','mode must be 1, 2, 3, or 4.');
end
cmd=cmd(:);
if any(~isfinite(cmd)), error('sixdof:controller:Nonfinite','Controller generated NaN or Inf torque.'); end
diag.rawTorque = cmd;
diag.error = e;
diag.payloadEstimate = state(25);
diag.mhat = state(25);
diag.integratorNorm = norm(state(1:6));
diag.virtualAcceleration = [];
if mode>=3, diag.virtualAcceleration=v; end
end

function g = gain(c,name)
if isfield(c,name), g=c.(name); else, g=zeros(6,1); end
if isscalar(g), g=repmat(g,6,1); else, g=g(:); end
if numel(g)~=6, error('sixdof:controller:GainDimension','%s must be scalar or six elements.',name); end
end

function tau = friction_torque(dq,cfg)
tau=zeros(6,1);
if isfield(cfg,'friction')
    if isfield(cfg.friction,'viscous'), b=expand6(cfg.friction.viscous); tau=tau+b.*dq; end
    if isfield(cfg.friction,'coulomb')
        fc=expand6(cfg.friction.coulomb);
        vs=0.02; if isfield(cfg.friction,'smoothingVelocity'), vs=cfg.friction.smoothingVelocity; end
        tau=tau+fc.*tanh(dq./vs);
    end
end
end

function x=expand6(x)
if isscalar(x), x=repmat(x,6,1); else, x=x(:); end
if numel(x)~=6, error('sixdof:controller:ParameterDimension','Friction parameters must be scalar or six elements.'); end
end

function check_inputs(q,dq,ref,state,mode)
if numel(q)~=6 || numel(dq)~=6 || numel(ref)~=18 || numel(state)~=45
    error('sixdof:controller:Dimension','Expected q,dq=6, ref=18, state=45 elements.');
end
if ~ismember(mode,1:4), error('sixdof:controller:Mode','mode must be 1, 2, 3, or 4.'); end
end
