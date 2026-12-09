function report = verify_controller_math(cfg,nom)
%VERIFY_CONTROLLER_MATH Focused checks for controller model assumptions.
% Requires Robotics System Toolbox and the processed robot description.
% The full controller-in-the-loop experiments are run separately.
if nargin<1, cfg=project_config(); end
if nargin<2
    nom.base=load_project_robot(cfg,0);
    nom.unit=load_project_robot(cfg,1);
end
q=cfg.q0(:)+[0.04;-0.08;0.06;0.03;-0.05;0.02];
dq=[0.12;-0.18;0.09;0.07;-0.11;0.05];
qdd=[0.30;-0.20;0.11;0.08;-0.07;0.12];
m=0.23;
actual=load_project_robot(cfg,m);
tauBase=inverseDynamics(nom.base,q,dq,qdd);
tauUnit=inverseDynamics(nom.unit,q,dq,qdd);
tauActual=inverseDynamics(actual,q,dq,qdd);
affineError=norm(tauActual-(tauBase+m*(tauUnit-tauBase)),inf);
assert(affineError<1e-8,'Payload inverse-dynamics regression is not affine in mass.');

% A scalar parameter is locally identifiable if the stacked torque
% sensitivity has nonzero norm. Exercise several nearby configurations so
% this check does not hinge on one gravity-balanced pose.
phiStack=zeros(0,1);
for k=1:8
    qk=q+0.08*sin(k*(1:6)'*0.37);
    dqk=dq.*cos(k*(1:6)'*0.23);
    qddk=qdd.*sin(k*(1:6)'*0.19);
    phiStack=[phiStack; inverseDynamics(nom.unit,qk,dqk,qddk)- ...
        inverseDynamics(nom.base,qk,dqk,qddk)]; %#ok<AGROW>
end
excitationEnergy=phiStack'*phiStack;
assert(isfinite(excitationEnergy)&&excitationEnergy>1e-4, ...
    'Selected configuration set gives negligible payload-mass sensitivity.');

% Verify that delayed applied torque is compared against its matching stored
% raw request: when the previous actuator followed the previous command,
% anti-windup adds no spurious integral correction.
state=initial_controller_state(q,cfg);
state(1:6)=[0.01;-0.02;0.03;-0.01;0.02;-0.03];
ref=[q+[0.02;-0.01;0.03;0;-0.02;0.01]; dq; qdd];
raw=control_output(1,q,dq,ref,state,nom,cfg);
state(40:45)=raw;
applied=raw;
next=control_update(1,q,dq,applied,ref,state,nom,cfg,applied);
expected=state(1:6)+cfg.Ts*(ref(1:6)-q);
antiWindupError=norm(next(1:6)-expected,inf);
assert(antiWindupError<1e-11,'Anti-windup used mismatched raw/applied samples.');

% Force genuine actuator clipping with zero tracking error and a positive
% integral contribution. PID anti-windup should unwind that contribution;
% CTC anti-windup is coupled through M and is checked against its exact
% back-calculation direction rather than an unqualified norm decrease.
clipLimit=1e-4; xiClip=0.1*ones(6,1); refZero=[q;zeros(12,1)];
pidState=initial_controller_state(q,cfg); pidState(1:6)=xiClip;
pidRaw=control_output(1,q,zeros(6,1),refZero,pidState,nom,cfg);
assert(any(abs(pidRaw)>clipLimit),'PID saturation check did not reach actuator limits.');
pidState(40:45)=pidRaw; pidApplied=max(-clipLimit,min(clipLimit,pidRaw));
pidSat=control_update(1,q,zeros(6,1),pidApplied,refZero,pidState,nom,cfg,pidApplied);
pidNoAwCfg=cfg; pidNoAwCfg.controller.Kaw=zeros(6,1);
pidNoAw=control_update(1,q,zeros(6,1),pidApplied,refZero,pidState,nom,pidNoAwCfg,pidApplied);
pidKi=cfg.controller.pidKi(:);
pidContributionBefore=norm(pidKi.*xiClip);
pidContributionAfter=norm(pidKi.*pidSat(1:6));
assert(norm(pidNoAw(1:6)-xiClip,inf)<1e-12 && pidContributionAfter<pidContributionBefore, ...
    'PID saturation did not unwind the integral contribution.');

ctcState=initial_controller_state(q,cfg); ctcState(1:6)=xiClip;
ctcRaw=control_output(3,q,zeros(6,1),refZero,ctcState,nom,cfg);
assert(any(abs(ctcRaw)>clipLimit),'CTC saturation check did not reach actuator limits.');
ctcState(40:45)=ctcRaw; ctcApplied=max(-clipLimit,min(clipLimit,ctcRaw));
ctcSat=control_update(3,q,zeros(6,1),ctcApplied,refZero,ctcState,nom,cfg,ctcApplied);
ctcNoIntegralState=ctcState; ctcNoIntegralState(1:6)=0;
ctcNoIntegralRaw=control_output(3,q,zeros(6,1),refZero,ctcNoIntegralState,nom,cfg);
ctcIntegralIndependence=norm(ctcRaw-ctcNoIntegralRaw,inf);
ctcNoAwState=control_update(3,q,zeros(6,1),ctcApplied,refZero,ctcState,nom,cfg,ctcApplied);
ctcIntegralHoldError=norm(ctcSat(1:6)-ctcState(1:6),inf);
assert(ctcIntegralIndependence<1e-12 && ctcIntegralHoldError<1e-12 && ...
    norm(ctcNoAwState(1:6)-ctcState(1:6),inf)<1e-12, ...
    'CTC PD controller unexpectedly depends on or integrates an error state.');

% Synthetic deliberately inconsistent torque requests an out-of-range mass;
% RLS projection and its rate limiter must bound each applied mass update.
estState=initial_controller_state(q,cfg); estState(39)=1.0;
base0=inverseDynamics(nom.base,q,zeros(6,1),zeros(6,1));
unit0=inverseDynamics(nom.unit,q,zeros(6,1),zeros(6,1)); phi0=unit0-base0;
tauSynthetic=base0+10*phi0;
estApplied=estState(40:45);
rateCfg=cfg; rateCfg.estimator.maxMassRate=2;
estNext=control_update(4,q,zeros(6,1),estApplied,refZero,estState,nom,rateCfg,tauSynthetic);
assert(estNext(25)<=rateCfg.estimator.maxMassRate*cfg.Ts+1e-12 && ...
    estNext(26)>=estState(26)-1e-12, ...
    'Rate-limited RLS exceeded the per-step bound or collapsed covariance while clipped.');
report=struct('payloadAffineResidualNm',affineError, ...
    'stackedPayloadSensitivitySquared',excitationEnergy, ...
    'unsaturatedAntiWindupResidualRadS',antiWindupError, ...
    'pidIntegralContributionBefore',pidContributionBefore, ...
    'pidIntegralContributionAfter',pidContributionAfter, ...
    'ctcIntegralIndependenceResidualNm',ctcIntegralIndependence, ...
    'ctcIntegralHoldResidual',ctcIntegralHoldError, ...
    'rateLimitedMassStepKg',estNext(25), ...
    'rateLimitedCovariance',estNext(26), ...
    'stateDimension',numel(state),'passed',true);
fprintf('Controller math checks passed: affine residual %.3g N*m; sensitivity squared %.3g; aligned anti-windup residual %.3g rad*s; PID integral %.4g -> %.4g; CTC integral independence %.3g N*m; limited mass step %.3g kg.\n', ...
    affineError,excitationEnergy,antiWindupError,pidContributionBefore,pidContributionAfter,ctcIntegralIndependence,estNext(25));
end
