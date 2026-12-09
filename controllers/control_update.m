function [next,ediag] = control_update(mode,qMeasured,dqMeasured,tauApplied,ref,state,nom,cfg,tauSensor)
%CONTROL_UPDATE Discrete PID anti-windup, filtering, and scalar payload RLS.
% The estimator sees measured q/dq, measured applied actuator torque and
% filtered finite-difference acceleration. No plant truth is an input.
q=qMeasured(:); dq=dqMeasured(:); tauApplied=tauApplied(:); ref=ref(:); state=state(:);
if nargin<9 || isempty(tauSensor), tauSensor=tauApplied; end
tauSensor=tauSensor(:);
if numel(q)~=6 || numel(dq)~=6 || numel(tauApplied)~=6 || numel(tauSensor)~=6 || numel(ref)~=18 || numel(state)~=45
    error('sixdof:controller:Dimension','Expected q,dq,tau=6, ref=18, state=45 elements.');
end
Ts=cfg.Ts;
if ~(isscalar(Ts)&&isfinite(Ts)&&Ts>0), error('sixdof:controller:SampleTime','cfg.Ts must be positive.'); end
xi=state(1:6); dqPrev=state(7:12); qddHat=state(13:18); dqFilt=state(19:24);
m=state(25); P=state(26); yFilt=state(27:32); phiFilt=state(33:38); warmup=state(39);
tauUnsatPrevious=state(40:45);
alphaV = filter_alpha(cfg,'velocityFilterHz');
alphaA = filter_alpha(cfg,'accelerationFilterHz');
dqFilt = dqFilt + alphaV*(dq-dqFilt);
qddRaw=(dq-dqPrev)/Ts;
qddHat=qddHat+alphaA*(qddRaw-qddHat);

% Compare delayed applied torque with the raw request from that same
% previous sample. PID uses this discrepancy for back-calculation; CTC is
% PD-only and has no integral anti-windup path.
[tauUnsatCurrent,~]=control_output(mode,q,dq,ref,state,nom,cfg);
delta=tauApplied-tauUnsatPrevious;
e=ref(1:6)-q;
if mode<=2
    ki=gain(cfg.controller,'pidKi');
    kaw=gain_default(cfg.controller,'Kaw',ones(6,1));
    xiDot=e;
    active=abs(ki)>1e-10;
    xiDot(active)=xiDot(active)+kaw(active).*delta(active)./ki(active);
else
    % Computed torque is PD-only; it has no integral state or AW path.
    xiDot=zeros(6,1);
end
xi=xi+Ts*xiDot;

% Scalar filtered RLS observation: tau = ID(base,q,dq,qdd) + friction
% + phi*m, where phi = ID(unit)-ID(base). Excitation gate prevents
% covariance wind-up and meaningless updates near an uninformative pose.
regressor=phiFilt; innovation=zeros(6,1); updated=false; rateLimited=false;
if mode==4 && isfield(cfg,'estimator')
    est=cfg.estimator;
    lambda=getfield_default(est,'forgettingFactor',0.995);
    R=getfield_default(est,'measurementVariance',0.04);
    if ~(isscalar(lambda)&&isfinite(lambda)&&lambda>0&&lambda<=1)
        error('sixdof:estimator:ForgettingFactor','forgettingFactor must be in (0,1].');
    end
    if ~(isscalar(R)&&isfinite(R)&&R>0)
        error('sixdof:estimator:MeasurementVariance','measurementVariance must be positive.');
    end
    % The delayed torque sample acted over the latest integration interval.
    % Midpoint pose/velocity better align the regression with that sample;
    % qddHat is the filtered finite-difference estimate for the same interval.
    qMid=q-0.5*Ts*dq;
    dqMid=0.5*(dq+dqPrev);
    base=inverseDynamics(nom.base,qMid,dqMid,qddHat);
    unit=inverseDynamics(nom.unit,qMid,dqMid,qddHat);
    regressorRaw=unit-base;
    fric=friction_torque(dqMid,cfg);
    yRaw=tauSensor-base-fric;
    alphaR=filter_alpha(cfg,'torqueFilterHz');
    yFilt=yFilt+alphaR*(yRaw-yFilt);
    phiFilt=phiFilt+alphaR*(regressorRaw-phiFilt);
    regressor=phiFilt;
    innovation=yFilt-regressor*m;
    threshold=getfield_default(est,'minExcitation',1e-5);
    phi2=regressor'*regressor;
    warmup=warmup+Ts;
    if isfinite(phi2) && phi2>=threshold^2 && warmup>=getfield_default(est,'filterWarmupTime',0.25)
        Pmax=getfield_default(est,'maxCovariance',1e4);
        Pmin=getfield_default(est,'minCovariance',1e-8);
        Ppred=min(Pmax,P/max(lambda,0.8));
        denom=R+Ppred*phi2;
        K=Ppred*regressor/denom;
        mCandidate=m+K'*innovation;
        mProjected=min(getfield_default(est,'maxMass',inf), ...
            max(getfield_default(est,'minMass',0),mCandidate));
        maxRate=getfield_default(est,'maxMassRate',2);
        validRate=isscalar(maxRate)&&((isfinite(maxRate)&&maxRate>0)||(isinf(maxRate)&&maxRate>0));
        if ~validRate
            error('sixdof:estimator:MassRate','maxMassRate must be positive or Inf.');
        end
        maxStep=maxRate*Ts;
        m=min(m+maxStep,max(m-maxStep,mProjected));
        rateLimited=abs(m-mProjected)>10*eps(max(1,abs(mProjected)));
        if rateLimited
            % Keep parameter covariance at its prediction while the physical
            % rate limiter prevents the proposed RLS step from being applied.
            P=Ppred;
        else
            P=max(Pmin,min(Pmax,(1-K'*regressor)*Ppred));
        end
        updated=true;
    end
end
next=[xi;dq;qddHat;dqFilt;m;P;yFilt;phiFilt;warmup;tauUnsatCurrent];
ediag=struct('trackingError',e,'appliedMinusUnsaturated',delta, ...
    'unsaturatedTorquePrevious',tauUnsatPrevious,'unsaturatedTorqueCurrent',tauUnsatCurrent, ...
    'accelerationEstimate',qddHat,'massRegressor',regressor, ...
    'massInnovation',innovation,'massUpdated',updated,'massRateLimited',rateLimited,'payloadEstimate',m, ...
    'covariance',P);
if any(~isfinite(next)), error('sixdof:controller:StateNonfinite','Controller update generated NaN or Inf state.'); end
end

function a=filter_alpha(cfg,name)
hz=0;
if isfield(cfg,'sensor')&&isfield(cfg.sensor,name), hz=cfg.sensor.(name); end
a=1-exp(-2*pi*hz*cfg.Ts);
end

function g=gain(c,name)
if isfield(c,name), g=c.(name); else, g=zeros(6,1); end
g=expand6(g);
end

function g=gain_default(c,name,d)
if isfield(c,name), g=expand6(c.(name)); else, g=expand6(d); end
end

function x=expand6(x)
if isscalar(x), x=repmat(x,6,1); else, x=x(:); end
if numel(x)~=6, error('sixdof:controller:GainDimension','Gain must be scalar or six elements.'); end
end

function tau=friction_torque(dq,cfg)
tau=zeros(6,1);
if isfield(cfg,'friction')
    if isfield(cfg.friction,'viscous'), tau=tau+expand6(cfg.friction.viscous).*dq; end
    if isfield(cfg.friction,'coulomb')
        vs=0.02; if isfield(cfg.friction,'smoothingVelocity'), vs=cfg.friction.smoothingVelocity; end
        tau=tau+expand6(cfg.friction.coulomb).*tanh(dq./vs);
    end
end
end

function v=getfield_default(s,name,d)
if isfield(s,name), v=s.(name); else, v=d; end
end
