function [cfg,diagnostics] = make_cartesian_reference(robot,cfg)
%MAKE_CARTESIAN_REFERENCE Build a seeded-IK Cartesian circle joint path.
% Circle passes through the FK pose of cfg.reference.q0 and lies in the
% initial tool xy plane. Successive IK solves start from the previous result
% to preserve branch continuity. The orientation remains fixed.

r = cfg.reference;
q0 = r.q0(:);
if numel(q0)~=6, error('make_cartesian_reference:Q0','reference.q0 must contain six joints.'); end
if isfield(cfg,'sampleTime'), Ts=cfg.sampleTime; else, Ts=cfg.Ts; end
if isfield(r,'endEffector'), ee=r.endEffector; else, ee=cfg.endEffector; end
if isfield(r,'cartesianRadius'), rad=r.cartesianRadius; else, rad=0.04; end
if isfield(r,'maxIKStep'), maxIKStep=r.maxIKStep; else, maxIKStep=0.08; end
N = max(301,round(r.duration/max(Ts,0.01))+1);
t = linspace(0,r.duration,N)';
T0 = getTransform(robot,q0,ee);
p0 = T0(1:3,4);
R0 = T0(1:3,1:3);
u = t/r.duration;
s = 10*u.^3-15*u.^4+6*u.^5;
theta = 2*pi*s;
pos = p0' + rad*(cos(theta)-1).*R0(:,1)' + rad*sin(theta).*R0(:,2)';
quat = rotm2quat(R0);
ik = inverseKinematics('RigidBodyTree',robot);
weights = [1 1 1 1 1 1];
q = zeros(N,6);
seed = q0;
for k=1:N
    target = trvec2tform(pos(k,:))*quat2tform(quat);
    [qk,info] = ik(ee,target,weights,seed);
    qk=qk(:);
    Tactual=getTransform(robot,qk,ee);
    pError=norm(Tactual(1:3,4)-pos(k,:)');
    Rerror=acos(max(-1,min(1,(trace(Tactual(1:3,1:3)'*R0)-1)/2)));
    if (isfield(info,'Status') && strcmpi(info.Status,'failure')) || pError>1e-5 || Rerror>1e-4
        error('make_cartesian_reference:IKFailure',...
            'IK failed pose check at sample %d/%d (position %.3g m, orientation %.3g rad).',k,N,pError,Rerror);
    end
    q(k,:) = qk';
    seed = qk;
end
% One clamped cubic spline per joint is the single source for q, qdot and
% qddot. The prescribed endpoint slopes enforce zero joint velocity. Its
% analytic derivatives avoid independent finite-difference inconsistencies.
ppQ=cell(6,1); ppDq=cell(6,1); ppDdq=cell(6,1);
for j=1:6
    ppQ{j}=spline(t,[0 q(:,j)' 0]);
    ppDq{j}=differentiatePP(ppQ{j});
    ppDdq{j}=differentiatePP(ppDq{j});
end
qSpline=zeros(N,6); dq=zeros(N,6); ddq=zeros(N,6);
for j=1:6
    qSpline(:,j)=ppval(ppQ{j},t)';
    dq(:,j)=ppval(ppDq{j},t)';
    ddq(:,j)=ppval(ppDdq{j},t)';
end
endpointAcceleration=max(abs(ddq([1 end],:)),[],'all');
if endpointAcceleration>0.05
    error('make_cartesian_reference:EndpointAcceleration',...
        'Clamped spline endpoint acceleration is unexpectedly high (%.4g rad/s^2).',endpointAcceleration);
end
singularValues = zeros(N,6);
for k=1:N
    J = geometricJacobian(robot,q(k,:)',ee);
    singularValues(k,:) = svd(J)';
end
step = vecnorm(diff(q,1,1),2,2);
diagnostics = struct('position',pos,'jointPath',qSpline,'ikJointPath',q,'singularValues',singularValues,...
    'maxJointStepRad',max(step),'minJacobianSingularValue',min(singularValues(:,end)),...
    'endpointAccelerationMax_rad_s2',endpointAcceleration,...
    'orientationHeldFixed',true,'ikSamples',N);
if any(~isfinite(q),'all') || max(step)>maxIKStep
    error('make_cartesian_reference:Discontinuous','IK path is nonfinite or discontinuous (maximum step %.4g rad).',max(step));
end
cfg.reference.kind = 'cartesian';
cfg.reference.time = t;
cfg.reference.q = qSpline;
cfg.reference.dq = dq;
cfg.reference.ddq = ddq;
cfg.reference.ppQ = ppQ;
cfg.reference.ppDq = ppDq;
cfg.reference.ppDdq = ppDdq;
cfg.reference.cartesianPosition = pos;
cfg.reference.cartesianOrientation = repmat(quat,N,1);
cfg.reference.duration = r.duration;
end

function deriv = differentiatePP(pp)
% Differentiate a scalar piecewise polynomial without Curve Fitting Toolbox.
[breaks,coefs,~,order,dimension]=unmkpp(pp);
if order<=1
    dcoefs=zeros(size(coefs,1),1);
else
    dcoefs=coefs(:,1:order-1).*(order-1:-1:1);
end
deriv=mkpp(breaks,dcoefs,dimension);
end
