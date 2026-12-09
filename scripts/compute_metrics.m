function m = compute_metrics(data,cfg,robot)
%COMPUTE_METRICS Common trajectory tracking metrics for one saved run.
% Angles are radians. Integral squared torque is a control-effort index,
% not energy. Recovery is the first post-pulse time at which the maximum
% absolute joint error stays below the configured threshold for hold time.

t = data.t(:); q = data.q; qr = data.qr;
if size(q,2)~=6 || ~isequal(size(q),size(qr)) || numel(t)~=size(q,1)
    error('compute_metrics:Shape','q and qr must be matching N-by-6 arrays and t must be N-by-1.');
end
e = q-qr;
dt = diff(t);
jointRMSE = sqrt(trapz(t,e.^2,1)/max(t(end)-t(1),eps));
jointMax = max(abs(e),[],1);
posErr2=NaN(numel(t),1); oriErr2=posErr2;
if nargin>=3 && ~isempty(robot) && isfield(cfg,'endEffector')
    posErr2=zeros(numel(t),1); oriErr2=posErr2;
    for k=1:numel(t)
        Ta=getTransform(robot,q(k,:)',cfg.endEffector);
        Tr=getTransform(robot,qr(k,:)',cfg.endEffector);
        posErr2(k)=sum((Ta(1:3,4)-Tr(1:3,4)).^2);
        R=Tr(1:3,1:3)'*Ta(1:3,1:3);
        oriErr2(k)=acos(max(-1,min(1,(trace(R)-1)/2)))^2;
    end
end
if isfield(data,'tau'), tau=data.tau; else, tau=data.rawTorque; end
if isfield(data,'rawTorque'), raw=data.rawTorque; else, raw=tau; end
if ~isequal(size(tau),size(q)) || ~isequal(size(raw),size(q))
    error('compute_metrics:TorqueShape','tau and rawTorque must be N-by-6 arrays matching q.');
end
u2=sum(tau.^2,2);
if isempty(dt), dt=1; end
effort=trapz(t,u2);
lim=cfg.torqueLimit(:)';
sat=abs(raw)>=lim-1e-8;
satFrac=trapz(t,double(any(sat,2)))/max(t(end)-t(1),eps);
satJointFrac=trapz(t,double(sat),1)/max(t(end)-t(1),eps);

recovery=NaN;
hasDisturbance=isfield(data,'disturbance') && any(abs(data.disturbance)>0,'all');
if hasDisturbance && isfield(cfg,'disturbance') && isfield(cfg.disturbance,'endTime') && cfg.disturbance.endTime>cfg.disturbance.startTime
    threshold=cfg.metrics.recoveryThreshold;
    holdTime=cfg.metrics.recoveryHold;
    candidates=find(t>=cfg.disturbance.endTime);
    for ii=1:numel(candidates)
        k=candidates(ii);
        j=find(t>=t(k)+holdTime,1,'first');
        if isempty(j), break; end
        if all(max(abs(e(k:j,:)),[],2)<=threshold)
            recovery=t(k)-cfg.disturbance.endTime;
            break
        end
    end
end

m=struct();
for j=1:6
    m.(sprintf('Joint%d_RMSE_rad',j))=jointRMSE(j);
    m.(sprintf('Joint%d_MaxAbsError_rad',j))=jointMax(j);
    m.(sprintf('Joint%d_SaturationFraction',j))=satJointFrac(j);
end
m.JointRMSE_Mean_rad=mean(jointRMSE);
m.JointMaxAbsError_rad=max(jointMax);
m.CartesianPositionRMSE_m=sqrt(trapz(t,posErr2)/max(t(end)-t(1),eps));
m.OrientationRMSE_rad=sqrt(trapz(t,oriErr2)/max(t(end)-t(1),eps));
m.RecoveryTime_s=recovery;
peakTorque=max(abs(tau),[],1);
for j=1:6, m.(sprintf('Joint%d_PeakTorque_Nm',j))=peakTorque(j); end
m.PeakTorque_MaxJoint_Nm=max(peakTorque);
m.SaturationFraction=satFrac;
m.IntegralSquaredTorque_Nm2s=effort;
m.SimulationDuration_s=t(end)-t(1);
m.SimulationStepMean_s=mean(dt);

estimatorActive=isfield(data,'mode') && data.mode==4;
m.ReferencePayloadRegressorSquaredIntegral=NaN;
m.ReferencePayloadRegressorRMS_Nm_per_kg=NaN;
if estimatorActive && nargin>=3 && ~isempty(robot)
    % Prospective scalar observability from the planned trajectory, evaluated
    % offline. This is not measured estimator information or a covariance.
    unit=copy(robot); payload=getBody(unit,'study_payload');
    payload.Mass=1; payload.Inertia=cfg.payload.inertiaPerKg;
    ix=unique([1:10:numel(t),numel(t)]); phi2=zeros(numel(ix),1);
    for z=1:numel(ix)
        k=ix(z); qrk=data.qr(k,:)'; dqrk=data.dqr(k,:)'; ddqrk=data.ddqr(k,:)';
        phi=inverseDynamics(unit,qrk,dqrk,ddqrk)-inverseDynamics(robot,qrk,dqrk,ddqrk);
        phi2(z)=phi'*phi;
    end
    m.ReferencePayloadRegressorSquaredIntegral=trapz(t(ix),phi2);
    m.ReferencePayloadRegressorRMS_Nm_per_kg=sqrt(m.ReferencePayloadRegressorSquaredIntegral/(t(end)-t(1)));
end
if estimatorActive && isfield(data,'mhat') && isfield(data,'trueMass')
    mh=data.mhat(:); mt=data.trueMass(:);
    if isscalar(mt)
        mt=repmat(mt,size(mh));
    end
    if numel(mt)~=numel(mh), error('compute_metrics:MassShape','mhat and trueMass must have matching lengths or trueMass must be scalar.'); end
    me=mh-mt;
    m.PayloadMassEstimateRMSE_kg=sqrt(trapz(t,me.^2)/max(t(end)-t(1),eps));
    tail=t>=t(1)+0.9*(t(end)-t(1));
    m.PayloadMassEstimateFinal_kg=mean(mh(tail));
    m.PayloadMassEstimateFinalError_kg=abs(m.PayloadMassEstimateFinal_kg-mt(end));
    m.PayloadMassConvergenceTime_s=NaN;
    tol=cfg.metrics.convergenceTolerance;
    holdTime=cfg.metrics.convergenceHold;
    for k=1:numel(t)
        j=find(t>=t(k)+holdTime,1,'first');
        if isempty(j), break; end
        if all(abs(me(k:end))<=tol)
            m.PayloadMassConvergenceTime_s=t(k)-t(1);
            break
        end
    end
    m.PayloadMassEstimateConverged=double(isfinite(m.PayloadMassConvergenceTime_s));
else
    m.PayloadMassEstimateRMSE_kg=NaN;
    m.PayloadMassEstimateFinal_kg=NaN;
    m.PayloadMassEstimateFinalError_kg=NaN;
    m.PayloadMassEstimateConverged=NaN;
    m.PayloadMassConvergenceTime_s=NaN;
end
m=augment_response_metrics(m,data,cfg);
end
