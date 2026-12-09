function m=augment_response_metrics(m,data,cfg)
% Actual plant speed may overshoot a reference design bound under mismatch.
t=data.t(:); speed=abs(data.dq); peaks=max(speed,[],1);
for j=1:6, m.(sprintf('Joint%d_PeakActualSpeed_rad_s',j))=peaks(j); end
m.MaxActualJointSpeed_rad_s=max(peaks);
m.ReferenceStudySpeedExceededFraction=trapz(t,double(any(speed>cfg.velocityLimit',2)))/(t(end)-t(1));
sourceLimit=3.14*ones(6,1);
if isfield(cfg,'sourceVelocityLimit'), sourceLimit=cfg.sourceVelocityLimit; end
m.SourceSpeedExceededFraction=trapz(t,double(any(speed>sourceLimit',2)))/(t(end)-t(1));
end
