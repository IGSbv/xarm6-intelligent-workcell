function out = validate_reference(cfg,robot)
t=(0:cfg.Ts:cfg.duration)'; ref=zeros(numel(t),18);
for k=1:numel(t), ref(k,:)=reference_trajectory(t(k),cfg)'; end
lo=zeros(6,1); hi=lo; j=0;
for k=1:robot.NumBodies
    joint=robot.Bodies{k}.Joint;
    if ~strcmp(joint.Type,'fixed'), j=j+1; lo(j)=joint.PositionLimits(1); hi(j)=joint.PositionLimits(2); end
end
assert(all(ref(:,1:6)>lo'-1e-9 & ref(:,1:6)<hi'+1e-9,'all'),'Reference exceeds position limits.');
out.peakVelocity=max(abs(ref(:,7:12)),[],1);
out.peakAcceleration=max(abs(ref(:,13:18)),[],1);
assert(all(out.peakVelocity<=cfg.velocityLimit'+1e-9),'Reference velocity exceeds study limit.');
assert(all(out.peakAcceleration<=cfg.accelerationLimit'+1e-9),'Reference acceleration exceeds study limit.');
out.minJacobianSingularValue=inf;
for k=1:25:numel(t)
    J=geometricJacobian(robot,ref(k,1:6)',cfg.endEffector);
    out.minJacobianSingularValue=min(out.minJacobianSingularValue,min(svd(J)));
end
end
