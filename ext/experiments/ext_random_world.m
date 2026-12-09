function w = ext_random_world(seed,nObs,cfg,m,qStart,qGoalCands)
%EXT_RANDOM_WORLD Seeded static box layout (portable RNG; identical in MATLAB and Octave).
% Boxes are drawn in the work area, then rejected if they come within 5 cm (padded) of the start pose
% or bury every IK goal candidate. Acceptance does NOT guarantee a plan exists; failures are reported.
ext_rng('seed',seed); w=ext_world('default'); ctx=ext_collision_ctx(m,ext_root(),struct('padding',cfg.ext.planClearance));
n=0; tries=0;
while n<nObs && tries<200
    tries=tries+1; u=ext_rng('uniform',7);
    c=[0.30+0.25*u(1); -0.05+0.43*u(2); 0.05+0.45*u(3)]; h=[0.02+0.03*u(4); 0.02+0.03*u(5); 0.04+0.12*u(6)]; yaw=pi*u(7);
    w2=ext_world('add_box',w,sprintf('r%d',n+1),c,h,yaw);
    [~,i]=ext_clearance(ctx,w2,qStart); if i.env<0.05, continue; end
    free=false; for k=1:size(qGoalCands,2), [~,ig]=ext_clearance(ctx,w2,qGoalCands(:,k)); if ig.env>0.01, free=true; break; end, end
    if ~free, continue; end
    w=w2; n=n+1;
end
end
