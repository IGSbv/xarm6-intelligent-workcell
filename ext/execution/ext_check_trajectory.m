function r = ext_check_trajectory(tr,ctx,world,m,cfg,opts)
%EXT_CHECK_TRAJECTORY Feasibility of a reference trajectory against the dynamic model and limits.
% opts: mass (kg, payload used for the torque check), dt (0.02 s), checkCollision (true).
% Torque uses the independent RNE dynamics + the plant's friction model against the ASSUMED study
% torque limits (cfg.torqueLimit) scaled by cfg.ext.torqueMargin. Simulated check only.
mass=getd(opts,'mass',cfg.ext.planPayloadMass); dt=getd(opts,'dt',0.02); doCol=getd(opts,'checkCollision',true);
tt=0:dt:tr.duration; if tt(end)<tr.duration, tt(end+1)=tr.duration; end
n=numel(tt); Q=zeros(6,n); V=Q; A=Q; Tq=Q;
for k=1:n
    [Q(:,k),V(:,k),A(:,k)]=ext_traj_eval(tr,tt(k));
    Tq(:,k)=xarm6_dynamics('inverse',m,Q(:,k),V(:,k),A(:,k),mass)+xarm6_friction(cfg,V(:,k));
end
lim=cfg.ext.torqueMargin*cfg.torqueLimit(:);
r.peakTorque=max(abs(Tq),[],2); r.torqueRatio=max(r.peakTorque./lim);
r.peakVel=max(abs(V),[],2); r.peakAcc=max(abs(A),[],2);
r.velRatio=max(r.peakVel./cfg.velocityLimit(:)); r.accRatio=max(r.peakAcc./cfg.accelerationLimit(:));
r.jointOk=all(all(Q>=repmat(cfg.ext.qLower,1,n)-1e-9 & Q<=repmat(cfg.ext.qUpper,1,n)+1e-9));
r.torqueOk=r.torqueRatio<=1; r.velOk=r.velRatio<=1+1e-9; r.accOk=r.accRatio<=1+1e-9;
r.collisionOk=true; r.minClearance=inf;
if doCol
    for k=1:numel(tr.seg)
        s=tr.seg(k);
        if strcmp(s.type,'minjerk'), qb=s.qa+s.d; else, qb=s.qa+0.5*s.d*s.T; end
        [ok,mc]=ext_edge_valid(ctx,world,s.qa,qb); r.collisionOk=r.collisionOk&&ok; r.minClearance=min(r.minClearance,mc);
    end
end
r.ok=r.jointOk&&r.torqueOk&&r.velOk&&r.accOk&&r.collisionOk;
r.reasons={}; if ~r.jointOk, r.reasons{end+1}='joint_limit'; end
if ~r.torqueOk, r.reasons{end+1}='torque'; end, if ~r.velOk, r.reasons{end+1}='velocity'; end
if ~r.accOk, r.reasons{end+1}='acceleration'; end, if ~r.collisionOk, r.reasons{end+1}='collision'; end
end
function v=getd(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
