function res = ext_plan(m,cfg,world,qStart,goal,opts)
%EXT_PLAN Collision-free, limit-respecting plan from rest at qStart to a joint or Cartesian goal.
%   goal.q (6x1)  OR  goal.p (3x1) [+ goal.R (3x3)]: Cartesian goals use ext_ik candidates.
%   opts: payload (kg, geometry attached to the collision model, default 0), seed, mass (torque check),
%         skipTorque (true disables the torque/static feasibility check: ablation only),
%         shortcutIter (60), maxCandidates (4 collision-free IK solutions are tried, nearest first), maxIter (RRT budget, 2500)
% res.status: 'ok' | 'ik_<status>' | 'start_in_collision' | 'goal_in_collision' | 'no_path' |
%             'infeasible_static_torque' | 'infeasible_torque' | 'already_at_goal'. Unreachable/infeasible goals are
%             REJECTED, never silently executed. res.traj is a ext_traj_build structure.
pay=getd(opts,'payload',0); mass=getd(opts,'mass',cfg.ext.planPayloadMass); seed=getd(opts,'seed',1);
ctx=ext_collision_ctx(m,ext_root(),struct('padding',cfg.ext.planClearance,'payload',pay));
lo=cfg.ext.qLower; hi=cfg.ext.qUpper; qStart=qStart(:);
res=struct('status','no_path','traj',[],'qGoal',[],'path',[],'ik',[],'slow',1,'check',[],'planTimeNodes',0);
[ok0,~]=ext_edge_valid(ctx,world,qStart,qStart);
if ~ok0, res.status='start_in_collision'; return; end
if isfield(goal,'q') && ~isempty(goal.q), cands=goal.q(:);
else
    t.p=goal.p(:); if isfield(goal,'R'), t.R=goal.R; else, t.R=[]; end
    io=struct('q0',qStart,'lower',lo,'upper',hi,'qHome',cfg.q0,'sigmaMin',cfg.ext.sigmaMin,'tcpOffset',cfg.ext.tcpOffset);
    ik=ext_ik(m,t,io); res.ik=ik;
    if ~any(strcmp(ik.status,{'ok','near_singular'})), res.status=['ik_' ik.status]; return; end
    if strcmp(ik.status,'near_singular'), res.status='ik_near_singular'; return; end
    keep=ik.candidateSigma>=cfg.ext.sigmaMin; cands=ik.candidates(:,keep);
end
anyFree=false; lastStatus='goal_in_collision'; attempts=0; maxAttempts=getd(opts,'maxCandidates',4);
for c=1:size(cands,2)
    qg=cands(:,c);
    if ~ext_edge_valid(ctx,world,qg,qg), continue; end   % colliding IK solutions are skipped cheaply
    anyFree=true; attempts=attempts+1; if attempts>maxAttempts, break; end
    [path,info]=ext_rrt_connect(ctx,world,qStart,qg,lo,hi,struct('seed',seed+c,'maxIter',getd(opts,'maxIter',2500)));
    res.planTimeNodes=res.planTimeNodes+info.nodes;
    if isempty(path), lastStatus='no_path'; continue; end
    path=ext_shortcut(ctx,world,path,getd(opts,'shortcutIter',60),seed+100*c);
    if size(path,2)<2, res.status='already_at_goal'; res.qGoal=qg; res.path=path; return; end   % nothing to execute
    % static torque feasibility at the goal and start (gravity + payload upper bound)
    lim=cfg.ext.torqueMargin*cfg.torqueLimit(:);
    skipT=getd(opts,'skipTorque',false);
    if ~skipT && (any(abs(xarm6_dynamics('gravity',m,qg,mass))>lim) || any(abs(xarm6_dynamics('gravity',m,qStart,mass))>lim))
        lastStatus='infeasible_static_torque'; continue;
    end
    good=false;
    for slow=[1 1.25 1.6 2 3 4]
        tr=ext_traj_build(path,cfg.ext.vmax,cfg.ext.amax,slow);
        chk=ext_check_trajectory(tr,ctx,world,m,cfg,struct('mass',mass,'checkCollision',slow==1));
        if (skipT || chk.torqueOk) && chk.velOk && chk.accOk && chk.jointOk, good=true; break; end
    end
    if ~good, lastStatus='infeasible_torque'; continue; end
    chk=ext_check_trajectory(tr,ctx,world,m,cfg,struct('mass',mass,'checkCollision',true));
    res.status='ok'; res.traj=tr; res.qGoal=qg; res.path=path; res.slow=slow; res.check=chk; return;
end
if anyFree, res.status=lastStatus; else, res.status='goal_in_collision'; end
end
function v=getd(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
