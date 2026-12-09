function varargout = ext_task(op,task,varargin)
%EXT_TASK Task manager shared by the Octave surrogate simulator and the Simulink workcell block.
%   task = ext_task('init',[],m,cfg,qStart,opts)    opts: payloadGeom (kg>0 attaches payload geometry),
%                                                  planOpts, reactive, hold, settle, world
%   task = ext_task('goto',task,goal)    goal.q | goal.p[,goal.R]. From rest: plan now. While moving:
%                                         smooth brake, then plan to the new goal.
%   task = ext_task('hold',task)         smooth brake and hold (no replan)
%   task = ext_task('world',task,world)  perception update: if the remaining path is now invalid,
%                                         brake, replan and resume only if a valid trajectory exists
%   [task,ref] = ext_task('step',task,Ts) advance Ts seconds; ref = [q;dq;ddq] (18x1)
% States: IDLE EXECUTING SETTLING DONE DECELERATING REPLANNING HOLDING FAILED REJECTED.
% All checks are SIMULATED (no sensors, no certified safety function).
switch op
    case 'init', varargout{1}=do_init(varargin{:});
    case 'goto', varargout{1}=do_goto(task,varargin{1});
    case 'hold', varargout{1}=do_hold(task);
    case 'world', varargout{1}=do_world(task,varargin{1});
    case 'step', [varargout{1},varargout{2}]=do_step(task,varargin{1});
    otherwise, error('ext_task:op','Unknown op %s',op);
end
end

function t=do_init(m,cfg,qStart,o)
t.m=m; t.cfg=cfg; t.holdQ=qStart(:); t.st='IDLE'; t.traj=[]; t.tTraj=0; t.qGoal=[]; t.pending=[]; t.replans=0;
t.world=getd(o,'world',ext_world('default')); t.pay=getd(o,'payloadGeom',0); t.planOpts=getd(o,'planOpts',struct());
t.reactive=getd(o,'reactive',true); t.holdTime=getd(o,'hold',0.2); t.settleT=getd(o,'settle',1.0);
t.goalSpec=[]; t.holdLeft=0; t.settle=0; t.events={}; t.time=0; t.lastStatus=''; t.cached=getd(o,'cachedPlan',[]); t.seed=getd(o,'seed',1);
t.ctxB=ext_collision_ctx(m,ext_root(),struct('padding',0.5*cfg.ext.planClearance,'payload',t.pay)); t.lastPlan=[]; t.failReason='';
end

function t=do_goto(t,goal)
t.goalSpec=goal;   % remembered so replanning can try every IK solution, not only the first one
if any(strcmp(t.st,{'EXECUTING','SETTLING'}))
    t=brake(t); t.pending=goal; log(t,'goto while moving -> braking');
elseif any(strcmp(t.st,{'DECELERATING','REPLANNING'}))
    t.pending=goal;
else
    t=plan_from(t,t.holdQ,goal);
end
end

function t=do_hold(t)
if any(strcmp(t.st,{'EXECUTING','SETTLING'})), t=brake(t); t.pending=[]; t=log(t,'HOLD -> braking'); end
end

function t=do_world(t,w)
t.world=w;
if t.reactive && any(strcmp(t.st,{'EXECUTING','SETTLING'}))
    [qr,dqr]=ext_traj_eval(t.traj,t.tTraj);
    if ~remaining_valid(t.traj,t.tTraj,qr,t.ctxB,w)
        t=brake(t); t.pending=t.goalSpec; t=log(t,'path invalidated by perception update -> braking');
        s=t.traj.seg(1); if ~ext_edge_valid(t.ctxB,w,s.qa,s.qa+0.5*s.d*s.T), t=log(t,'braking path not clear (cannot stop faster)'); end
    end
end
end

function t=brake(t)
[qr,dqr]=ext_traj_eval(t.traj,t.tTraj); t.traj=ext_traj_brake(qr,dqr,t.cfg.ext.amax); t.tTraj=0; t.st='DECELERATING';
end

function t=plan_from(t,qs,goal)
po=struct('payload',t.pay,'mass',t.cfg.ext.planPayloadMass,'seed',t.seed+t.replans);
fn=fieldnames(t.planOpts); for i=1:numel(fn), po.(fn{i})=t.planOpts.(fn{i}); end
if ~isempty(t.cached), r=t.cached; t.cached=[]; else, r=ext_plan(t.m,t.cfg,t.world,qs,goal,po); end
t.lastPlan=r; t.lastStatus=r.status;
if strcmp(r.status,'ok')
    t.traj=r.traj; t.qGoal=r.qGoal; t.tTraj=0; t.st='EXECUTING'; t.settle=0; t.holdQ=qs;
else
    t.st='REJECTED'; t.failReason=r.status; t.holdQ=qs; t=log(t,['plan rejected: ' r.status]);
end
end

function [t,ref]=do_step(t,Ts)
t.time=t.time+Ts;
switch t.st
    case 'DECELERATING'
        if t.tTraj>=t.traj.duration
            t.holdQ=ext_traj_eval(t.traj,t.traj.duration);
            if isempty(t.pending), t.st='HOLDING'; else, t.st='REPLANNING'; t.holdLeft=t.holdTime; end
        end
    case 'REPLANNING'
        t.holdLeft=t.holdLeft-Ts;
        if t.holdLeft<=0
            g=t.pending; t.pending=[]; t.replans=t.replans+1; t.lastReplanT=t.time;
            t=plan_from(t,t.holdQ,g);
            if strcmp(t.st,'EXECUTING'), t=log(t,'replanned, resuming'); else, t.st='FAILED'; t=log(t,['replan failed: ' t.failReason]); end
        end
    case 'EXECUTING'
        if t.tTraj>=t.traj.duration, t.st='SETTLING'; t.settle=0; t.holdQ=ext_traj_eval(t.traj,t.traj.duration); end
    case 'SETTLING'
        t.settle=t.settle+Ts; if t.settle>=t.settleT, t.st='DONE'; end
end
switch t.st
    case {'EXECUTING','DECELERATING'}
        [q,dq,ddq]=ext_traj_eval(t.traj,t.tTraj); ref=[q;dq;ddq]; t.tTraj=t.tTraj+Ts;
    otherwise
        ref=[t.holdQ;zeros(12,1)];
end
end

function ok=remaining_valid(traj,tT,qr0,ctx,world)
ok=true; k0=1; for i=numel(traj.seg):-1:1, if tT>=traj.seg(i).t0, k0=i; break; end, end
for i=k0:numel(traj.seg)
    s=traj.seg(i); if strcmp(s.type,'minjerk'), qb=s.qa+s.d; else, qb=s.qa+0.5*s.d*s.T; end
    qa=s.qa; if i==k0, qa=qr0; end
    if ~ext_edge_valid(ctx,world,qa,qb), ok=false; return; end
end
end
function t=log(t,msg), t.events{end+1}=sprintf('t=%.2f %s',t.time,msg); end
function v=getd(s,f,d), if isfield(s,f) && ~isempty(s.(f)), v=s.(f); else, v=d; end, end
