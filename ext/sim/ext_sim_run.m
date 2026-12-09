function out = ext_sim_run(m,cfg,scn)
%EXT_SIM_RUN Closed-loop surrogate of the workcell task (independent RNE plant, RK4 at Ts).
% Runs the UNMODIFIED research controllers (control_output/control_update) and the extension's
% planner, feasibility checker and task state machine. NOT the Simulink/rigidBodyTree plant; in
% Octave it needs tests/octave_shims on the path (see ext_surrogate_setup).
%  scn: name, mode (1 PID,2 PID+g,3 nominal CTC,4 payload-adaptive), payload (true kg, plant only),
%       world, qStart, goal (.q or .p[/.R]), events (struct array t/op/...), seed, tMax,
%       torqueLimit (optional), replanHold (s), plantFrictionScale, noise (bool)
Ts=cfg.Ts; root=ext_root(); mode=scn.mode; pay=scn.payload;
getf=@(f,d) getfield_default(scn,f,d);
tMax=getf('tMax',20); tauLim=getf('torqueLimit',cfg.torqueLimit(:)); tauLim=tauLim(:);
hold=getf('replanHold',0.2); reactive=getf('reactive',true); settleT=getf('settle',1.0); payChangeT=0; fscale=getf('plantFrictionScale',1); seed=getf('seed',1);
cfgc=cfg; cfgc.torqueLimit=tauLim;
ccfg=struct('Ts',Ts,'controller',cfg.controller,'sensor',cfg.sensor,'estimator',cfg.estimator,'friction',cfg.friction);
nom=ext_make_nominal(m); qStart=scn.qStart(:); 
worldTrue=scn.world; worldKnown=scn.world; pendingKnown=inf; failT=inf;
ctxTrue=ext_collision_ctx(m,root,struct('padding',0,'payload',pay));
ctxPlanB=ext_collision_ctx(m,root,struct('padding',0.5*cfg.ext.planClearance,'payload',pay));
out=struct('name',scn.name,'mode',mode,'payload',pay,'status','','events',{{}},'replansSafe',0,'payChangeT',0);
% ---- task manager (shared with the Simulink workcell block) ----
tk=ext_task('init',[],m,cfgc,qStart,struct('world',worldKnown,'payloadGeom',pay,'planOpts',getf('planOpts',struct()),...
    'reactive',reactive,'hold',hold,'settle',settleT,'cachedPlan',getf('plan',[]),'seed',seed));
tic; tk=ext_task('goto',tk,scn.goal); out.planWallS=toc; out.plan=tk.lastPlan;
if strcmp(tk.st,'REJECTED')
    out.status=['rejected:' tk.failReason]; out.events=tk.events;
    out=finalize(out,[],cfg,m,pay,ctxTrue,worldTrue,tauLim,Ts,scn); return;
end
qGoal=tk.qGoal; q=qStart; dq=zeros(6,1); cstate=initial_controller_state(qStart,ccfg); tauPrev=zeros(6,1);
n=ceil(tMax/Ts)+2; L.t=zeros(1,n); L.q=zeros(6,n); L.dq=L.q; L.qr=L.q; L.tau=L.q; L.cmd=L.q; L.mhat=zeros(1,n);
L.pay=zeros(1,n); L.clr=zeros(1,n); L.clrSelf=zeros(1,n); L.st=zeros(1,n); L.p=zeros(3,n); L.pr=zeros(3,n); k=0; t=0; evIdx=1;
events=getf('events',[]); stNames={'EXECUTING','DECELERATING','REPLANNING','SETTLING','DONE','FAILED'}; failT=inf;
while t<tMax
    % ---- scripted events (ground-truth world) and delayed perception ----
    while ~isempty(events) && evIdx<=numel(events) && t>=events(evIdx).t
        e=events(evIdx); evIdx=evIdx+1;
        if strcmp(e.op,'set_payload')   % plant-side change the controller is never told about
            pay=e.mass; payChangeT=t; ctxTrue=ext_collision_ctx(m,root,struct('padding',0,'payload',pay)); out.events{end+1}=sprintf('t=%.2f payload -> %.2f kg (unannounced)',t,pay);
        else
            worldTrue=apply_event(worldTrue,e); pendingKnown=t+cfg.ext.detectionDelay; out.events{end+1}=sprintf('t=%.2f %s %s',t,e.op,e.id);
        end
    end
    if t>=pendingKnown, worldKnown=worldTrue; pendingKnown=inf; tk=ext_task('world',tk,worldKnown); end
    [tk,ref]=ext_task('step',tk,Ts); st=tk.st;
    if any(strcmp(st,{'DONE'})), break; end
    if any(strcmp(st,{'FAILED','REJECTED'})) && failT==inf, failT=t; out.failReason=tk.failReason; end
    if t-failT>0.5, break; end
    qr=ref(1:6);
    % ---- measurement (optional research-style sensor noise), controller, actuator limit ----
    qm=q; dqm=dq; tnoise=zeros(6,1);
    if getf('noise',false)
        z=ext_rng('normal',18); qm=q+cfg.sensor.encoderNoiseStd*z(1:6); dqm=dq+cfg.sensor.velocityNoiseStd*z(7:12); tnoise=cfg.sensor.torqueNoiseStd*z(13:18);
    end
    cmd=control_output(mode,qm,dqm,ref,cstate,nom,ccfg); tau=min(max(cmd,-tauLim),tauLim);
    cstate=control_update(mode,qm,dqm,tauPrev,ref,cstate,nom,ccfg,tauPrev+tnoise);
    % ---- log (state before the plant step) ----
    k=k+1; [~,info]=ext_clearance(ctxTrue,worldTrue,q,true); Tq=xarm6_fk(m,q); Tr=xarm6_fk(m,qr);
    L.t(k)=t; L.q(:,k)=q; L.dq(:,k)=dq; L.qr(:,k)=qr; L.tau(:,k)=tau; L.cmd(:,k)=cmd; L.mhat(k)=cstate(25); L.pay(k)=pay;
    L.clr(k)=info.env; L.clrSelf(k)=info.self; sti=find(strcmp(stNames,st),1); if isempty(sti), sti=6; end; L.st(k)=sti;
    L.p(:,k)=Tq(1:3,4,6); L.pr(:,k)=Tr(1:3,4,6);
    % ---- plant (ZOH torque, RK4) ----
    [q,dq]=plant_rk4(m,cfg,q,dq,tau,pay,Ts,fscale);
    tauPrev=tau; t=t+Ts;
end
out.events=[out.events tk.events]; replans=tk.replans; out.plan=tk.lastPlan;
if strcmp(st,'DONE'), out.status='success'; elseif strcmp(st,'FAILED'), out.status=['failed:' out.failReason]; else, out.status='failed:timeout'; end
out.replans=replans; out.replansSafe=replans; out.qGoal=tk.qGoal; out.finalState=st;
L=structfun(@(x) x(:,1:k),L,'UniformOutput',false); out.log=L;
out=finalize(out,L,cfg,m,pay,ctxTrue,worldTrue,tauLim,Ts,scn);
if strcmp(out.status,'success') && out.metrics.goalError>0.03, out.status='failed:goal_not_reached'; end
end

function v=getfield_default(s,f,d), if isfield(s,f) && ~isempty(s.(f)), v=s.(f); else, v=d; end, end

function w=apply_event(w,e)
switch e.op
    case 'add_box', w=ext_world('add_box',w,e.id,e.center,e.half,e.yaw);
    case 'add_sphere', w=ext_world('add_sphere',w,e.id,e.center,e.radius);
    case 'move', w=ext_world('move',w,e.id,e.center);
end
end

function ok=remaining_valid(traj,tTraj,qr0,ctx,world)
ok=true; k0=1; for i=numel(traj.seg):-1:1, if tTraj>=traj.seg(i).t0, k0=i; break; end, end
for i=k0:numel(traj.seg)
    s=traj.seg(i); if strcmp(s.type,'minjerk'), qb=s.qa+s.d; else, qb=s.qa+0.5*s.d*s.T; end
    qa=s.qa; if i==k0, qa=qr0; end
    if ~ext_edge_valid(ctx,world,qa,qb), ok=false; return; end
end
end

function [q,dq]=plant_rk4(m,cfg,q,dq,tau,pm,h,fscale)
f=@(x) [x(7:12); xarm6_dynamics('forward',m,x(1:6),x(7:12),tau-xarm6_friction(cfg,x(7:12),fscale),pm)];
x=[q;dq]; k1=f(x); k2=f(x+0.5*h*k1); k3=f(x+0.5*h*k2); k4=f(x+h*k3);
x=x+h/6*(k1+2*k2+2*k3+k4); q=x(1:6); dq=x(7:12);
end

function out=finalize(out,L,cfg,m,pay,ctx,world,tauLim,Ts,scn)
nan6=nan(6,1); out.metrics=struct('jointRMSE',nan,'cartRMSE',nan,'minSeparation',nan,'minSelfSeparation',nan,'pathLengthJoint',nan,'pathLengthTcp',nan,...
    'completionTime',nan,'peakTorque',nan6,'peakTorqueRatio',nan,'saturationTime',nan,'collisionCount',nan,...
    'payloadEstError',nan,'payloadEstFinal',nan,'payloadConvergeTime',nan,'goalError',nan);
if isempty(L), return; end
mov=L.st<=4; e=L.q(:,mov)-L.qr(:,mov); out.metrics.jointRMSE=sqrt(mean(e(:).^2));
dp=L.p(:,mov)-L.pr(:,mov); out.metrics.cartRMSE=sqrt(mean(sum(dp.^2,1)));
out.metrics.minSeparation=min(L.clr); out.metrics.minSelfSeparation=min(L.clrSelf);
out.metrics.pathLengthJoint=sum(sqrt(sum(diff(L.q,1,2).^2,1))); out.metrics.pathLengthTcp=sum(sqrt(sum(diff(L.p,1,2).^2,1)));
out.metrics.peakTorque=max(abs(L.tau),[],2); out.metrics.peakTorqueRatio=max(out.metrics.peakTorque./tauLim);
sat=any(abs(L.cmd)>repmat(tauLim,1,size(L.cmd,2))+1e-9,1); out.metrics.saturationTime=sum(sat)*Ts;
c=(L.clr<0)|(L.clrSelf<0); out.metrics.collisionCount=sum(diff([0 c])==1);
out.metrics.goalError=norm(L.q(:,end)-out.qGoal);
if strcmp(out.status,'success')
    idx=find(L.st>=4,1,'first'); if isempty(idx), idx=numel(L.t); end; out.metrics.completionTime=L.t(idx);
end
if out.mode==4
    pf=L.pay(end); out.metrics.payloadEstFinal=L.mhat(end); out.metrics.payloadEstError=abs(L.mhat(end)-pf);
    ok=abs(L.mhat-L.pay)<=0.1+0.05*L.pay; t0=out.payChangeT; ix=find(L.t>=t0); bad=find(~ok(ix),1,'last');
    if isempty(bad), out.metrics.payloadConvergeTime=0; elseif bad<numel(ix), out.metrics.payloadConvergeTime=L.t(ix(bad+1))-t0; end
end
end
