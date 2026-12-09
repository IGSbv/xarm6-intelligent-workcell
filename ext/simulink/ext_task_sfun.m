function ext_task_sfun(block)
% Task manager block: Cartesian/joint goals -> collision-aware plan -> reference; obstacle events.
% Same ext_task code that the Octave surrogate simulator tests. exercised headless in MATLAB R2026a.
% Inputs: 1 x(12) measured state; 2 cmd(17) = [targets_deg(6); xyz(3); MOVE HOME CART GO OBST; obstXYZ(3)].
% Outputs: 1 ref(18); 2 status(8) = [stateCode; minClearance_m; trackErr_deg; planStatusCode; replans; slow; hasTraj; reserved].
cfg=workcell_context('get','cfg');
block.NumDialogPrms=0; block.NumInputPorts=2; block.NumOutputPorts=2; block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions=12; block.InputPort(2).Dimensions=17; for k=1:2, block.InputPort(k).DirectFeedthrough=false; end
block.OutputPort(1).Dimensions=18; block.OutputPort(2).Dimensions=8; block.SampleTimes=[cfg.Ts 0];
block.RegBlockMethod('Start',@start); block.RegBlockMethod('Outputs',@outputs); block.RegBlockMethod('Update',@update);
end
function start(~)
cfg=workcell_context('get','cfg'); m=workcell_context('get','m');
task=ext_task('init',[],m,cfg,cfg.q0,struct('world',ext_world('default'),'payloadGeom',1,'settle',0.5));
workcell_context('set','task',task); workcell_context('set','last',struct('cmd',[],'ref',[cfg.q0;zeros(12,1)],'obstOn',false,'pend',inf,'obstPose',[0;0;0],'goalQ',cfg.q0,'clr',9.99,'pendWorld',[]));
end
function outputs(block)
L=workcell_context('get','last'); task=workcell_context('get','task'); x=block.InputPort(1).Data;
block.OutputPort(1).Data=L.ref; codes={'IDLE','EXECUTING','SETTLING','DONE','DECELERATING','REPLANNING','HOLDING','FAILED','REJECTED'};
sc=find(strcmp(codes,task.st),1); if isempty(sc), sc=0; end
block.OutputPort(2).Data=[sc; L.clr; max(abs(x(1:6)-L.ref(1:6)))*180/pi; plan_code(task.lastStatus); task.replans; slow_of(task); double(~isempty(task.traj)); 0];
end
function update(block)
cfg=workcell_context('get','cfg'); m=workcell_context('get','m'); task=workcell_context('get','task'); L=workcell_context('get','last');
u=block.InputPort(2).Data; x=block.InputPort(1).Data; prev=L.cmd; deg=pi/180;
tg=u(1:6)*deg; xyz=u(7:9); move=u(10)>0.5; home=u(11)>0.5; cart=u(12)>0.5; go=u(13)>0.5; obst=u(14)>0.5; op=u(15:17);
if isempty(prev), prev=u; prev(10)=0; prev(11)=0; prev(13)=0; prev(14)=0; prev(1:6)=u(1:6); end
% --- obstacle (movable box): appear/move -> perception update after cfg.ext.detectionDelay ---
w=task.world;
if obst && (~L.obstOn || any(abs(op-L.obstPose)>1e-3))
    if ~any(strcmp({w.obstacles.id},'dyn')), w=ext_world('add_box',w,'dyn',op,[0.04;0.04;0.15],0); else, w=ext_world('move',w,'dyn',op); w=ext_world('activate',w,'dyn',true); end
    L.pend=task.time+cfg.ext.detectionDelay; L.pendWorld=w; L.obstOn=true; L.obstPose=op; workcell_context('set','truth_world',w);
elseif ~obst && L.obstOn && any(strcmp({w.obstacles.id},'dyn'))
    w=ext_world('activate',w,'dyn',false); L.pend=task.time+cfg.ext.detectionDelay; L.pendWorld=w; L.obstOn=false;
end
if task.time>=L.pend, task=ext_task('world',task,L.pendWorld); L.pend=inf; end
% --- goals / hold (rising edges); original joint sliders, HOME, MOVE/HOLD preserved ---
if ~move && prev(10)>0.5, task=ext_task('hold',task); end
if move && home && prev(11)<0.5, task=ext_task('goto',task,struct('q',cfg.q0)); L.goalQ=cfg.q0;
elseif move && ~home && ~cart && (any(abs(u(1:6)-prev(1:6))>0.25) || prev(10)<0.5), task=ext_task('goto',task,struct('q',tg));
elseif move && cart && go && prev(13)<0.5, task=ext_task('goto',task,struct('p',xyz,'R',[])); end
[task,ref]=ext_task('step',task,cfg.Ts);
ctx=ext_collision_ctx(m,ext_root(),struct('padding',0,'payload',1)); [c,~]=ext_clearance(ctx,task.world,x(1:6),true);
L.ref=ref; L.cmd=u; L.clr=min(c,9.99); workcell_context('set','task',task); workcell_context('set','last',L);
end
function c=plan_code(s), names={'','ok','ik_unreachable','ik_near_singular','ik_violates_joint_limits','ik_no_convergence','start_in_collision','goal_in_collision','no_path','infeasible_static_torque','infeasible_torque','already_at_goal'}; c=find(strcmp(names,s),1)-1; if isempty(c), c=-1; end, end
function s=slow_of(task), s=1; if ~isempty(task.lastPlan) && isfield(task.lastPlan,'slow'), s=task.lastPlan.slow; end, end
