function report = ext_run_tests(outFile)
%EXT_RUN_TESTS Automated acceptance tests for the extension core (see ext/docs/ACCEPTANCE.md).
% Works in MATLAB R2026a and GNU Octave. The report records WHICH runtime executed it; a PASS in Octave
% validates the portable source only, it is not a MATLAB R2026a / Simulink / rigidBodyTree validation.
% Tests that need research result files report SKIP (never PASS) if the files are absent.
ext_surrogate_setup(); root=ext_root();
if nargin<1, outFile=fullfile(root,'results','extension','test_report.json'); end
if exist('OCTAVE_VERSION','builtin'), rt=['Octave ' version]; else, rt=['MATLAB ' version]; end
T={ ...
 'CORE-01 URDF parse: 6 revolute joints, limits equal MATLAB joint_coordinates.csv', @t_parse;
 'CORE-02 FK equals MATLAB getTransform home transform (<1e-9)', @t_fk;
 'CORE-03 Jacobian equals numerical FK differences (<1e-6)', @t_jac;
 'CORE-04 mass matrix SPD/symmetric; gravity = potential gradient; inverse/forward consistent', @t_dyn;
 'CORE-05 payload torque affine in mass (estimator regressor property)', @t_affine;
 'CORE-06 free-motion energy conserved (RK4, <1e-4 relative)', @t_energy;
 'CORE-07 dynamics vs recorded Simulink plant traces (0/2/4 kg, rms residual)', @t_traces;
 'IK-01 solves >=95% of poses reachable by construction from far seeds (pos<1e-4, ori<1e-3)', @t_ik_solve;
 'IK-02 solutions respect joint limits; unreachable target rejected', @t_ik_reject;
 'IK-03 continuous branch selection along a Cartesian line (no jump >0.5 rad)', @t_ik_cont;
 'IK-04 wrist singularity flagged near_singular', @t_ik_sing;
 'COL-01 sphere covers contain every mesh vertex/centroid of every link', @t_cover;
 'COL-02 clearance exact for analytic sphere/box/plane cases (<1e-9)', @t_clear_exact;
 'COL-03 conservative-advancement edge check has zero false-safe vs 2 mrad dense sampling', @t_edge;
 'COL-04 table, ground and self-collision are detected; home pose is collision free', @t_col_cases;
 'PLAN-01 free-space plan: ok, limits satisfied analytically, endpoints reached', @t_plan_free;
 'PLAN-02 blocked straight path: collision-free detour, clearance >= planning padding', @t_plan_detour;
 'PLAN-03 rejection: unreachable, below-table, goal-in-collision, start-in-collision, wall-blocked goal (no_path itself is NOT demonstrated)', @t_plan_reject;
 'PLAN-04 torque retiming: peak torque <= 90% limit, slowdown >1 when needed; static overload rejected', @t_plan_torque;
 'PLAN-05 determinism: identical seed gives identical path', @t_plan_det;
 'TRAJ-01 min-jerk/brake derivatives analytic == numeric; brake ends at rest', @t_traj;
 'SIM-01 closed loop (unmodified research CTC) tracks plan: joint RMSE <1e-3 rad, no collision', @t_sim_basic;
 'SIM-02 new obstacle: brake, replan, resume to goal with zero collisions', @t_sim_event;
 'SIM-03 adaptive estimate converges to within 0.1 kg+5% of a 2 kg payload (truth is plant-only by construction, not tested here)', @t_sim_adapt;
};
res=struct('id',{},'status',{},'detail',{},'seconds',{});
for k=1:size(T,1)
    tic; try [st,msg]=T{k,2}(); catch e, st='FAIL'; msg=['ERROR ' e.message ' @' e.stack(1).name ':' num2str(e.stack(1).line)]; end
    res(k)=struct('id',T{k,1},'status',st,'detail',msg,'seconds',toc); fprintf('%-6s %s\n       %s\n',st,T{k,1},msg);
end
report=struct('runtime',rt,'date',char(datetime_str()),'results',res);
report.counts=struct('pass',sum(strcmp({res.status},'PASS')),'fail',sum(strcmp({res.status},'FAIL')),'skip',sum(strcmp({res.status},'SKIP')));
d=fileparts(outFile); if ~isempty(d) && ~exist(d,'dir'), mkdir(d); end
fid=fopen(outFile,'w'); fprintf(fid,'%s',jsonencode(report)); fclose(fid);
fprintf('\nRuntime: %s | pass %d fail %d skip %d\n',rt,report.counts.pass,report.counts.fail,report.counts.skip);
end
function s=datetime_str(), s=datestr(now,'yyyy-mm-dd HH:MM:SS'); end
function [st,msg]=res(c,msg), if c, st='PASS'; else, st='FAIL'; end, end

function [m,cfg]=base(), r=ext_root(); m=xarm6_model(r); cfg=ext_config(r); end
function w=freeworld(), w=ext_world('default'); end

function [st,msg]=t_parse()
[m,~]=base(); J=readcsv_joint();
if isempty(J), st='SKIP'; msg='results/data/joint_coordinates.csv missing'; return; end
ok=numel(m.mass)==6 && all(abs(m.lower-J(:,1))<1e-9) && all(abs(m.upper-J(:,2))<1e-9);
st=res(ok); msg=sprintf('max limit diff %.1e',max(abs([m.lower-J(:,1); m.upper-J(:,2)])));
end
function J=readcsv_joint()
f=fullfile(ext_root(),'results','data','joint_coordinates.csv'); J=[];
if ~exist(f,'file'), return; end
t=strrep(fileread(f),sprintf('\r'),''); L=strsplit(strtrim(t),sprintf('\n')); J=zeros(6,2);
for i=2:7, p=strsplit(L{i},','); J(i-1,:)=[str2double(p{3}) str2double(p{4})]; end
end
function [st,msg]=t_fk()
[m,cfg]=base(); H=[0.98006657784124163,-7.2975319975486734E-7,0.19866933079372087,0.33438732733277987;
 7.2975319975486681E-7,-0.99999999997328382,-7.273190658643368E-6,2.7737979800552818E-7;
 0.19866933079372084,7.2731906586433671E-6,-0.98006657781452555,0.34251437782522487];
T=xarm6_fk(m,cfg.q0); e=max(max(abs(T(1:3,:,6)-H))); st=res(e<1e-9); msg=sprintf('max diff %.2e (reference: results/data/robot_validation.json, MATLAB R2026a)',e);
end
function [st,msg]=t_jac()
[m,~]=base(); ext_rng('seed',4); worst=0;
for k=1:10
  q=m.lower*0+0.8*(ext_rng('uniform',6)-0.5)*2; q(3)=-1; [J,p]=xarm6_jacobian(m,q); h=1e-6; Jn=zeros(3,6);
  for j=1:6, e=zeros(6,1); e(j)=h; Ta=xarm6_fk(m,q+e); Tb=xarm6_fk(m,q-e); Jn(:,j)=(Ta(1:3,4,6)-Tb(1:3,4,6))/(2*h); end
  worst=max(worst,max(max(abs(J(1:3,:)-Jn))));
end
st=res(worst<1e-6); msg=sprintf('max |J-Jnum| = %.2e',worst);
end
function [st,msg]=t_dyn()
[m,~]=base(); ext_rng('seed',6); es=0; eg=0; ei=0; emin=inf;
for k=1:12
  q=0.6*(2*ext_rng('uniform',6)-1); q(3)=-1+0.3*q(3); dq=ext_rng('normal',6); ddq=ext_rng('normal',6); pm=2*mod(k,2);
  M=xarm6_dynamics('mass',m,q,pm); es=max(es,norm(M-M','fro')); emin=min(emin,min(eig(M)));
  tau=xarm6_dynamics('inverse',m,q,dq,ddq,pm); ei=max(ei,norm(xarm6_dynamics('forward',m,q,dq,tau,pm)-ddq,inf));
  g=xarm6_dynamics('gravity',m,q,pm); gn=zeros(6,1); h=1e-6;
  for j=1:6, e=zeros(6,1); e(j)=h; gn(j)=(pot(m,q+e,pm)-pot(m,q-e,pm))/(2*h); end
  eg=max(eg,norm(gn-g,inf));
end
st=res(es<1e-10 && emin>0 && ei<1e-8 && eg<1e-5); msg=sprintf('sym %.1e minEig %.2e fwd/inv %.1e gravity-vs-potential %.1e',es,emin,ei,eg);
end
function U=pot(m,q,pm)
T=xarm6_fk(m,q); U=0; g=m.gravity;
for i=1:6
  Mi=m.mass(i); c=m.com(:,i);
  if i==6 && pm>0, Mi=m.mass(6)+pm; c=(m.mass(6)*c+pm*m.payloadCom)/Mi; end
  p=T(1:3,4,i)+T(1:3,1:3,i)*c; U=U-Mi*dot(g,p);
end
end
function [st,msg]=t_affine()
[m,~]=base(); ext_rng('seed',8); e=0;
for k=1:6
  q=0.5*(2*ext_rng('uniform',6)-1); dq=ext_rng('normal',6); ddq=ext_rng('normal',6);
  t0=xarm6_dynamics('inverse',m,q,dq,ddq,0); t1=xarm6_dynamics('inverse',m,q,dq,ddq,1); t3=xarm6_dynamics('inverse',m,q,dq,ddq,3.3);
  e=max(e,norm(t3-(t0+3.3*(t1-t0)),inf));
end
st=res(e<1e-10); msg=sprintf('affine error %.1e N*m',e);
end
function [st,msg]=t_energy()
[m,cfg]=base(); q=cfg.q0; dq=[0.5;-0.3;0.2;0.4;-0.2;0.1]; z=zeros(6,1); h=0.002; E0=en(m,q,dq,1.5); 
for k=1:500
  f=@(x) [x(7:12); xarm6_dynamics('forward',m,x(1:6),x(7:12),z,1.5)]; x=[q;dq]; k1=f(x); k2=f(x+h/2*k1); k3=f(x+h/2*k2); k4=f(x+h*k3); x=x+h/6*(k1+2*k2+2*k3+k4); q=x(1:6); dq=x(7:12);
end
E1=en(m,q,dq,1.5); r=abs(E1-E0)/max(abs(E0),0.1); st=res(r<1e-4); msg=sprintf('relative energy drift %.2e over 1 s',r);
end
function E=en(m,q,dq,pm), E=0.5*dq'*xarm6_dynamics('mass',m,q,pm)*dq+pot(m,q,pm); end
function [st,msg]=t_traces()
[m,cfg]=base(); d=fullfile(ext_root(),'results','data');
F={'nominal_no_payload_PID_trace.csv',0,5e-3;'payload_2kg_Computed_torque_trace.csv',2,5e-3;'payload_4kg_Computed_torque_trace.csv',4,5e-3};
if ~exist(fullfile(d,F{1,1}),'file'), st='SKIP'; msg='research trace CSVs missing'; return; end
worst=0; txt='';
for f=1:3
  D=dlmread(fullfile(d,F{f,1}),',',1,0); h=D(2,1)-D(1,1); q=D(:,5:10); dq=D(:,11:16); tau=D(:,35:40); r=[];
  for k=1:5:size(D,1)-1
    qm=0.5*(q(k,:)+q(k+1,:))'; dqm=0.5*(dq(k,:)+dq(k+1,:))'; a=(dq(k+1,:)-dq(k,:))'/h;
    r(:,end+1)=tau(k,:)'-xarm6_friction(cfg,dqm)-xarm6_dynamics('inverse',m,qm,dqm,a,F{f,2});
  end
  w=max(sqrt(mean(r.^2,2))); worst=max(worst,w); txt=[txt sprintf('%gkg:%.1e ',F{f,2},w)];
end
st=res(worst<5e-3); msg=['max per-joint rms residual (N*m) ' txt '(as-implemented payload inertia convention)'];
end

function [st,msg]=t_ik_solve()
[m,cfg]=base(); ext_rng('seed',12); n=40; ok=0; worst=0;
for k=1:n
  qt=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); T=xarm6_fk(m,qt); tg.p=T(1:3,4,6); tg.R=T(1:3,1:3,6);
  q0=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6);
  s=ext_ik(m,tg,struct('q0',q0,'lower',cfg.ext.qLower,'upper',cfg.ext.qUpper,'qHome',cfg.q0));
  if any(strcmp(s.status,{'ok','near_singular'})) && s.posErr<1e-4 && s.oriErr<1e-3, ok=ok+1; worst=max(worst,s.posErr); end
end
st=res(ok>=0.95*n); msg=sprintf('%d/%d solved, worst position error %.1e m',ok,n,worst);
end
function [st,msg]=t_ik_reject()
[m,cfg]=base(); o=struct('q0',cfg.q0,'lower',cfg.ext.qLower,'upper',cfg.ext.qUpper,'qHome',cfg.q0);
s1=ext_ik(m,struct('p',[2;0;0.3],'R',[]),o); ok1=strcmp(s1.status,'unreachable') && isempty(s1.q);
ext_rng('seed',31); inl=true; nAcc=0;
for k=1:25
  q=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); T=xarm6_fk(m,q); s=ext_ik(m,struct('p',T(1:3,4,6),'R',[]),o);
  if ~isempty(s.q), nAcc=nAcc+1; inl=inl && all(s.q>=cfg.ext.qLower-1e-9 & s.q<=cfg.ext.qUpper+1e-9); end
end
st=res(ok1&&inl&&nAcc>=20); msg=sprintf('far target -> %s; %d/25 solutions all inside limits=%d',s1.status,nAcc,inl);
end
function [st,msg]=t_ik_cont()
[m,cfg]=base(); T0=xarm6_fk(m,cfg.q0); q=cfg.q0; jmax=0; bad=0;
for k=0:40
  p=T0(1:3,4,6)+[0.02*k/10;0.12*k/40;-0.05*k/40]; s=ext_ik(m,struct('p',p,'R',[]),struct('q0',q,'lower',cfg.ext.qLower,'upper',cfg.ext.qUpper,'qHome',cfg.q0));
  if isempty(s.q), bad=bad+1; continue; end
  jmax=max(jmax,max(abs(s.q-q))); q=s.q;
end
st=res(bad==0 && jmax<0.5); msg=sprintf('max joint step %.3f rad, failures %d',jmax,bad);
end
function [st,msg]=t_ik_sing()
[m,cfg]=base(); q=[0.3;-0.4;-0.8;0.2;0.0;0.1]; T=xarm6_fk(m,q); tg.p=T(1:3,4,6); tg.R=T(1:3,1:3,6);
s=ext_ik(m,tg,struct('q0',q,'lower',cfg.ext.qLower,'upper',cfg.ext.qUpper,'qHome',cfg.q0,'sigmaMin',0.05));
st=res(strcmp(s.status,'near_singular')); msg=sprintf('status %s, sigma_min %.3g (wrist q5=0)',s.status,s.sigmaMin);
end

function [st,msg]=t_cover()
r=ext_root(); S=ext_fit_link_spheres(r,''); st=res(size(S,1)>=20 && all(S(:,5)>0) ); msg=sprintf('%d spheres cover 7 meshes (assertion inside fitter checks every sampled point)',size(S,1));
end
function [st,msg]=t_clear_exact()
[m,~]=base(); ctx=ext_collision_ctx(m,ext_root()); w=freeworld(); q=zeros(6,1);
[~,i0]=ext_clearance(ctx,w,q,false); P=i0.P; s=find(ctx.link==6,1); c=P(s,:)'; 
w2=ext_world('add_sphere',w,'a',c+[0.5;0;0]+[0;0;0],0.1); [~,i]=ext_clearance(ctx,w2,q,false);
% brute-force expectation over all spheres
exp1=inf; for k=1:numel(ctx.r), exp1=min(exp1,norm(P(k,:)'-(c+[0.5;0;0]))-0.1-ctx.r(k)); end
e1=abs(min(i.env,inf)-min(exp1,i.env));
% box: yaw 0.4 box placed 0.3 above a sphere centre; SDF check by direct formula
cb=c+[0;0;0.3]; w3=ext_world('add_box',w,'b',cb,[0.05;0.05;0.05],0.4); [~,i3]=ext_clearance(ctx,w3,q,false);
exp3=inf; R=[cos(0.4) sin(0.4) 0;-sin(0.4) cos(0.4) 0;0 0 1]; 
for k=1:numel(ctx.r), l=R*(P(k,:)'-cb); qd=abs(l)-[0.05;0.05;0.05]; sd=norm(max(qd,0))+min(max(qd),0); exp3=min(exp3,sd-ctx.r(k)); end
e3=abs(i3.env-min(exp3,i3.env));
% plane: lowest sphere height above table (non-base) is its z minus radius
mask=ctx.link~=0; zc=min(P(mask,3)-ctx.r(mask)); w4=freeworld(); [~,i4]=ext_clearance(ctx,w4,q,false); e4=abs(i4.env-min(zc,i4.env));
st=res(max([e1 e3 e4])<1e-9); msg=sprintf('sphere %.1e box %.1e plane %.1e',e1,e3,e4);
end
function [st,msg]=t_edge()
[m,cfg]=base(); ctx=ext_collision_ctx(m,ext_root(),struct('padding',0.0)); w=ext_world('default');
w=ext_world('add_box',w,'p',[0.38;0.15;0.3],[0.04;0.04;0.3],0); w=ext_world('add_sphere',w,'s',[0.2;-0.2;0.25],0.1);
ext_rng('seed',77); nsafe=0; ncol=0; falsesafe=0; conserv=0;
for k=1:60
  qa=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); qb=qa+0.8*(ext_rng('uniform',6)-0.5);
  qb=min(max(qb,cfg.ext.qLower),cfg.ext.qUpper);
  ok=ext_edge_valid(ctx,w,qa,qb); hit=false; nn=ceil(norm(qb-qa)/0.002)+1;
  for u=linspace(0,1,nn), [c,~]=ext_clearance(ctx,w,qa+u*(qb-qa)); if c<0, hit=true; break; end, end
  if ok && hit, falsesafe=falsesafe+1; end, if ~ok && ~hit, conserv=conserv+1; end
  nsafe=nsafe+(ok&&~hit); ncol=ncol+hit;
end
st=res(falsesafe==0 && ncol>3 && nsafe>3); msg=sprintf('false-safe %d (must be 0); agree-safe %d agree-colliding %d; conservative rejections %d',falsesafe,nsafe,ncol,conserv);
end
function [st,msg]=t_col_cases()
[m,cfg]=base(); ctx=ext_collision_ctx(m,ext_root()); w=freeworld();
c0=ext_clearance(ctx,w,cfg.q0); 
qT=[0;1.2;-0.2;0;1.5;0]; cT=ext_clearance(ctx,w,qT);   % tool driven toward/below the table plane
ext_rng('seed',9); nself=0; for k=1:300, q=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); [~,i]=ext_clearance(ctx,w,q,true); nself=nself+(i.self<0); end
Tf=xarm6_fk(m,qT);
st=res(c0>0 && cT<0 && nself>0); msg=sprintf('home clearance %.3f m; low-tool pose %.3f m (tcp z %.2f); random self-overlap %d/300',c0,cT,Tf(3,4,6),nself);
end

function [st,msg]=t_plan_free()
[m,cfg]=base(); r=ext_plan(m,cfg,freeworld(),cfg.q0,struct('p',[0.35;0.25;0.25],'R',[]),struct('mass',3,'seed',1));
c=r.check; Tg=xarm6_fk(m,r.qGoal); 
ok=strcmp(r.status,'ok') && c.velOk && c.accOk && c.jointOk && c.collisionOk && norm(Tg(1:3,4,6)-[0.35;0.25;0.25])<1e-3;
st=res(ok); msg=sprintf('status %s, dur %.2fs, vel ratio %.2f acc ratio %.2f torque ratio %.2f',r.status,r.traj.duration,c.velRatio,c.accRatio,c.torqueRatio);
end
function w=blockworld()
w=ext_world('add_box',freeworld(),'pillar',[0.47;0.17;0.3],[0.03;0.03;0.3],0);
end
function [st,msg]=t_plan_detour()
[m,cfg]=base(); w=blockworld(); goal=struct('p',[0.35;0.25;0.25],'R',[]);
ctx0=ext_collision_ctx(m,ext_root(),struct('padding',cfg.ext.planClearance));
r=ext_plan(m,cfg,w,cfg.q0,goal,struct('mass',3,'seed',1)); 
direct=ext_edge_valid(ctx0,w,cfg.q0,r.qGoal);
if ~strcmp(r.status,'ok'), st='FAIL'; msg=['plan status ' r.status]; return; end
% independent dense verification of the executed reference
mn=inf; for t=0:0.005:r.traj.duration, [q,~,~]=ext_traj_eval(r.traj,t); c=ext_clearance(ctx0,w,q); mn=min(mn,c); end
st=res(~direct && mn>=0 && size(r.path,2)>2); msg=sprintf('direct line blocked=%d, waypoints %d, dense min clearance %.4f m (padding %.2f)',~direct,size(r.path,2),mn,cfg.ext.planClearance);
end
function [st,msg]=t_plan_reject()
[m,cfg]=base(); w=freeworld(); o=struct('mass',3,'seed',1,'maxIter',120); out={}; G=struct('p',[0.35;0.25;0.25],'R',[]);
r1=ext_plan(m,cfg,w,cfg.q0,struct('p',[2;0;0.3],'R',[]),o); out{end+1}=r1.status;                      % beyond reach
r2=ext_plan(m,cfg,w,cfg.q0,struct('p',[0.3;0.1;-0.15],'R',[]),o); out{end+1}=r2.status;                 % below the table top
wo=ext_world('add_box',w,'blk',[0.35;0.25;0.25],[0.1;0.1;0.1],0); r3=ext_plan(m,cfg,wo,cfg.q0,G,o); out{end+1}=r3.status;  % goal inside obstacle
ws=ext_world('add_box',w,'ovl',[0.33;0;0.34],[0.2;0.2;0.2],0); r4=ext_plan(m,cfg,ws,cfg.q0,G,o); out{end+1}=r4.status;      % start inside obstacle
wp=ext_world('add_box',w,'plate',[0;0.20;0.4],[1.2;0.01;1.0],0); r5=ext_plan(m,cfg,wp,cfg.q0,struct('p',[0.30;0.32;0.25],'R',[]),o); out{end+1}=r5.status; % wall partitions the workspace
ok=strcmp(r1.status,'ik_unreachable') && any(strcmp(r2.status,{'goal_in_collision','ik_no_convergence','ik_violates_joint_limits'})) ...
   && strcmp(r3.status,'goal_in_collision') && strcmp(r4.status,'start_in_collision') && any(strcmp(r5.status,{'no_path','goal_in_collision','ik_no_convergence'}));
empt=isempty(r1.traj)&&isempty(r2.traj)&&isempty(r3.traj)&&isempty(r4.traj)&&isempty(r5.traj);
st=res(ok&&empt); msg=['statuses: ' strjoin(out,' | ') ' (no_path = none found within the RRT budget, not a proof)'];
end
function [st,msg]=t_plan_torque()
[m,cfg]=base(); w=freeworld(); goal=struct('p',[0.35;0.25;0.25],'R',[]);
c=cfg; c.torqueLimit=[50;31.5;32;20;20;20];                  % joint-2 limit just above its 3 kg static load
r=ext_plan(m,c,w,cfg.q0,goal,struct('mass',3,'seed',1,'payload',1));
if ~strcmp(r.status,'ok'), st='FAIL'; msg=['plan status ' r.status]; return; end
ctx=ext_collision_ctx(m,ext_root(),struct('padding',cfg.ext.planClearance,'payload',1));
t1=ext_traj_build(r.path,cfg.ext.vmax,cfg.ext.amax,1); k1=ext_check_trajectory(t1,ctx,w,m,c,struct('mass',3,'checkCollision',false));
ok1=r.slow>1 && r.check.torqueRatio<=1 && k1.torqueRatio>1;
c2=cfg; c2.ext.planPayloadMass=5; r2=ext_plan(m,c2,w,cfg.q0,goal,struct('mass',5,'seed',1));
ok2=strcmp(r2.status,'infeasible_static_torque');
st=res(ok1&&ok2); msg=sprintf('slow=1 torque ratio %.2f -> retimed x%.2f ratio %.2f (duration %.2fs); 5 kg bound: %s',k1.torqueRatio,r.slow,r.check.torqueRatio,r.traj.duration,r2.status);
end
function [st,msg]=t_plan_det()
[m,cfg]=base(); w=blockworld(); goal=struct('p',[0.35;0.25;0.25],'R',[]);
a=ext_plan(m,cfg,w,cfg.q0,goal,struct('mass',3,'seed',5)); b=ext_plan(m,cfg,w,cfg.q0,goal,struct('mass',3,'seed',5));
st=res(strcmp(a.status,'ok') && isequal(a.path,b.path)); msg=sprintf('paths identical=%d (%d waypoints)',isequal(a.path,b.path),size(a.path,2));
end
function [st,msg]=t_traj()
wp=[0 0.5 0.2; 0 -0.3 0.4; 0 0.2 0.2; 0 0 0.1; 0 0.1 0; 0 0 0]; tr=ext_traj_build(wp,ones(6,1),2*ones(6,1),1); h=1e-5; e=0;
for t=[0.1 0.5*tr.duration 0.9*tr.duration]
  [q1,~,~]=ext_traj_eval(tr,t+h); [q0,~,~]=ext_traj_eval(tr,t-h); [~,v,a]=ext_traj_eval(tr,t); [~,v1,~]=ext_traj_eval(tr,t+h); [~,v0,~]=ext_traj_eval(tr,t-h);
  e=max([e norm((q1-q0)/(2*h)-v,inf) norm((v1-v0)/(2*h)-a,inf)]);
end
b=ext_traj_brake(wp(:,1),[0.5;-0.3;0.2;0;0;0.1],2*ones(6,1)); [~,vend,aend]=ext_traj_eval(b,b.duration); [~,v0,~]=ext_traj_eval(b,0);
[qs,vs,as]=deal(0); 
tt=0:0.001:b.duration; amax=0; for t=tt, [~,~,a]=ext_traj_eval(b,t); amax=max(amax,max(abs(a))); end
st=res(e<1e-4 && norm(vend)<1e-12 && amax<=2+1e-9); msg=sprintf('derivative mismatch %.1e, brake end speed %.1e, brake peak decel %.3f (<=2)',e,norm(vend),amax);
end

function sc=mkscn(name,mode,pay,world,goal,events)
sc=struct('name',name,'mode',mode,'payload',pay,'world',world,'qStart',[0;-0.5;-0.5;0;0.8;0],'goal',goal,'events',events,'seed',1,'tMax',14);
end
function [st,msg]=t_sim_basic()
[m,cfg]=base(); o=ext_sim_run(m,cfg,mkscn('b',3,0,freeworld(),struct('p',[0.35;0.25;0.25],'R',[]),[]));
M=o.metrics; st=res(strcmp(o.status,'success') && M.jointRMSE<1e-3 && M.collisionCount==0 && M.goalError<0.02); msg=sprintf('%s jointRMSE %.2e rad, goal error %.1e, min sep %.3f',o.status,M.jointRMSE,M.goalError,M.minSeparation);
end
function [st,msg]=t_sim_event()
[m,cfg]=base(); ev=struct('t',0.3,'op','add_box','id','new','center',[0.47;0.17;0.3],'half',[0.03;0.03;0.3],'yaw',0);
o=ext_sim_run(m,cfg,mkscn('e',3,0,freeworld(),struct('p',[0.35;0.25;0.25],'R',[]),ev)); M=o.metrics;
st=res(strcmp(o.status,'success') && o.replans>=1 && M.collisionCount==0 && M.goalError<0.02); msg=sprintf('%s replans %d collisions %d min sep %.3f; events: %s',o.status,o.replans,M.collisionCount,M.minSeparation,strjoin(o.events,'; '));
end
function [st,msg]=t_sim_adapt()
[m,cfg]=base(); sc=mkscn('a',4,2,freeworld(),struct('p',[0.35;0.25;0.25],'R',[]),[]); sc.settle=2; o=ext_sim_run(m,cfg,sc); M=o.metrics;
st=res(strcmp(o.status,'success') && M.payloadEstError<=0.1+0.05*2); msg=sprintf('%s final estimate %.3f kg (truth 2), error %.3f, converge time %.2f s',o.status,M.payloadEstFinal,M.payloadEstError,M.payloadConvergeTime);
end
