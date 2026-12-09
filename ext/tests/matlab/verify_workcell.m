function report = verify_workcell(outFile)
%VERIFY_WORKCELL MATLAB R2026a verification of the extension against the REAL rigidBodyTree plant and Simulink.
% Executed by the user in MATLAB R2026a Update 5 (5 PASS, 2 FAIL; see ext/docs/VERIFICATION_STATUS.md). Run it from the project root:
%   addpath('ext/tests/matlab'); report = verify_workcell();
% It writes results/extension/matlab_verification.json. Each check records PASS/FAIL/ERROR; nothing is assumed.
root=fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
if nargin<1, outFile=fullfile(root,'results','extension','matlab_verification.json'); end
cwd=pwd; cleanup=onCleanup(@() cd(cwd)); cd(root);
addpath(fullfile(root,'ext','simulink')); cfg=init_workcell(); m=xarm6_model(root); checks=struct('name',{},'status',{},'detail',{});
    function add(n,s,d), checks(end+1)=struct('name',n,'status',s,'detail',d); fprintf('%-6s %s | %s\n',s,n,d); end
try, report.matlab=version; catch, end
% 1 FK vs getTransform
try
    ext_rng('seed',3); e=0; rb=load_project_robot(cfg,0,1,1);
    for k=1:20, q=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); T=getTransform(rb,q,'link6'); F=xarm6_fk(m,q); e=max(e,max(max(abs(T(1:3,:)-F(1:3,:,6))))); end
    add('FK vs rigidBodyTree getTransform',tf(e<1e-9),sprintf('max diff %.2e',e));
catch err, add('FK vs rigidBodyTree getTransform','ERROR',err.message); end
% 2 dynamics vs inverseDynamics, both payload conventions
try
    for conv={'as_implemented','physical'}
        mm=xarm6_payload_convention(m,conv{1}); ext_rng('seed',4); e=0;
        for mass=[0 2 4], rb=load_project_robot(cfg,mass,1,1);
            for k=1:10, q=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); dq=ext_rng('normal',6); a=ext_rng('normal',6);
                e=max(e,norm(inverseDynamics(rb,q,dq,a)-xarm6_dynamics('inverse',mm,q,dq,a,mass),inf)); end
        end
        add(['inverseDynamics vs xarm6_dynamics (' conv{1} ')'],tf(e<1e-6),sprintf('max |diff| %.2e N*m',e));
    end
catch err, add('inverseDynamics comparison','ERROR',err.message); end
% 3 plant mass-affinity used by ext_plant_sfun vs forwardDynamics of a robot with that mass
try
    p=workcell_context('get','plant'); ext_rng('seed',5); e=0;
    for mass=[0.7 2.2 3]
        rb=load_project_robot(cfg,mass,1,1);
        for k=1:6
            q=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); dq=ext_rng('normal',6); tau=5*ext_rng('normal',6);
            M0=massMatrix(p.base,q); M1=massMatrix(p.unit,q); M=M0+mass*(M1-M0);
            h=inverseDynamics(p.base,q,dq,zeros(6,1))+mass*(inverseDynamics(p.unit,q,dq,zeros(6,1))-inverseDynamics(p.base,q,dq,zeros(6,1)));
            e=max(e,norm(M\(tau-h)-forwardDynamics(rb,q,dq,tau),inf));
        end
    end
    add('plant mass-affine acceleration vs forwardDynamics',tf(e<1e-6),sprintf('max |ddq diff| %.2e rad/s^2',e));
catch err, add('plant mass-affine check','ERROR',err.message); end
% 4 headless Cartesian move through the real model (CART mode, GO on)
try
    run_ctrl=@(sel,pay) headless(root,cfg,m,sel,pay);
    for sel=[1 2 3]
        r=run_ctrl(sel,1.5);
        add(sprintf('Simulink Cartesian move, controller %d, payload 1.5 kg',sel),tf(r.tcpErr<0.01 && r.minClr>0 && r.tauRatio<=1.0001),sprintf('TCP err %.4f m, min clearance %.3f m, torque ratio %.2f, est %.2f kg',r.tcpErr,r.minClr,r.tauRatio,r.est));
    end
catch err, add('Simulink headless run','ERROR',err.message); end
report.checks=checks; d=fileparts(outFile); if ~isfolder(d), mkdir(d); end
fid=fopen(outFile,'w'); fprintf(fid,'%s',jsonencode(report,'PrettyPrint',true)); fclose(fid);
end
function s=tf(c), if c, s='PASS'; else, s='FAIL'; end, end
function r=headless(root,cfg,m,sel,pay)
mdl='xarm6_workcell'; build_workcell_model; load_system(mdl);
set_param([mdl '/CART'],'Value','1'); set_param([mdl '/GO'],'Value','1'); set_param([mdl '/MOVE'],'Value','1');
set_param([mdl '/Controller_select'],'Value',num2str(sel)); set_param([mdl '/Payload_true_kg'],'Value',num2str(pay)); set_param(mdl,'StopTime','8');
out=sim(mdl); L=out.workcell_log; v=L.signals.values; x=v(end,1:6)'; T=xarm6_fk(m,x);
r.tcpErr=norm(T(1:3,4,6)-[0.35;0.25;0.25]); r.minClr=min(v(:,12+18+6+2)); r.tauRatio=max(max(abs(v(:,31:36)./repmat(cfg.torqueLimit(:)',size(v,1),1)))); r.est=v(end,45);
close_system(mdl,0);
end
