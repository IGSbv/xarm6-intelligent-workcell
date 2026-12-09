function report = probe_capabilities(outFile,root)
%PROBE_CAPABILITIES Record what this MATLAB installation supports (no output file is present, so it is not shown to have run).
%   report = probe_capabilities();                 % project root is found by searching upward for config/project_config.m
%   report = probe_capabilities(outFile,root);     % explicit override
% Root detection no longer assumes a folder depth: it walks up from this file (then from pwd) until it finds
% config/project_config.m, so the script works from ext/scripts, from the project root, or after being copied.
if nargin<2 || isempty(root), root=find_root(); end
if nargin<1 || isempty(outFile), outFile=fullfile(root,'results','extension','capabilities.json'); end
addpath(fullfile(root,'config'),fullfile(root,'scripts')); addpath(genpath(fullfile(root,'ext')));
if exist('OCTAVE_VERSION','builtin'), rmpath(fullfile(root,'ext','tests','octave_shims')); end
report=struct('matlab',version,'date',char(datetime('now')),'root',root);
lic={'Robotics_System_Toolbox','SIMULINK','Control_Toolbox','Optimization_Toolbox','Navigation_Toolbox','Simscape','Video_and_Image_Processing_Toolbox'};
for k=1:numel(lic), report.license.(lic{k})=license('test',lic{k}); end
fn={'importrobot','inverseDynamics','forwardDynamics','massMatrix','velocityProduct','gravityTorque','getTransform','show','stlread', ...
    'checkCollision','collisionBox','collisionSphere','inverseKinematics','generalizedInverseKinematics','manipulatorRRT','plannerRRT','contopptraj','trapveltraj','jsonencode'};
for k=1:numel(fn), report.exists.(fn{k})=exist(fn{k}); end   % 0 = absent
t=struct();
try, load_system('simulink_hmi_blocks'); t.dashboardBlocks=struct('ok',true,'slider',~isempty(find_system('simulink_hmi_blocks','SearchDepth',1,'Name','Slider'))); catch e, t.dashboardBlocks=struct('ok',false,'msg',e.message); end
try
    cfg=ext_config(root); m=xarm6_model(root); rb=load_project_robot(cfg,0,1,1); t.projectRobot=struct('ok',true,'bodies',rb.NumBodies);
    q=cfg.q0; T=getTransform(rb,q,'link6'); F=xarm6_fk(m,q); t.fkDiff=max(max(abs(T(1:3,:)-F(1:3,:,6))));
    ext_rng('seed',1); e=0; for k=1:10, qq=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); dq=ext_rng('normal',6); a=ext_rng('normal',6);
        e=max(e,norm(inverseDynamics(rb,qq,dq,a)-xarm6_dynamics('inverse',m,qq,dq,a,0),inf)); end
    t.zeroPayloadDynamicsDiff=e;
    rb2=load_project_robot(cfg,2,1,1); mm=xarm6_payload_convention(m,'as_implemented'); mp=xarm6_payload_convention(m,'physical'); e1=0; e2=0;
    for k=1:10, qq=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); dq=ext_rng('normal',6); a=ext_rng('normal',6); r=inverseDynamics(rb2,qq,dq,a);
        e1=max(e1,norm(r-xarm6_dynamics('inverse',mm,qq,dq,a,2),inf)); e2=max(e2,norm(r-xarm6_dynamics('inverse',mp,qq,dq,a,2),inf)); end
    t.payloadConvention=struct('asImplementedDiff',e1,'physicalDiff',e2,'matches',char(ifelse(e1<e2,'as_implemented','physical')));
catch e, t.projectRobot=struct('ok',false,'msg',e.message); end
report.tests=t; d=fileparts(outFile); if ~isfolder(d), mkdir(d); end
fid=fopen(outFile,'w'); fprintf(fid,'%s',jsonencode(report,'PrettyPrint',true)); fclose(fid); disp(jsonencode(report,'PrettyPrint',true));
end
function r=find_root()
for start={fileparts(mfilename('fullpath')),pwd}
    d=start{1};
    for k=1:8
        if isfile(fullfile(d,'config','project_config.m')), r=d; return; end
        p=fileparts(d); if strcmp(p,d), break; end, d=p;
    end
end
error('probe_capabilities:root','Could not find config/project_config.m above %s or %s; pass root explicitly.',mfilename('fullpath'),pwd);
end
function v=ifelse(c,a,b), if c, v=a; else, v=b; end, end
