function cfg = init_workcell(mdl)
%INIT_WORKCELL Build the workcell runtime context (paths, models, task manager). exercised headless in MATLAB R2026a.
% The controller context deliberately contains NO plant payload; the plant context holds the true payload
% input only as a Simulink signal from the dashboard (ground truth, never routed to a controller).
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
for f={'config','controllers','scripts','models','interactive'}, addpath(fullfile(root,f{1})); end
addpath(genpath(fullfile(root,'ext')));
rmpath(fullfile(root,'ext','tests','octave_shims'));   % Octave-only shim must never shadow inverseDynamics
assert(license('test','Robotics_System_Toolbox') && license('test','SIMULINK'),'Simulink and Robotics System Toolbox are required.');
cfg=ext_config(root); cfg.root=root; m=xarm6_model(root);
base=load_project_robot(cfg,0,1,1); unit=load_project_robot(cfg,1,1,1);   % exactly the research constructor
nom.base=base; nom.unit=unit;
ctrl.cfg=struct('Ts',cfg.Ts,'controller',cfg.controller,'sensor',cfg.sensor,'estimator',cfg.estimator,'friction',cfg.friction);
ctrl.nom=nom; ctrl.q0=cfg.q0; ctrl.noise=zeros(1,18);
workcell_context('clear'); workcell_context('set','controller',ctrl);
plant.base=base; plant.unit=unit; plant.cfg=cfg; plant.q0=cfg.q0; workcell_context('set','plant',plant);
task=ext_task('init',[],m,cfg,cfg.q0,struct('world',ext_world('default'),'payloadGeom',1,'settle',0.5));
workcell_context('set','task',task); workcell_context('set','m',m); workcell_context('set','cfg',cfg);
workcell_context('set','viz',struct('trail',zeros(3,0)));
if nargin>0 && bdIsLoaded(mdl)
    ws=get_param(mdl,'ModelWorkspace'); assignin(ws,'Ts',cfg.Ts); assignin(ws,'torqueLimit',cfg.torqueLimit(:));
end
end
