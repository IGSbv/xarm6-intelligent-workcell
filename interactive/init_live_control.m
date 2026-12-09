function cfg=init_live_control(mdl,cfg)
% Called by the model InitFcn and by the launcher. Resource paths are local.
root=fileparts(fileparts(mfilename('fullpath')));
for folder={'interactive','scripts','config','models'}
    addpath(fullfile(root,folder{1}));
end
if nargin<1, mdl='xarm6_live_control'; end
assert(license('test','Robotics_System_Toolbox') && license('test','SIMULINK'),'Simulink and Robotics System Toolbox licenses are required.');
if nargin<2
    if bdIsLoaded(mdl)
        ws=get_param(mdl,'ModelWorkspace');
        if hasVariable(ws,'liveCfg'), cfg=getVariable(ws,'liveCfg'); else, cfg=live_config(); end
    else, cfg=live_config(); end
end
cfg.root=root;
if ~isfolder(fullfile(root,'results','interactive')), mkdir(fullfile(root,'results','interactive')); end
plant.robot=load_project_robot(cfg,cfg.plant.payloadMass,cfg.plant.massScale,cfg.plant.inertiaScale);
plant.cfg=cfg;
controller.robot=load_project_robot(cfg,cfg.controller.nominalPayload);
controller.cfg=struct('Ts',cfg.Ts,'controller',cfg.controller,'friction',cfg.friction);
physicalLower=zeros(6,1); physicalUpper=physicalLower; j=0;
for k=1:plant.robot.NumBodies
    joint=plant.robot.Bodies{k}.Joint;
    if ~strcmp(joint.Type,'fixed'), j=j+1; physicalLower(j)=joint.PositionLimits(1); physicalUpper(j)=joint.PositionLimits(2); end
end
assert(j==6 && all(cfg.interactive.lower>physicalLower & cfg.interactive.upper<physicalUpper));
cfg.interactive.physicalLower=physicalLower; cfg.interactive.physicalUpper=physicalUpper;
live_context('set','plant',plant); live_context('set','controller',controller);
live_context('set','reference',cfg); live_context('set','viewer',cfg);
if bdIsLoaded(mdl)
    ws=get_param(mdl,'ModelWorkspace'); ws.DataSource='Model File';
    assignin(ws,'liveCfg',cfg); assignin(ws,'Ts',cfg.Ts); assignin(ws,'torqueLimit',cfg.torqueLimit);
end
end
