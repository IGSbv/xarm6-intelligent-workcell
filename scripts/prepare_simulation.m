function prepare_simulation(cfg,mode,nom)
% Set isolated contexts. No ground truth crosses the controller boundary.
cfg.root=fileparts(fileparts(mfilename('fullpath')));
if nargin<3
    nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
end
ctrl.cfg=struct('Ts',cfg.Ts,'controller',cfg.controller,'sensor',cfg.sensor,...
    'estimator',cfg.estimator,'friction',cfg.friction);
ctrl.nom=nom; ctrl.q0=cfg.q0; ctrl.mode=mode;
rng(cfg.seed,'twister');
n=ceil(cfg.duration/cfg.Ts)+2;
ctrl.noise=[cfg.sensor.encoderNoiseStd*randn(n,6),...
    cfg.sensor.velocityNoiseStd*randn(n,6),cfg.sensor.torqueNoiseStd*randn(n,6)];
plant.robot=load_project_robot(cfg,cfg.plant.payloadMass,cfg.plant.massScale,cfg.plant.inertiaScale);
plant.q0=cfg.q0; plant.friction=cfg.friction; plant.frictionScale=cfg.plant.frictionScale;
simulation_context('set','controller',ctrl);
simulation_context('set','plant',plant);
simulation_context('set','reference',cfg);
mdl='six_dof_control';
if bdIsLoaded(mdl)
    ws=get_param(mdl,'ModelWorkspace');
    assignin(ws,'Ts',cfg.Ts); assignin(ws,'torqueLimit',cfg.torqueLimit);
    set_param(mdl,'StopTime',num2str(cfg.duration,17),'FixedStep',num2str(cfg.solver.step,17),'Solver',cfg.solver.name);
end
end
