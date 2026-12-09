function path = build_model(cfg)
% Rebuild the executable normal-mode model using documented R2026a blocks.
if nargin<1, cfg=setup_project(); end
cfg.root=fileparts(fileparts(mfilename('fullpath')));
prepare_simulation(cfg,1);
mdl='six_dof_control';
path=fullfile(cfg.root,'models',[mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl,0); end
if isfile(path)
    load_system(path); Simulink.BlockDiagram.deleteContents(mdl);
else
    new_system(mdl);
end
load_system('simulink');
set_param(mdl,'SolverType','Fixed-step','Solver',cfg.solver.name,...
    'FixedStep',num2str(cfg.solver.step),'StopTime',num2str(cfg.duration),...
    'ReturnWorkspaceOutputs','on','SaveTime','on','TimeSaveName','tout',...
    'SaveOutput','off','SignalLogging','off','AlgebraicLoopMsg','error');
ws=get_param(mdl,'ModelWorkspace');
ws.DataSource='Model File';
assignin(ws,'Ts',cfg.Ts); assignin(ws,'torqueLimit',cfg.torqueLimit);
sf='simulink/User-Defined Functions/Level-2 MATLAB S-Function';
add_block(sf,[mdl '/Reference_and_disturbance'],'FunctionName','reference_sfun','Position',[40 60 190 130]);
add_block(sf,[mdl '/Controller_and_estimator'],'FunctionName','controller_sfun','Position',[300 60 470 160]);
add_block('simulink/Discontinuities/Saturation',[mdl '/Actuator_limits'],...
    'UpperLimit','torqueLimit','LowerLimit','-torqueLimit','Position',[530 65 620 115]);
add_block(sf,[mdl '/Nonlinear_rigid_body_plant'],'FunctionName','plant_sfun','Position',[705 65 865 155]);
add_block('simulink/Discrete/Unit Delay',[mdl '/Previous_applied_torque'],...
    'SampleTime','Ts','InitialCondition','zeros(6,1)','Position',[520 235 620 275]);
add_block('simulink/Signal Routing/Mux',[mdl '/Log_signals'],'Inputs','6','Position',[960 45 965 260]);
add_block('simulink/Sinks/To Workspace',[mdl '/Saved_simulation_data'],...
    'VariableName','simlog','SaveFormat','Structure With Time','SampleTime','Ts',...
    'Position',[1030 125 1175 175]);
add_line(mdl,'Reference_and_disturbance/1','Controller_and_estimator/2','autorouting','on');
add_line(mdl,'Controller_and_estimator/1','Actuator_limits/1','autorouting','on');
add_line(mdl,'Actuator_limits/1','Nonlinear_rigid_body_plant/1','autorouting','on');
add_line(mdl,'Reference_and_disturbance/2','Nonlinear_rigid_body_plant/2','autorouting','on');
add_line(mdl,'Nonlinear_rigid_body_plant/1','Controller_and_estimator/1','autorouting','on');
add_line(mdl,'Actuator_limits/1','Previous_applied_torque/1','autorouting','on');
add_line(mdl,'Previous_applied_torque/1','Controller_and_estimator/3','autorouting','on');
sources={'Nonlinear_rigid_body_plant/1','Reference_and_disturbance/1','Actuator_limits/1',...
    'Reference_and_disturbance/2','Controller_and_estimator/1','Controller_and_estimator/2'};
for k=1:6, add_line(mdl,sources{k},sprintf('Log_signals/%d',k),'autorouting','on'); end
add_line(mdl,'Log_signals/1','Saved_simulation_data/1');
annotation=Simulink.Annotation(mdl,sprintf(['6-DOF xArm6 | SI units | normal simulation mode\n'...
    'Plant: M(q)qdd + C(q,dq)dq + g(q) + f(dq) = tau + disturbance\n'...
    'Sampled controller/estimator sees noisy encoders and delayed actuator torque only.\n'...
    'Run scripts/run_all_experiments.m; setup and contexts are prepared automatically.']));
annotation.Position=[60 330 1030 410];
path=fullfile(cfg.root,'models',[mdl '.slx']);
save_system(mdl,path);
print(['-s' mdl],'-dpng',fullfile(cfg.root,'results','figures','simulink_architecture.png'));
fprintf('MODEL_BUILT %s\n',path);
end
