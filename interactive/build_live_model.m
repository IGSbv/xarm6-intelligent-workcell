function path=build_live_model(cfg)
% Build a native Simulink dashboard plus the independent interactive plant.
if nargin<1, cfg=live_config(); end
root=fileparts(fileparts(mfilename('fullpath'))); cfg.root=root;
mdl='xarm6_live_control'; path=fullfile(root,'models',[mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl,0); end
init_live_control(mdl,cfg);
if isfile(path), load_system(path); Simulink.BlockDiagram.deleteContents(mdl); else, new_system(mdl); end
init_live_control(mdl,cfg); load_system('simulink'); load_system('simulink_hmi_blocks');
set_param(mdl,'SolverType','Fixed-step','Solver',cfg.solver.name,'FixedStep',num2str(cfg.solver.step),...
    'StopTime','inf','SimulationMode','normal','ReturnWorkspaceOutputs','on','SaveOutput','off',...
    'SignalLogging','off','AlgebraicLoopMsg','error','EnablePacing',onoff(cfg.interactive.enablePacing),...
    'PacingRate',num2str(cfg.interactive.pacingRate));
bootstrap="addpath(fullfile(fileparts(fileparts(get_param('xarm6_live_control','FileName'))),'interactive'));init_live_control('xarm6_live_control');";
set_param(mdl,'PostLoadFcn',char(bootstrap),'InitFcn',"init_live_control('xarm6_live_control');");
% Setpoint constants are actual tunable scalar Simulink parameters.
targets=[mdl '/Joint_Targets']; subsystem(targets,[40 520 175 625]);
add_block('simulink/Signal Routing/Mux',[targets '/Mux'],'Inputs','6','Position',[220 50 225 265]);
for j=1:6
    name=sprintf('J%d_deg',j);
    add_block('simulink/Sources/Constant',[targets '/' name],'Value',num2str(cfg.q0(j)*180/pi,17),...
        'Position',[35 25+45*j 120 50+45*j]);
    add_line(targets,[name '/1'],sprintf('Mux/%d',j));
end
add_block('simulink/Ports & Subsystems/Out1',[targets '/Targets_deg'],'Position',[285 145 315 165]);
add_line(targets,'Mux/1','Targets_deg/1');
add_block('simulink/Sources/Constant',[mdl '/Motion_Enable'],'Value','1','Position',[220 530 255 560]);
add_block('simulink/Sources/Constant',[mdl '/Home_Selected'],'Value','0','Position',[220 600 255 630]);
core=[mdl '/Dynamics_and_Control']; subsystem(core,[390 510 600 680]);
for j=1:3
    names={'Targets_deg','MOVE','HOME'};
    add_block('simulink/Ports & Subsystems/In1',[core '/' names{j}],'Port',num2str(j),'Position',[25 50+65*j 55 70+65*j]);
end
sf='simulink/User-Defined Functions/Level-2 MATLAB S-Function';
add_block(sf,[core '/Reference_governor'],'FunctionName','live_reference_sfun','Position',[160 100 315 195]);
add_block(sf,[core '/Nominal_computed_torque_PD'],'FunctionName','live_controller_sfun','Position',[400 95 585 175]);
add_block('simulink/Discontinuities/Saturation',[core '/Actuator_limits'],'UpperLimit','torqueLimit','LowerLimit','-torqueLimit','Position',[650 100 735 155]);
add_block(sf,[core '/Rigid_body_dynamics'],'FunctionName','live_plant_sfun','Position',[805 95 955 165]);
add_block(sf,[core '/Live_3D_arm'],'FunctionName','live_view_sfun','Position',[1030 55 1160 110]);
add_block(sf,[core '/Constraint_monitor'],'FunctionName','live_status_sfun','Position',[780 285 950 375]);
add_block('simulink/Sinks/Stop Simulation',[core '/Stop_on_violation'],'Position',[1030 345 1090 385]);
add_line(core,'Targets_deg/1','Reference_governor/1','autorouting','on');
add_line(core,'MOVE/1','Reference_governor/2','autorouting','on');
add_line(core,'HOME/1','Reference_governor/3','autorouting','on');
add_line(core,'Reference_governor/1','Nominal_computed_torque_PD/2','autorouting','on');
add_line(core,'Nominal_computed_torque_PD/1','Actuator_limits/1');
add_line(core,'Actuator_limits/1','Rigid_body_dynamics/1');
add_line(core,'Rigid_body_dynamics/1','Nominal_computed_torque_PD/1','autorouting','on');
add_line(core,'Rigid_body_dynamics/1','Live_3D_arm/1','autorouting','on');
add_line(core,'Rigid_body_dynamics/1','Constraint_monitor/1','autorouting','on');
add_line(core,'Reference_governor/1','Constraint_monitor/2','autorouting','on');
add_line(core,'Nominal_computed_torque_PD/1','Constraint_monitor/3','autorouting','on');
add_line(core,'Constraint_monitor/2','Stop_on_violation/1','autorouting','on');
add_block('simulink/Signal Routing/Demux',[core '/State_parts'],'Outputs','[6 6]','Position',[1000 155 1005 210]);
add_block('simulink/Signal Routing/Demux',[core '/Reference_parts'],'Outputs','[6 6 6]','Position',[355 200 360 260]);
add_block('simulink/Math Operations/Gain',[core '/Actual_degrees'],'Gain','180/pi','Position',[1060 175 1135 205]);
add_block('simulink/Math Operations/Gain',[core '/Reference_degrees'],'Gain','180/pi','Position',[415 210 490 240]);
add_line(core,'Rigid_body_dynamics/1','State_parts/1','autorouting','on');
add_line(core,'State_parts/1','Actual_degrees/1');
add_line(core,'Reference_governor/1','Reference_parts/1','autorouting','on');
add_line(core,'Reference_parts/1','Reference_degrees/1');
outNames={'Actual_deg','Reference_deg','Applied_Nm','Requested_Nm','Status'};
outSources={'Actual_degrees/1','Reference_degrees/1','Actuator_limits/1','Nominal_computed_torque_PD/1','Constraint_monitor/1'};
for j=1:5
    add_block('simulink/Ports & Subsystems/Out1',[core '/' outNames{j}],'Port',num2str(j),'Position',[1250 130+55*j 1280 150+55*j]);
    add_line(core,outSources{j},[outNames{j} '/1'],'autorouting','on');
end
add_block('simulink/Signal Routing/Mux',[core '/Logged_signals'],'Inputs','8','Position',[650 450 655 650]);
logSources={'Rigid_body_dynamics/1','Reference_governor/1','Actuator_limits/1','Nominal_computed_torque_PD/1','Targets_deg/1','MOVE/1','HOME/1','Constraint_monitor/1'};
for j=1:8, add_line(core,logSources{j},sprintf('Logged_signals/%d',j),'autorouting','on'); end
add_block('simulink/Sinks/To Workspace',[core '/Rolling_session_log'],'VariableName','live_log',...
    'SaveFormat','Structure With Time','SampleTime','Ts','MaxDataPoints','15000','Position',[755 520 915 570]);
add_line(core,'Logged_signals/1','Rolling_session_log/1');
add_line(mdl,'Joint_Targets/1','Dynamics_and_Control/1','autorouting','on');
add_line(mdl,'Motion_Enable/1','Dynamics_and_Control/2','autorouting','on');
add_line(mdl,'Home_Selected/1','Dynamics_and_Control/3','autorouting','on');
add_block('simulink/Signal Routing/Demux',[mdl '/Measured_joints'],'Outputs','6','Position',[645 515 650 650]);
add_line(mdl,'Dynamics_and_Control/1','Measured_joints/1','autorouting','on');
% Six native sliders, connected to parameters rather than fake UI variables.
tickSpacing=[60 30 30 60 60 60];
for j=1:6
    col=floor((j-1)/3); row=mod(j-1,3); x=40+430*col; y=95+105*row;
    slider=[mdl sprintf('/Joint_%d_target_deg',j)];
    add_block('simulink_hmi_blocks/Slider',slider,'Position',[x y x+245 y+55],...
        'Limits',[cfg.interactive.lower(j)*180/pi tickSpacing(j) cfg.interactive.upper(j)*180/pi]);
    bind(slider,[targets sprintf('/J%d_deg',j)]);
    tag=sprintf('LIVE_Q%d',j);
    add_block('simulink/Signal Routing/Goto',[mdl sprintf('/Publish_J%d',j)],'GotoTag',tag,'Position',[690 515+35*j 770 535+35*j]);
    add_line(mdl,sprintf('Measured_joints/%d',j),sprintf('Publish_J%d/1',j),'autorouting','on');
    add_block('simulink/Signal Routing/From',[mdl sprintf('/Read_J%d',j)],'GotoTag',tag,'ShowName','off','Position',[x+265 y+12 x+295 y+32]);
    add_block('simulink/Sinks/Display',[mdl sprintf('/Actual_J%d_deg',j)],'Format','short','Position',[x+305 y+5 x+390 y+45]);
    add_line(mdl,sprintf('Read_J%d/1',j),sprintf('Actual_J%d_deg/1',j));
end
switchBlock(mdl,'MOVE_or_HOLD','Motion_Enable',{'HOLD','MOVE'},[900 90 1015 170]);
switchBlock(mdl,'Manual_or_HOME','Home_Selected',{'MANUAL','HOME'},[1060 90 1175 170]);
add_block('simulink/Signal Routing/Demux',[mdl '/Status_parts'],'Outputs','4','Position',[810 705 815 805]);
add_line(mdl,'Dynamics_and_Control/5','Status_parts/1','autorouting','on');
labels={'Tracking_error_deg','Peak_speed_deg_s','Torque_saturated','Constraint_stop'};
for j=1:4
    tag=sprintf('LIVE_STATUS%d',j); y=230+55*(j-1);
    add_block('simulink/Signal Routing/Goto',[mdl '/Publish_' labels{j}],'GotoTag',tag,'Position',[865 690+35*j 980 710+35*j]);
    add_line(mdl,sprintf('Status_parts/%d',j),['Publish_' labels{j} '/1'],'autorouting','on');
    add_block('simulink/Signal Routing/From',[mdl '/Read_' labels{j}],'GotoTag',tag,'ShowName','off','Position',[900 y 935 y+20]);
    add_block('simulink/Sinks/Display',[mdl '/' labels{j}],'Position',[975 y-7 1110 y+25]);
    add_line(mdl,['Read_' labels{j} '/1'],[labels{j} '/1']);
end
add_block('simulink/Sinks/Scope',[mdl '/Joint_angles_scope'],'NumInputPorts','2','Position',[1020 540 1125 605]);
add_block('simulink/Sinks/Scope',[mdl '/Torque_scope'],'NumInputPorts','2','Position',[1020 650 1125 715]);
add_line(mdl,'Dynamics_and_Control/1','Joint_angles_scope/1','autorouting','on');
add_line(mdl,'Dynamics_and_Control/2','Joint_angles_scope/2','autorouting','on');
add_line(mdl,'Dynamics_and_Control/3','Torque_scope/1','autorouting','on');
add_line(mdl,'Dynamics_and_Control/4','Torque_scope/2','autorouting','on');
for name={'Joint_angles_scope','Torque_scope'}
    sc=get_param([mdl '/' name{1}],'ScopeConfiguration');
    if isprop(sc,'LimitDataPoints'), sc.LimitDataPoints=true; end
    if isprop(sc,'MaxDataPoints'), sc.MaxDataPoints='3000'; end
end
a=Simulink.Annotation(mdl,sprintf(['LIVE xArm6 | 1. Press Run in Simulink  2. Drag the joint sliders (degrees)\n'...
    'Actual positions appear next to each slider. MOVE/HOLD brakes/holds the reference. HOME selects the initial pose.\n'...
    'Live 3D view opens on Run. Fixed payload: 0 kg by default. Pacing target: 1x wall clock (desktop timing).']));
a.Position=[35 15 1210 75];
a=Simulink.Annotation(mdl,'CONTROL ENGINE — double-click to inspect. Open scopes for actual/reference positions and actuator torque.');
a.Position=[35 455 1185 490];
set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl,path);
fprintf('LIVE_MODEL_BUILT %s\n',path);
end
function subsystem(path,position)
add_block('simulink/Ports & Subsystems/Subsystem',path,'Position',position);
Simulink.SubSystem.deleteContents(path);
end
function bind(control,source)
s=Simulink.HMI.ParamSourceInfo; s.BlockPath=Simulink.BlockPath(source); s.ParamName='Value';
set_param(control,'Binding',s);
end
function switchBlock(mdl,name,source,labels,position)
p=[mdl '/' name]; add_block('simulink_hmi_blocks/Rocker Switch',p,'Position',position,'States',{labels,[0 1]});
bind(p,[mdl '/' source]);
end
function value=onoff(test)
if test, value='on'; else, value='off'; end
end
