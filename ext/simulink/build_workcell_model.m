function path = build_workcell_model()
%BUILD_WORKCELL_MODEL Build models/xarm6_workcell.slx (exercised headless in MATLAB R2026a).
% Native Dashboard blocks and Level-2 S-function wiring follow interactive/build_live_model.m, which executed in
% R2026a. The research model and the live model are not touched. Controller blocks: research control_output /
% control_update, unmodified, three instances (1 PID, 3 nominal CTC, 4 payload-adaptive) selected at run time.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(fullfile(root,'ext','simulink'));
cfg=init_workcell(); mdl='xarm6_workcell'; path=fullfile(root,'models',[mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl); load_system('simulink'); load_system('simulink_hmi_blocks');
set_param(mdl,'SolverType','Fixed-step','Solver','ode3','FixedStep','0.01','StopTime','inf','SimulationMode','normal',...
    'ReturnWorkspaceOutputs','on','SaveOutput','off','SignalLogging','off','AlgebraicLoopMsg','error','EnablePacing','off');
boot="addpath(fullfile(fileparts(fileparts(get_param('xarm6_workcell','FileName'))),'ext','simulink'));init_workcell('xarm6_workcell');";
set_param(mdl,'PostLoadFcn',char(boot),'InitFcn',"init_workcell('xarm6_workcell');");
q0deg=cfg.q0*180/pi; sf='simulink/User-Defined Functions/Level-2 MATLAB S-Function';
% ---- command constants (each is bound to a native dashboard control) ----
names={'J1_deg','J2_deg','J3_deg','J4_deg','J5_deg','J6_deg','Cart_X','Cart_Y','Cart_Z','MOVE','HOME','CART','GO','OBST','Obs_X','Obs_Y','Obs_Z','Payload_true_kg','Controller_select'};
vals=[q0deg(:)' 0.35 0.25 0.25 1 0 0 0 0 0.30 0.20 0.25 0 2];
for k=1:numel(names)
    add_block('simulink/Sources/Constant',[mdl '/' names{k}],'Value',num2str(vals(k),17),'Position',[40 40+36*k 110 60+36*k]);
end
add_block('simulink/Signal Routing/Mux',[mdl '/Cmd'],'Inputs','17','Position',[160 60 165 500]);
order=[1:6 7 8 9 10 11 12 13 14 15 16 17];
for k=1:17, add_line(mdl,[names{order(k)} '/1'],sprintf('Cmd/%d',k),'autorouting','on'); end
% ---- core ----
core=[mdl '/Workcell_Core']; add_block('simulink/Ports & Subsystems/Subsystem',core,'Position',[330 120 560 300]); Simulink.SubSystem.deleteContents(core);
inN={'Cmd','Mode','Payload'}; for j=1:3, add_block('simulink/Ports & Subsystems/In1',[core '/' inN{j}],'Port',num2str(j),'Position',[25 40+60*j 55 60+60*j]); end
add_block(sf,[core '/Task_manager'],'FunctionName','ext_task_sfun','Position',[120 40 260 110]);
cn={'PID','Nominal_CTC','Adaptive_CTC'}; md={'1','3','4'};
for j=1:3
    add_block(sf,[core '/Ctrl_' cn{j}],'FunctionName','ext_controller_sfun','Parameters',md{j},'Position',[330 30+95*(j-1) 470 100+95*(j-1)]);
end
add_block('simulink/Math Operations/Rounding Function',[core '/Round_mode'],'Operator','round','Position',[120 150 160 180]);
add_block('simulink/Discontinuities/Saturation',[core '/Mode_1_to_3'],'UpperLimit','3','LowerLimit','1','Position',[185 150 225 180]);
add_block('simulink/Signal Routing/Multiport Switch',[core '/Select_torque'],'Inputs','3','DataPortOrder','One-based contiguous','Position',[540 30 570 140]);
add_block('simulink/Signal Routing/Multiport Switch',[core '/Select_estimate'],'Inputs','3','DataPortOrder','One-based contiguous','Position',[540 180 570 280]);
add_block('simulink/Signal Routing/Selector',[core '/Est_mass'],'InputPortWidth','2','Indices','1','Position',[600 200 640 230]);
add_block('simulink/Discontinuities/Saturation',[core '/Actuator_limits'],'UpperLimit','torqueLimit','LowerLimit','-torqueLimit','Position',[610 60 650 110]);
add_block(sf,[core '/Rigid_body_plant'],'FunctionName','ext_plant_sfun','Position',[690 40 820 120]);
add_block('simulink/Discrete/Unit Delay',[core '/Applied_torque_delay'],'SampleTime','Ts','InitialCondition','zeros(6,1)','Position',[690 150 740 190]);
add_block('simulink/Signal Routing/Mux',[core '/Est_and_truth'],'Inputs','2','Position',[860 190 865 240]);
add_block(sf,[core '/Live_3D_workcell'],'FunctionName','ext_view_sfun','Position',[900 150 1040 240]);
add_block('simulink/Signal Routing/Mux',[core '/Logged_signals'],'Inputs','5','Position',[900 280 905 380]);
add_block('simulink/Sinks/To Workspace',[core '/Session_log'],'VariableName','workcell_log','SaveFormat','Structure With Time','SampleTime','Ts','MaxDataPoints','60000','Position',[960 300 1090 340]);
outN={'x','ref','tau','status','est'}; for j=1:5, add_block('simulink/Ports & Subsystems/Out1',[core '/' outN{j}],'Port',num2str(j),'Position',[1120 40+60*j 1150 60+60*j]); end
add_line(core,'Cmd/1','Task_manager/2','autorouting','on'); add_line(core,'Rigid_body_plant/1','Task_manager/1','autorouting','on');
for j=1:3
    add_line(core,'Rigid_body_plant/1',sprintf('Ctrl_%s/1',cn{j}),'autorouting','on'); add_line(core,'Task_manager/1',sprintf('Ctrl_%s/2',cn{j}),'autorouting','on');
    add_line(core,'Applied_torque_delay/1',sprintf('Ctrl_%s/3',cn{j}),'autorouting','on');
    add_line(core,sprintf('Ctrl_%s/1',cn{j}),sprintf('Select_torque/%d',j+1),'autorouting','on'); add_line(core,sprintf('Ctrl_%s/2',cn{j}),sprintf('Select_estimate/%d',j+1),'autorouting','on');
end
add_line(core,'Mode/1','Round_mode/1'); add_line(core,'Round_mode/1','Mode_1_to_3/1'); add_line(core,'Mode_1_to_3/1','Select_torque/1','autorouting','on'); add_line(core,'Mode_1_to_3/1','Select_estimate/1','autorouting','on');
add_line(core,'Select_torque/1','Actuator_limits/1'); add_line(core,'Actuator_limits/1','Rigid_body_plant/1','autorouting','on'); add_line(core,'Payload/1','Rigid_body_plant/2','autorouting','on');
add_line(core,'Actuator_limits/1','Applied_torque_delay/1','autorouting','on');
add_line(core,'Select_estimate/1','Est_mass/1'); add_line(core,'Est_mass/1','Est_and_truth/1','autorouting','on'); add_line(core,'Payload/1','Est_and_truth/2','autorouting','on');
add_line(core,'Rigid_body_plant/1','Live_3D_workcell/1','autorouting','on'); add_line(core,'Task_manager/2','Live_3D_workcell/2','autorouting','on'); add_line(core,'Est_and_truth/1','Live_3D_workcell/3','autorouting','on');
srcs={'Rigid_body_plant/1','Task_manager/1','Actuator_limits/1','Task_manager/2','Select_estimate/1'}; for j=1:5, add_line(core,srcs{j},sprintf('Logged_signals/%d',j),'autorouting','on'); add_line(core,srcs{j},[outN{j} '/1'],'autorouting','on'); end
add_line(core,'Logged_signals/1','Session_log/1');
add_line(mdl,'Cmd/1','Workcell_Core/1','autorouting','on'); add_line(mdl,'Controller_select/1','Workcell_Core/2','autorouting','on'); add_line(mdl,'Payload_true_kg/1','Workcell_Core/3','autorouting','on');
% ---- status displays (state code, clearance, tracking error, plan status, replans, slowdown, estimate) ----
add_block('simulink/Signal Routing/Demux',[mdl '/Status_parts'],'Outputs','8','Position',[640 330 645 470]); add_line(mdl,'Workcell_Core/4','Status_parts/1','autorouting','on');
lab={'Task_state_code','Min_clearance_m','Tracking_error_deg','Plan_status_code','Replans','Time_slowdown_factor','Has_trajectory'};
for j=1:7
    add_block('simulink/Sinks/Display',[mdl '/' lab{j}],'Position',[700 330+40*(j-1) 820 360+40*(j-1)]); add_line(mdl,sprintf('Status_parts/%d',j),[lab{j} '/1'],'autorouting','on');
end
add_block('simulink/Signal Routing/Selector',[mdl '/Est_mass_out'],'InputPortWidth','2','Indices','1','Position',[640 270 680 300]); add_line(mdl,'Workcell_Core/5','Est_mass_out/1','autorouting','on');
add_block('simulink/Sinks/Display',[mdl '/Payload_estimate_kg'],'Position',[700 270 820 300]); add_line(mdl,'Est_mass_out/1','Payload_estimate_kg/1');
add_block('simulink/Sinks/Scope',[mdl '/Torque_scope'],'NumInputPorts','1','Position',[860 330 920 380]); add_line(mdl,'Workcell_Core/3','Torque_scope/1','autorouting','on');
% ---- native dashboard controls bound to the constants (joint sliders, Cartesian, obstacle, payload, controller) ----
lim={[-180 60 180],[-90 30 60],[-120 30 -10],[-180 60 180],[-60 30 150],[-180 60 180]};
for j=1:6, slider(mdl,sprintf('Joint_%d_target_deg',j),names{j},[900 20+60*j 1140 70+60*j],lim{j}); end
cl={[0.15 0.05 0.60],[-0.45 0.15 0.45],[0.10 0.05 0.55]};
for j=1:3, slider(mdl,sprintf('Cartesian_%s_m',axisName(j)),names{6+j},[1180 20+60*j 1420 70+60*j],cl{j}); end
ol={[0.0 0.1 0.6],[-0.3 0.1 0.5],[0.05 0.1 0.6]};
for j=1:3, slider(mdl,sprintf('Obstacle_%s_m',axisName(j)),names{14+j},[1180 240+60*j 1420 290+60*j],ol{j}); end
slider(mdl,'Payload_true_kg_plant_only','Payload_true_kg',[900 400 1140 450],[0 0.5 3]); slider(mdl,'Controller_1PID_2CTC_3Adaptive','Controller_select',[900 470 1140 520],[1 1 3]);
rock(mdl,'MOVE_or_HOLD','MOVE',{'HOLD','MOVE'},[1180 460 1295 540]); rock(mdl,'MANUAL_or_HOME','HOME',{'MANUAL','HOME'},[1310 460 1425 540]);
rock(mdl,'JOINT_or_CARTESIAN','CART',{'JOINT','CARTESIAN'},[1180 560 1295 640]); rock(mdl,'Cartesian_GO','GO',{'IDLE','GO'},[1310 560 1425 640]);
rock(mdl,'Obstacle_OFF_ON','OBST',{'OFF','ON'},[1180 660 1295 740]);
a=Simulink.Annotation(mdl,sprintf(['xArm6 INTELLIGENT WORKCELL (simulation only). 1 Run. 2 JOINT mode: drag joint sliders (original behaviour; goals are collision-checked).\n'...
 'CARTESIAN mode: set X/Y/Z then flip GO. Obstacle ON/OFF + sliders introduce/move a box during execution (perceived after 0.1 s; robot brakes, replans, resumes or reports failure).\n'...
 'Controller 1=PID 2=nominal computed torque 3=payload-adaptive. Payload slider is PLANT-ONLY ground truth; no controller reads it. Switching controllers mid-run is NOT bumpless.']));
a.Position=[40 8 1000 70];
save_system(mdl,path); fprintf('WORKCELL_MODEL_BUILT %s\n',path);
end
function c=axisName(j)
letters='XYZ'; c=letters(j);
end
function slider(mdl,name,source,pos,lim)
p=[mdl '/' name]; add_block('simulink_hmi_blocks/Slider',p,'Position',pos,'Limits',lim([1 2 3])); bind(p,[mdl '/' source]);
end
function rock(mdl,name,source,labels,pos)
p=[mdl '/' name]; add_block('simulink_hmi_blocks/Rocker Switch',p,'Position',pos,'States',{labels,[0 1]}); bind(p,[mdl '/' source]);
end
function bind(control,source)
s=Simulink.HMI.ParamSourceInfo; s.BlockPath=Simulink.BlockPath(source); s.ParamName='Value'; set_param(control,'Binding',s);
end
