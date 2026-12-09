function report=verify_packaged_project()
% Run from an extracted ZIP in a fresh MATLAB process; preserves original data.
cfg=setup_project(); root=cfg.root;
diary(fullfile(root,'results','logs','extracted_smoke.txt'));
assert(startsWith(lower(which('control_output')),lower(root)),'Controller resolved outside extraction.');
assert(startsWith(lower(which('setup_project')),lower(root)),'Setup resolved outside extraction.');
robot=load_project_robot(cfg,0,1,1,true); active=0;
for k=1:robot.NumBodies, active=active+~strcmp(robot.Bodies{k}.Joint.Type,'fixed'); end
assert(active==6,'Extracted visual robot does not have six active joints.');
P=load(fullfile(root,'results','data','noisy_sensors_Estimated_payload_CTC.mat'),'d','c');
% Intentionally retain the saved machine's cfg.root. The runtime must rebase it.
historicalRoot=P.c.root;
load_system(fullfile(root,'models','six_dof_control.slx'));
prepare_simulation(P.c,4);
open_system('six_dof_control');
assert(startsWith(lower(get_param('six_dof_control','FileName')),lower(root)));
set_param('six_dof_control','SimulationCommand','update');
fprintf('EXTRACTED_ASSETS_AND_SHIPPED_MODEL_UPDATE_PASSED\n');
data=simulate_case(P.c,4);
difference=max(abs([data.q-P.d.q,data.dq-P.d.dq,data.tau-P.d.tau,...
    data.rawTorque-P.d.rawTorque,data.mhat-P.d.mhat]),[],'all');
assert(difference<1e-10,'Extracted representative simulation differs from the saved run.');
fprintf('EXTRACTED_SHIPPED_MODEL_SMOKE_PASSED max difference %.16g\n',difference);
build_model(cfg); set_param('six_dof_control','SimulationCommand','update');
report=struct('status','PASS','MATLAB',version,'activeJoints',active,...
    'scenario','noisy_sensors','controller','Estimated_payload_CTC',...
    'simulatedDuration_s',data.t(end),'maxSavedRunDifference',difference,...
    'shippedModelSimulation','PASS','rebuildAndUpdate','PASS',...
    'projectRoot',root,'historicalConfigurationRoot',historicalRoot,...
    'assetAndControllerResolution','extracted project only',...
    'modelRelativePath','models/six_dof_control.slx');
save(fullfile(root,'results','data','extracted_smoke_validation.mat'),'report');
fid=fopen(fullfile(root,'results','data','extracted_smoke_validation.json'),'w');
fprintf(fid,'%s',jsonencode(report,'PrettyPrint',true)); fclose(fid);
close_system('six_dof_control',0);
fprintf('EXTRACTED_PROJECT_VERIFICATION_PASSED\n'); diary off;
end
