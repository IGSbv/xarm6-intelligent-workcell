function result=verify_live_package(outputFile)
% Fresh-path test of a separately extracted companion package.
root=fileparts(fileparts(mfilename('fullpath')));
modelPath=fullfile(root,'models','xarm6_live_control.slx');
originalFolder=pwd; cleanup=onCleanup(@()cd(originalFolder));
cd(tempdir); restoredefaultpath; rehash;
assert(isfile(modelPath)); load_system(modelPath); % exercises PostLoadFcn bootstrap
mdl='xarm6_live_control'; ws=get_param(mdl,'ModelWorkspace'); cfg=getVariable(ws,'liveCfg');
assert(strcmp(cfg.root,root),'Packaged model did not rebase to extraction.');
visual=load_project_robot(cfg,0,1,1,true);
assert(numel(homeConfiguration(visual))==6);
cfg.interactive.visualize=false; cfg.interactive.enablePacing=false;
init_live_control(mdl,cfg); set_param(mdl,'EnablePacing','off','StopTime','1');
set_param([mdl '/Joint_Targets/J1_deg'],'Value','5');
set_param(mdl,'SimulationCommand','update'); out=sim(mdl);
d=out.live_log; v=d.signals.values;
assert(d.time(end)>=0.99 && all(isfinite(v),'all') && all(v(:,54)==0));
assert(abs(v(end,1)-v(1,1))>0.01,'Packaged live arm did not move.');
result=struct('status','PASS','extractedRoot',root,'MATLABVersion',version,...
    'directOpenBootstrap','PASS','visualRobotImport','PASS','activeJoints',6,...
    'modelUpdate','PASS','simulationDuration_s',d.time(end),'joint1Motion_rad',v(end,1)-v(1,1));
close_system(mdl,0); build_live_model(live_config());
set_param(mdl,'SimulationCommand','update'); close_system(mdl,0);
result.rebuildAndUpdate='PASS';
if nargin>0
    fid=fopen(outputFile,'w'); fprintf(fid,'%s',jsonencode(result,'PrettyPrint',true)); fclose(fid);
end
fprintf('EXTRACTED_LIVE_PACKAGE_SMOKE_PASSED\n'); clear cleanup;
end
