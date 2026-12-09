function result=test_live_control()
% Exercise actual tunable Simulink parameters while the live model is running.
root=fileparts(fileparts(mfilename('fullpath'))); cfg=live_config();
init_live_control('xarm6_live_control',cfg);
diary(fullfile(root,'results','interactive','verification.log'));
cfg.interactive.visualize=false; cfg.interactive.enablePacing=true;
build_live_model(cfg); mdl='xarm6_live_control'; set_param(mdl,'StopTime','8');
state=[cfg.q0;zeros(12,1)]; maxV=0; maxA=0;
for k=1:1000
    target=cfg.q0*180/pi+[160;100;-100;150;100;-150];
    enabled=~(k>450 && k<600); home=k>=700;
    [next,ref]=jog_reference_step(target,enabled,home,state,cfg);
    maxV=max(maxV,max(abs(ref(7:12)))); maxA=max(maxA,max(abs(ref(13:18))));
    assert(all(next(1:6)>=cfg.interactive.lower-1e-10 & next(1:6)<=cfg.interactive.upper+1e-10));
    state=next;
end
assert(maxV<=max(cfg.interactive.velocityLimit)+1e-10 && maxA<=max(cfg.interactive.accelerationLimit)+1e-10);
for j=1:6
    binding=get_param([mdl sprintf('/Joint_%d_target_deg',j)],'Binding');
    assert(strcmp(binding.ParamName,'Value') && strcmp(getBlock(binding.BlockPath,1),[mdl sprintf('/Joint_Targets/J%d_deg',j)]));
end
stage=0; eventTimes=[]; paceSamples=[]; clockStart=tic;
tm=timer('ExecutionMode','fixedSpacing','Period',0.05,'BusyMode','drop','TimerFcn',@liveEvents);
cleanup=onCleanup(@()cleanupTest(tm,mdl));
start(tm); out=sim(mdl); stop(tm);
v=out.live_log.signals.values; t=out.live_log.time;
assert(stage==4,'Not all run-time parameter changes executed.');
assert(t(end)>=7.99 && all(isfinite(v),'all'),'Live simulation stopped early or became nonfinite.');
assert(all(abs(v(:,31:36))<=cfg.torqueLimit'+1e-9,'all'),'Actuator clip failed.');
assert(max(abs(v(:,19:24)),[],'all')<=max(cfg.interactive.velocityLimit)+1e-10);
assert(max(abs(v(:,25:30)),[],'all')<=max(cfg.interactive.accelerationLimit)+1e-10);
assert(all(max(abs(v(:,1:6)-cfg.q0'),[],1)>0.02),'All six joints must move.');
assert(all(v(:,54)==0),'Constraint stop tripped during normal jogging.');
holdWindow=t>=eventTimes(2)+0.6 & t<eventTimes(3)-0.05;
assert(any(holdWindow) && max(abs(v(holdWindow,19:24)),[],'all')<1e-8,'HOLD did not brake the reference.');
homeError=max(abs(v(end,1:6)-cfg.q0'));
assert(homeError<0.02,'HOME did not return near the initial pose.');
pace=runningPace(paceSamples,0); steadyPace=runningPace(paceSamples,1);
result=struct('status','PASS','nativeSliderBindings',6,'runtimeTuningEvents',stage,...
    'allSixJointsMoved',true,'holdAndHome','PASS','homeMaxError_rad',homeError,...
    'simulationDuration_s',t(end),'requestedPacingRate',1,'observedRunningPace',pace,...
    'observedPaceAfter1s',steadyPace,...
    'controllerSampleTime_s',cfg.Ts,'plantIntegrationStep_s',cfg.solver.step,...
    'maxActualSpeed_rad_s',max(abs(v(:,7:12)),[],'all'),...
    'maxTrackingError_deg',max(v(:,51)),'governorMaxSpeed_rad_s',maxV,'governorMaxAccel_rad_s2',maxA);
data=struct('t',t,'values',v); save(fullfile(root,'results','interactive','live_runtime_test.mat'),'data','cfg','result','eventTimes','paceSamples');
fprintf('RUNTIME_TUNING_HOLD_HOME_PASSED, running pace %.4g\n',pace);
% Guard wiring: an intentionally tiny tracking threshold must stop the model.
cfgGuard=cfg; cfgGuard.interactive.maxTrackingError=1e-10; init_live_control(mdl,cfgGuard);
set_param([mdl '/Joint_Targets/J1_deg'],'Value','20'); set_param([mdl '/Home_Selected'],'Value','0');
set_param(mdl,'StopTime','2'); outGuard=sim(mdl);
assert(outGuard.live_log.time(end)<1.9,'Constraint guard did not stop the model.');
result.constraintStopTest='PASS';
fprintf('CONSTRAINT_STOP_PASSED at t=%.4g\n',outGuard.live_log.time(end));
% Visible graphics smoke, using the same actual plant state signal.
cfgView=live_config(); cfgView.interactive.enablePacing=true; build_live_model(cfgView);
set_param([mdl '/Joint_Targets/J1_deg'],'Value','10'); set_param(mdl,'StopTime','6');
paceSamples=[]; clockStart=tic; start(tm); outView=sim(mdl); stop(tm);
result.graphicsRunWallTime_s=toc(clockStart);
result.graphicsObservedPaceAfter1s=runningPace(paceSamples,1);
assert(outView.live_log.time(end)>=5.99);
graphicsPaceSamples=paceSamples;
save(fullfile(root,'results','interactive','live_graphics_test.mat'),'outView','cfgView','graphicsPaceSamples');
f=findall(groot,'Type','figure','Name','xArm6 live — Simulink plant');
assert(~isempty(f),'Live 3D figure was not created.');
exportgraphics(f(1),fullfile(root,'results','interactive','live_robot.png'),'Resolution',130);
result.live3DView='PASS'; close(f);
% Persist user-facing defaults: infinite running time, pacing on, graphics on.
build_live_model(live_config());
print(['-s' mdl],'-dpng',fullfile(root,'results','interactive','live_dashboard.png'));
save(fullfile(root,'results','interactive','live_verification.mat'),'result');
fid=fopen(fullfile(root,'results','interactive','live_verification.json'),'w');
fprintf(fid,'%s',jsonencode(result,'PrettyPrint',true)); fclose(fid);
fprintf('LIVE_CONTROL_VERIFICATION_PASSED\n'); diary off;
clear cleanup;
    function liveEvents(~,~)
        if ~bdIsLoaded(mdl) || ~strcmp(get_param(mdl,'SimulationStatus'),'running'), return; end
        now=get_param(mdl,'SimulationTime'); paceSamples(end+1,:)=[now toc(clockStart)]; %#ok<AGROW>
        if stage==0 && now>=0.4
            offsets=[12;-8;-12;10;8;-10];
            for jj=1:6, set_param([mdl sprintf('/Joint_Targets/J%d_deg',jj)],'Value',num2str(cfg.q0(jj)*180/pi+offsets(jj),17)); end
            stage=1; eventTimes(end+1)=now; fprintf('LIVE_JOINT_TARGET_CHANGE at %.3f\n',now);
        elseif stage==1 && now>=2
            set_param([mdl '/Motion_Enable'],'Value','0'); stage=2; eventTimes(end+1)=now; fprintf('LIVE_HOLD at %.3f\n',now);
        elseif stage==2 && now>=3
            set_param([mdl '/Motion_Enable'],'Value','1'); stage=3; eventTimes(end+1)=now; fprintf('LIVE_MOVE at %.3f\n',now);
        elseif stage==3 && now>=3.6
            set_param([mdl '/Home_Selected'],'Value','1'); stage=4; eventTimes(end+1)=now; fprintf('LIVE_HOME at %.3f\n',now);
        end
    end
end
function value=runningPace(samples,startTime)
samples=samples(samples(:,1)>=startTime,:); value=NaN;
if size(samples,1)>2, value=(samples(end,1)-samples(1,1))/(samples(end,2)-samples(1,2)); end
end
function cleanupTest(tm,mdl)
if isvalid(tm), stop(tm); delete(tm); end
if bdIsLoaded(mdl), close_system(mdl,0); end
end
