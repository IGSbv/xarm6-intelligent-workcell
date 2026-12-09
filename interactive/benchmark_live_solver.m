function result=benchmark_live_solver()
% Compare interactive integration choices; never changes research results.
root=fileparts(fileparts(mfilename('fullpath'))); cfg=live_config();
cfg.interactive.visualize=false; cfg.interactive.enablePacing=false;
steps=[0.005 0.01 0.01]; solvers={'ode3','ode3','ode4'}; logs=cell(3,1);
for k=1:3
    cfg.solver.name=solvers{k}; cfg.solver.step=steps(k);
    build_live_model(cfg); mdl='xarm6_live_control';
    offsets=[12;-8;-12;10;8;-10];
    for j=1:6
        set_param([mdl sprintf('/Joint_Targets/J%d_deg',j)],'Value',num2str(cfg.q0(j)*180/pi+offsets(j),17));
    end
    set_param(mdl,'StopTime','5'); tic; out=sim(mdl); elapsed=toc;
    d=out.live_log; logs{k}=d;
    result(k)=struct('solver',solvers{k},'step_s',steps(k),'simDuration_s',d.time(end),...
        'wallDuration_s',elapsed,'maxStateDifference',0,'maxTorqueDifference_Nm',0,...
        'finite',all(isfinite(d.signals.values),'all'),'stopGuard',max(d.signals.values(:,54)));
    if k>1
        ref=interp1(logs{1}.time,logs{1}.signals.values,d.time);
        result(k).maxStateDifference=max(abs(d.signals.values(:,1:12)-ref(:,1:12)),[],'all');
        result(k).maxTorqueDifference_Nm=max(abs(d.signals.values(:,31:36)-ref(:,31:36)),[],'all');
    end
    fprintf('LIVE_BENCH %s h=%.4f wall=%.3f sim=%.3f stateDiff=%.6g torqueDiff=%.6g stop=%g\n',...
        solvers{k},steps(k),elapsed,d.time(end),result(k).maxStateDifference,result(k).maxTorqueDifference_Nm,result(k).stopGuard);
end
save(fullfile(root,'results','interactive','solver_comparison.mat'),'result','logs');
fid=fopen(fullfile(root,'results','interactive','solver_comparison.json'),'w'); fprintf(fid,'%s',jsonencode(result,'PrettyPrint',true)); fclose(fid);
close_system('xarm6_live_control',0);
end
