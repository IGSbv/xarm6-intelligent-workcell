function run_experiment_worker(workerIndex,workerCount)
% Optional acceleration: each separate MATLAB process owns disjoint scenarios.
% The default run_all_experiments entry point remains fully serial.
base=setup_project();
diary(fullfile(base.root,'results','logs',sprintf('worker_%d.txt',workerIndex)));
S=load(fullfile(base.root,'results','data','all_runs.mat'),'cfg','scenarios');
cfg=S.cfg; cfg.root=base.root; scenarios=S.scenarios;
for k=1:numel(scenarios), scenarios(k).cfg.root=base.root; end
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
load_system(fullfile(cfg.root,'models','six_dof_control.slx'));
cleanup=onCleanup(@close_worker);
names={'PID','PID_gravity','Computed_torque','Estimated_payload_CTC'};
for s=workerIndex:workerCount:numel(scenarios)
    for mode=1:4
        stem=[scenarios(s).name '_' names{mode}]; path=fullfile(cfg.root,'results','data',[stem '.mat']);
        c=apply_mode_tuning(scenarios(s).cfg,mode);
        if isfile(path)
            previous=load(path,'c');
            if isfield(previous,'c'), previous.c.root=c.root; end % ignore original-machine metadata
            assert(isfield(previous,'c') && isequaln(previous.c,c),'Existing case has a different configuration: %s',path);
            fprintf('REUSE %s\n',stem); continue
        end
        fprintf('WORKER %d RUN %s\n',workerIndex,stem); timer=tic;
        d=simulate_case(c,mode,nom); m=compute_metrics(d,c,nom.base); wallSeconds=toc(timer);
        save(path,'d','c','m','wallSeconds');
        row=m; row.Scenario=string(scenarios(s).name); row.Controller=string(names{mode});
        writetable(struct2table(row),fullfile(cfg.root,'results','data',[stem '_metrics.csv']));
        write_trace_csv(d,fullfile(cfg.root,'results','data',[stem '_trace.csv']));
        fprintf('DONE %s meanRMSE %.6g maxError %.6g sat %.5g massError %.5g wall %.1fs\n',...
            stem,m.JointRMSE_Mean_rad,m.JointMaxAbsError_rad,m.SaturationFraction,m.PayloadMassEstimateFinalError_kg,wallSeconds);
    end
end
fprintf('WORKER_COMPLETE %d\n',workerIndex); diary off;
end
function close_worker()
if bdIsLoaded('six_dof_control'), close_system('six_dof_control',0); end
diary off;
end
