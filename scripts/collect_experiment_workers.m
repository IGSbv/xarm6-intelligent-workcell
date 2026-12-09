function runs=collect_experiment_workers()
cfg0=setup_project();
diary(fullfile(cfg0.root,'results','logs','worker_collection.txt'));
S=load(fullfile(cfg0.root,'results','data','all_runs.mat'),'cfg','scenarios');
cfg=S.cfg; cfg.root=cfg0.root; scenarios=S.scenarios;
for k=1:numel(scenarios), scenarios(k).cfg.root=cfg0.root; end
names={'PID','PID_gravity','Computed_torque','Estimated_payload_CTC'};
runs=struct('data',{},'scenario',{},'controller',{},'cfg',{},'metrics',{},'wallSeconds',{}); rows=struct([]); ix=0;
for s=1:numel(scenarios)
    for mode=1:4
        path=fullfile(cfg.root,'results','data',[scenarios(s).name '_' names{mode} '.mat']);
        assert(isfile(path),'Worker result missing: %s',path);
        P=load(path); P.m=augment_response_metrics(P.m,P.d,P.c); ix=ix+1; elapsed=NaN;
        if isfield(P,'wallSeconds'), elapsed=P.wallSeconds; end
        runs(ix)=struct('data',P.d,'scenario',scenarios(s).name,'controller',names{mode},'cfg',P.c,'metrics',P.m,'wallSeconds',elapsed);
        row=P.m; row.Scenario=string(scenarios(s).name); row.Controller=string(names{mode});
        d=P.d; c=P.c; m=P.m; wallSeconds=elapsed; save(path,'d','c','m','wallSeconds');
        writetable(struct2table(row),fullfile(cfg.root,'results','data',[scenarios(s).name '_' names{mode} '_metrics.csv']));
        if ix==1, rows=row; else, rows(ix)=orderfields(row,rows(1)); end
    end
end
save(fullfile(cfg.root,'results','data','all_runs.mat'),'runs','cfg','scenarios','-v7.3');
writetable(struct2table(rows),fullfile(cfg.root,'results','data','metrics_summary.csv'));
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
load_system(fullfile(cfg.root,'models','six_dof_control.slx'));
verify_experiments(runs,nom);
verify_failure_sensitivity(cfg.root);
diary(fullfile(cfg.root,'results','logs','worker_collection.txt'));
generate_results_report(cfg.root); generate_figures(cfg.root); animate_saved_run(cfg.root);
close_system('six_dof_control',0);
fprintf('ALL_EXPERIMENTS_COMPLETE: %d comparison runs\n',numel(runs)); diary off;
end
