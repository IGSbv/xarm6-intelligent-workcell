function runs = run_all_experiments(resume)
% Clean-session entry point: addpath('scripts'); run_all_experiments
cfg=setup_project();
if nargin<1, resume=false; end
diary(fullfile(cfg.root,'results','logs','experiments.txt'));
cleanup=onCleanup(@close_project_model);
validate_robot(cfg); build_model(cfg);
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
prepare_simulation(cfg,1,nom); open_system('six_dof_control');
set_param('six_dof_control','SimulationCommand','update');
if resume && isfile(fullfile(cfg.root,'results','data','tuning.mat'))
    projectRoot=cfg.root;
    prior=load(fullfile(cfg.root,'results','data','tuning.mat'),'cfg'); cfg=prior.cfg; cfg.root=projectRoot;
else
    [cfg,tuning]=tune_controllers(cfg,nom); %#ok<ASGLU>
end
scenarios=scenario_matrix(cfg,nom.base);
controllerNames={'PID','PID_gravity','Computed_torque','Estimated_payload_CTC'};
runs=struct('data',{},'scenario',{},'controller',{},'cfg',{},'metrics',{},'wallSeconds',{}); rows=struct([]); count=0;
if resume && isfile(fullfile(cfg.root,'results','data','all_runs.mat'))
    prior=load(fullfile(cfg.root,'results','data','all_runs.mat'),'runs'); runs=prior.runs;
    for k=1:numel(runs)
        row=runs(k).metrics; row.Scenario=string(runs(k).scenario); row.Controller=string(runs(k).controller);
        if k==1, rows=row; else, rows(k)=orderfields(row,rows(1)); end %#ok<AGROW>
    end
    count=numel(runs);
end
for s=1:numel(scenarios)
    for mode=1:4
        if ~isempty(runs) && any(strcmp({runs.scenario},scenarios(s).name) & strcmp({runs.controller},controllerNames{mode}))
            continue
        end
        c=apply_mode_tuning(scenarios(s).cfg,mode);
        fprintf('RUN %s / %s\n',scenarios(s).name,controllerNames{mode}); timer=tic;
        d=simulate_case(c,mode,nom);
        m=compute_metrics(d,c,nom.base);
        count=count+1;
        runs(count)=struct('data',d,'scenario',scenarios(s).name,'controller',controllerNames{mode},...
            'cfg',c,'metrics',m,'wallSeconds',toc(timer)); %#ok<AGROW>
        row=m; row.Scenario=string(scenarios(s).name); row.Controller=string(controllerNames{mode});
        if count==1, rows=row; else, rows(count)=orderfields(row,rows(1)); end %#ok<AGROW>
        writetable(struct2table(row),fullfile(c.root,'results','data',sprintf('%s_%s_metrics.csv',scenarios(s).name,controllerNames{mode})));
        save(fullfile(c.root,'results','data',sprintf('%s_%s.mat',scenarios(s).name,controllerNames{mode})),'d','c','m');
        write_trace_csv(d,fullfile(c.root,'results','data',sprintf('%s_%s_trace.csv',scenarios(s).name,controllerNames{mode})));
        fprintf('DONE mean joint RMSE %.6g rad | max error %.5g | sat %.3g | mhat %.4g | %.1fs wall\n',...
            m.JointRMSE_Mean_rad,m.JointMaxAbsError_rad,m.SaturationFraction,m.PayloadMassEstimateFinal_kg,runs(count).wallSeconds);
        save(fullfile(cfg.root,'results','data','all_runs.mat'),'runs','cfg','scenarios','-v7.3');
        writetable(struct2table(rows),fullfile(cfg.root,'results','data','metrics_summary.csv'));
    end
end
verify_experiments(runs,nom);
verify_failure_sensitivity(cfg.root);
diary(fullfile(cfg.root,'results','logs','experiments.txt'));
generate_results_report(cfg.root);
generate_figures(cfg.root);
animate_saved_run(cfg.root);
prepare_simulation(cfg,1,nom);
save_system('six_dof_control'); close_system('six_dof_control',0);
fprintf('ALL_EXPERIMENTS_COMPLETE: %d comparison runs\n',count);
diary off;
end
function close_project_model()
if bdIsLoaded('six_dof_control'), close_system('six_dof_control',0); end
diary off;
end
function write_trace_csv(d,path)
T=table(d.t,d.mhat,d.trueMass,d.integratorNorm,'VariableNames',{'time_s','estimated_mass_kg','true_mass_kg','integrator_norm'});
fields={'q','dq','qr','dqr','ddqr','tau','disturbance','rawTorque'};
for k=1:numel(fields)
    for j=1:6, T.(sprintf('%s_%d',fields{k},j))=d.(fields{k})(:,j); end
end
writetable(T,path);
end
