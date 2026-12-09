function final_verification()
% Run in a new MATLAB process after the full runner has completed.
cfg=setup_project(); diary(fullfile(cfg.root,'results','logs','final_verification.txt'));
run(fullfile(cfg.root,'scripts','inspect_environment.m'));
diary(fullfile(cfg.root,'results','logs','final_verification.txt'));
validate_robot(cfg);
S=load(fullfile(cfg.root,'results','data','all_runs.mat'),'runs');
assert(numel(S.runs)==40,'Expected forty accepted comparison runs.');
V=load(fullfile(cfg.root,'results','data','verification.mat'),'verification');
assert(V.verification.saturationObserved && V.verification.allFinite);
failureSensitivity=readtable(fullfile(cfg.root,'results','data','failure_sensitivity.csv'));
assert(height(failureSensitivity)==4,'Missing failure-case sensitivity checks.');
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
verify_controller_math(cfg,nom);
ix=find(strcmp({S.runs.scenario},'noisy_sensors') & strcmp({S.runs.controller},'Estimated_payload_CTC'),1);
r=S.runs(ix); r.cfg.root=cfg.root;
load_system(fullfile(cfg.root,'models','six_dof_control.slx'));
prepare_simulation(r.cfg,4,nom); open_system('six_dof_control');
set_param('six_dof_control','SimulationCommand','update');
fprintf('CLEAN_SESSION_MODEL_OPEN_UPDATE_PASSED\n');
replayed=simulate_case(r.cfg,4,nom);
repeatError=max(abs([replayed.q-r.data.q,replayed.tau-r.data.tau,replayed.mhat-r.data.mhat]),[],'all');
assert(repeatError<1e-10,'Seeded repeat differs from saved run.');
fprintf('SEEDED_REPRODUCTION_PASSED max difference %.16g\n',repeatError);
files=generate_figures(cfg.root);
assert(all(cellfun(@isfile,files)),'Missing exported figure.');
generate_results_report(cfg.root);
animate_saved_run(cfg.root);
sources=[dir(fullfile(cfg.root,'scripts','*.m'));dir(fullfile(cfg.root,'controllers','*.m'));...
    dir(fullfile(cfg.root,'models','*.m'));dir(fullfile(cfg.root,'config','*.m'))];
analysis=cell(numel(sources),1);
for k=1:numel(sources)
    source=fullfile(sources(k).folder,sources(k).name);
    analysis{k}=struct('file',source,'messages',checkcode(source,'-id'));
end
final=struct('MATLAB',version,'seed',cfg.seed,'comparisonRuns',numel(S.runs),...
    'seededRepeatMaxDifference',repeatError,'figureFiles',{files},'codeAnalyzer',{analysis},...
    'executionAndReproducibility','PASS','infeasibleRunCount',V.verification.infeasibleRunCount,...
    'failureClassificationsPersist',all(failureSensitivity.FailurePersists),...
    'status',V.verification.status);
save(fullfile(cfg.root,'results','data','final_verification.mat'),'final');
fid=fopen(fullfile(cfg.root,'results','data','final_verification.json'),'w');
fprintf(fid,'%s',jsonencode(rmfield(final,'codeAnalyzer'),'PrettyPrint',true)); fclose(fid);
close_system('six_dof_control',0);
fprintf('FINAL_EXECUTION_REPRODUCTION_VERIFICATION_PASSED: %s\n',final.status); diary off;
end
