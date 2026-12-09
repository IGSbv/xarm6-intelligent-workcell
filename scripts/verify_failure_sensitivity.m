function tableOut=verify_failure_sensitivity(root)
% Recheck difficult failure outcomes, not only the feasible 2kg comparison.
cfg=setup_project(); if nargin<1, root=cfg.root; end
cfg.root=root;
diary(fullfile(root,'results','logs','failure_sensitivity.txt'));
S=load(fullfile(root,'results','data','all_runs.mat'),'runs'); runs=S.runs;
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
mdl='six_dof_control'; wasLoaded=bdIsLoaded(mdl);
load_system(fullfile(root,'models',[mdl '.slx']));
targets={'payload_4kg','Estimated_payload_CTC';'reduced_torque_limits','PID';...
    'reduced_torque_limits','Computed_torque';'reduced_torque_limits','Estimated_payload_CTC'};
lo=zeros(1,6); hi=lo; j=0;
for k=1:nom.base.NumBodies
    joint=nom.base.Bodies{k}.Joint;
    if ~strcmp(joint.Type,'fixed'), j=j+1; lo(j)=joint.PositionLimits(1); hi(j)=joint.PositionLimits(2); end
end
rows=struct([]);
for k=1:size(targets,1)
    index=find(strcmp({runs.scenario},targets{k,1}) & strcmp({runs.controller},targets{k,2}),1);
    run=runs(index); c=run.cfg; c.root=root; c.solver.step=c.solver.step/2;
    names={'PID','PID_gravity','Computed_torque','Estimated_payload_CTC'}; mode=find(strcmp(names,run.controller));
    fprintf('FAILURE_SENSITIVITY %s / %s h=%.5g\n',run.scenario,run.controller,c.solver.step);
    fine=simulate_case(c,mode,nom);
    pos=sum(any(fine.q<lo-1e-6 | fine.q>hi+1e-6,2));
    speed=max(abs(fine.dq),[],'all'); err=max(abs(fine.q-fine.qr),[],'all');
    row=struct('Scenario',string(run.scenario),'Controller',string(run.controller),...
        'CoarseStep_s',2*c.solver.step,'FineStep_s',c.solver.step,...
        'CoarseMaxSpeed_rad_s',max(abs(run.data.dq),[],'all'),'FineMaxSpeed_rad_s',speed,...
        'FinePositionViolationSamples',pos,'FineMaxError_rad',err,...
        'FailurePersists',double(pos>0 || speed>3.14 || err>=2));
    if k==1, rows=row; else, rows(k)=row; end %#ok<AGROW>
    save(fullfile(root,'results','data',sprintf('failure_sensitivity_%d.mat',k)),'fine','c','row');
    writetable(struct2table(rows),fullfile(root,'results','data','failure_sensitivity.csv'));
end
tableOut=struct2table(rows);
fprintf('FAILURE_SENSITIVITY_COMPLETE %d/%d classifications persist\n',sum(tableOut.FailurePersists),height(tableOut));
if ~wasLoaded, close_system(mdl,0); end
diary off;
end
