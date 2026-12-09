function verification=verify_experiments(runs,nom)
% Numerical/structural checks plus a held-input sample-rate sensitivity test.
root=runs(1).cfg.root;
verification=struct; verification.runCount=numel(runs);
verification.allFinite=true; verification.jointLimitViolations=0;
verification.maximumActualJointSpeed_rad_s=0;
feasibility=struct('Scenario',{},'Controller',{},'PositionViolationSamples',{},...
    'SourceSpeedViolationSamples',{},'MaxActualSpeed_rad_s',{},'MaxJointError_rad',{},'Status',{});
lo=zeros(1,6); hi=lo; j=0;
for k=1:nom.base.NumBodies
    joint=nom.base.Bodies{k}.Joint;
    if ~strcmp(joint.Type,'fixed'), j=j+1; lo(j)=joint.PositionLimits(1); hi(j)=joint.PositionLimits(2); end
end
for k=1:numel(runs)
    d=runs(k).data; c=runs(k).cfg;
    assert(all(isfinite([d.q d.dq d.tau d.mhat]),'all'),'Nonfinite logged data.');
    positionSamples=sum(any(d.q<lo-1e-6 | d.q>hi+1e-6,2));
    speedSamples=sum(any(abs(d.dq)>3.14+1e-9,2));
    verification.jointLimitViolations=verification.jointLimitViolations+positionSamples;
    verification.maximumActualJointSpeed_rad_s=max(verification.maximumActualJointSpeed_rad_s,max(abs(d.dq),[],'all'));
    assert(all(abs(d.tau)<=c.torqueLimit'+1e-8,'all'),'Torque exceeds saturation.');
    assert(all(d.mhat>=c.estimator.minMass-1e-9 & d.mhat<=c.estimator.maxMass+1e-9),'Projection failed.');
    if d.mode==4
        assert(max(abs(diff(d.mhat))./diff(d.t))<=c.estimator.maxMassRate+1e-8,'Mass update exceeded its rate bound.');
    end
    peakError=max(abs(d.q-d.qr),[],'all');
    status='FEASIBLE';
    if positionSamples>0 || speedSamples>0 || peakError>=2, status='INFEASIBLE'; end
    feasibility(k)=struct('Scenario',string(runs(k).scenario),'Controller',string(runs(k).controller),...
        'PositionViolationSamples',positionSamples,'SourceSpeedViolationSamples',speedSamples,...
        'MaxActualSpeed_rad_s',max(abs(d.dq),[],'all'),'MaxJointError_rad',peakError,'Status',string(status));
end
verification.feasibility=feasibility;
verification.infeasibleRunCount=sum([feasibility.Status]=="INFEASIBLE");
verification.status='PASS';
if verification.infeasibleRunCount>0, verification.status='PASS_WITH_INFEASIBLE_RUNS'; end
writetable(struct2table(feasibility),fullfile(root,'results','data','feasibility_summary.csv'));
fprintf('FEASIBILITY_CHECK: %d/%d runs infeasible; these are retained failure outcomes.\n',verification.infeasibleRunCount,numel(runs));
verification.saturationObserved=any(arrayfun(@(r)r.metrics.SaturationFraction>0,runs));
assert(verification.saturationObserved,'Stress scenario did not exercise saturation.');
% Explicit MATLAB controller interface audit: no cfg.plant is passed.
c=simulation_context('get','controller');
assert(~isfield(c.cfg,'plant') && ~isfield(c,'plant') && ~isfield(c,'trueMass'));
verification.controllerHasNoGroundTruth=true;
verification.controllerMath=verify_controller_math(runs(1).cfg,nom);
% Compare the same four controllers at h and h/2; Ts and sensor noise held fixed.
ix=find(strcmp({runs.scenario},'payload_2kg'));
sens=struct([]);
for z=1:numel(ix)
    run=runs(ix(z)); c=run.cfg; c.solver.step=c.solver.step/2;
    fprintf('SENSITIVITY %s at h=%.5g\n',run.controller,c.solver.step);
    fine=simulate_case(c,z,nom); metric=compute_metrics(fine,c,nom.base);
    coarse=interp1(run.data.t,run.data.q,fine.t);
    entry=struct('Controller',string(run.controller),'CoarseStep_s',2*c.solver.step,...
        'FineStep_s',c.solver.step,'CoarseJointRMSE_rad',run.metrics.JointRMSE_Mean_rad,...
        'FineJointRMSE_rad',metric.JointRMSE_Mean_rad,...
        'MaxJointPathDifference_rad',max(abs(fine.q-coarse),[],'all'),...
        'RelativeRMSEChange',abs(metric.JointRMSE_Mean_rad-run.metrics.JointRMSE_Mean_rad)/max(1e-9,run.metrics.JointRMSE_Mean_rad));
    if z==1, sens=entry; else, sens(z)=entry; end %#ok<AGROW>
    save(fullfile(root,'results','data',sprintf('sensitivity_%d.mat',z)),'fine','c','metric');
end
writetable(struct2table(sens),fullfile(root,'results','data','solver_sensitivity.csv'));
verification.solverSensitivity=sens;
% Anti-windup ablation on the same stressed PID scenario.
ix=find(strcmp({runs.scenario},'reduced_torque_limits') & strcmp({runs.controller},'PID'),1);
c=runs(ix).cfg; c.controller.Kaw=zeros(6,1);
fprintf('ANTI_WINDUP_ABLATION PID disabled\n');
noAW=simulate_case(c,1,nom); enabled=runs(ix).data;
verification.antiwindup=struct('EnabledPeakIntegralNorm',max(enabled.integratorNorm),...
    'DisabledPeakIntegralNorm',max(noAW.integratorNorm));
save(fullfile(root,'results','data','antiwindup_ablation.mat'),'noAW','enabled','c');
save(fullfile(root,'results','data','verification.mat'),'verification');
fid=fopen(fullfile(root,'results','data','verification.json'),'w');
fprintf(fid,'%s',jsonencode(verification,'PrettyPrint',true)); fclose(fid);
fprintf('EXPERIMENT_EXECUTION_VERIFICATION_COMPLETE: %s\n',verification.status);
end
