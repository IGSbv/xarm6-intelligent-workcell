function audit=audit_final_dataset()
% Behavioral provenance audit; no tuning or plant simulation is repeated.
cfg=setup_project(); root=cfg.root;
diary(fullfile(root,'results','logs','resume_dataset_audit.txt'));
S=load(fullfile(root,'results','data','all_runs.mat'),'runs','scenarios','cfg');
runs=S.runs;
scenarios={'nominal_no_payload','payload_0p5kg','payload_2kg','payload_4kg',...
    'wrong_nominal_payload','disturbance_pulse','reduced_torque_limits',...
    'noisy_sensors','plant_parameter_mismatch','cartesian_circle'};
controllers={'PID','PID_gravity','Computed_torque','Estimated_payload_CTC'};
expected=strings(1,40); j=0;
for s=1:10, for mode=1:4, j=j+1; expected(j)=string(scenarios{s})+"|"+controllers{mode}; end, end
keys=string({runs.scenario})+"|"+string({runs.controller});
assert(numel(runs)==40 && numel(unique(keys))==40 && isequal(sort(keys),sort(expected)),'Dataset keys differ.');
summary=readtable(fullfile(root,'results','data','metrics_summary.csv'),'TextType','string');
feasibility=readtable(fullfile(root,'results','data','feasibility_summary.csv'),'TextType','string');
assert(height(summary)==40 && height(feasibility)==40);
assert(numel(unique(summary.Scenario+"|"+summary.Controller))==40);
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
lo=zeros(1,6); hi=lo; j=0;
for b=1:nom.base.NumBodies
    joint=nom.base.Bodies{b}.Joint;
    if ~strcmp(joint.Type,'fixed'), j=j+1; lo(j)=joint.PositionLimits(1); hi(j)=joint.PositionLimits(2); end
end
rows=struct([]); maxOutput=0; maxMass=0; maxRef=0; maxMetric=0; failures=0;
for k=1:40
    run=runs(k); d=run.data; c=run.cfg; mode=find(strcmp(controllers,run.controller));
    relative=fullfile('results','data',[run.scenario '_' run.controller '.mat']);
    P=load(fullfile(root,relative),'d','c','m');
    assert(isequaln(P.d,d) && isequaln(P.c,c),'Aggregate/per-case mismatch: %s',relative);
    si=find(strcmp({S.scenarios.name},run.scenario));
    canonical=apply_mode_tuning(S.scenarios(si).cfg,mode);
    c.root=root; canonical.root=root;
    assert(isequaln(c,canonical),'Case configuration differs from final scenario: %s',relative);
    assert(c.Ts==.01 && c.solver.step==.005 && strcmp(c.solver.name,'ode3'));
    assert(strcmp(c.reference.id,'heldout_joint_v2') && all(c.controller.ctcKi==0) && c.estimator.maxMassRate==2);
    assert(all(c.controller.ctcKp==1024) && all(c.controller.ctcKd==64) && d.mode==mode);
    assert(numel(d.t)==1201 && abs(d.t(end)-12)<1e-10);
    values=[d.q d.dq d.qr d.dqr d.ddqr d.tau d.rawTorque d.disturbance d.mhat];
    assert(all(isfinite(values),'all'),'Nonfinite saved signal.');
    clipped=max(-c.torqueLimit',min(c.torqueLimit',d.rawTorque));
    assert(max(abs(clipped-d.tau),[],'all')<1e-10,'Saved actuator clipping differs.');
    assert(all(d.trueMass==c.plant.payloadMass),'Evaluation truth labels differ.');
    cc=struct('Ts',c.Ts,'controller',c.controller,'sensor',c.sensor,'estimator',c.estimator,'friction',c.friction);
    assert(~isfield(cc,'plant') && ~isfield(cc,'trueMass') && ~isfield(cc,'root'));
    rng(c.seed,'twister'); n=ceil(c.duration/c.Ts)+2;
    noise=[c.sensor.encoderNoiseStd*randn(n,6),c.sensor.velocityNoiseStd*randn(n,6),c.sensor.torqueNoiseStd*randn(n,6)];
    state=initial_controller_state(c.q0,cc); outputError=0; massError=0; refError=0;
    for z=1:numel(d.t)
        ni=max(1,min(n,round(d.t(z)/c.Ts)+1));
        q=d.q(z,:)'+noise(ni,1:6)'; dq=d.dq(z,:)'+noise(ni,7:12)';
        ref=[d.qr(z,:)';d.dqr(z,:)';d.ddqr(z,:)'];
        out=control_output(mode,q,dq,ref,state,nom,cc);
        outputError=max(outputError,max(abs(out-d.rawTorque(z,:)')));
        massError=max(massError,abs(state(25)-d.mhat(z)));
        refError=max(refError,max(abs(reference_trajectory(d.t(z),c)-ref)));
        if z==1, previousTorque=zeros(6,1); else, previousTorque=d.tau(z-1,:)'; end
        state=control_update(mode,q,dq,previousTorque,ref,state,nom,cc,previousTorque+noise(ni,13:18)');
    end
    assert(outputError<1e-8 && massError<1e-10 && refError<1e-9,'Final-code replay mismatch: %s',relative);
    maxOutput=max(maxOutput,outputError); maxMass=max(maxMass,massError); maxRef=max(maxRef,refError);
    position=sum(any(d.q<lo-1e-6 | d.q>hi+1e-6,2)); speed=sum(any(abs(d.dq)>3.14+1e-9,2));
    peakError=max(abs(d.q-d.qr),[],'all'); bad=position>0 || speed>0 || peakError>=2; failures=failures+bad;
    f=feasibility(feasibility.Scenario==run.scenario & feasibility.Controller==run.controller,:);
    assert(height(f)==1 && f.PositionViolationSamples==position && f.SourceSpeedViolationSamples==speed);
    assert((f.Status=="INFEASIBLE")==bad,'Feasibility status mismatch.');
    jointRMSE=mean(sqrt(trapz(d.t,(d.q-d.qr).^2,1)/(d.t(end)-d.t(1))));
    cartRMSE=sqrt(trapz(d.t,sum((d.cartesianPosition-d.cartesianReference).^2,2))/(d.t(end)-d.t(1)));
    m=summary(summary.Scenario==run.scenario & summary.Controller==run.controller,:);
    metricError=max(abs([jointRMSE-m.JointRMSE_Mean_rad,cartRMSE-m.CartesianPositionRMSE_m]));
    assert(metricError<1e-10); maxMetric=max(maxMetric,metricError);
    row=struct('Scenario',string(run.scenario),'Controller',string(run.controller),...
        'MaxFinalCodeTorqueReplayError_Nm',outputError,'MaxMassReplayError_kg',massError,...
        'MaxReferenceReplayError',refError,'MetricRecomputeError',metricError,...
        'PositionViolationSamples',position,'SpeedViolationSamples',speed,'Infeasible',double(bad),...
        'CaseFileSHA256',string(fileHash(fullfile(root,relative))),'ConfigurationSHA256',string(textHash(jsonencode(rmfield(c,'root')))));
    if k==1, rows=row; else, rows(k)=row; end %#ok<AGROW>
    fprintf('AUDIT %02d/40 %s / %s torqueReplay %.3g massReplay %.3g\n',k,run.scenario,run.controller,outputError,massError);
    writetable(struct2table(rows),fullfile(root,'results','data','resume_controller_replay_audit.csv'));
end
assert(failures==5);
nominal=summary(summary.Scenario=="payload_2kg" & summary.Controller=="Computed_torque",:);
adaptive=summary(summary.Scenario=="payload_2kg" & summary.Controller=="Estimated_payload_CTC",:);
circle=summary(summary.Scenario=="cartesian_circle" & summary.Controller=="Estimated_payload_CTC",:);
sourceFiles={'controllers/control_output.m','controllers/control_update.m','controllers/initial_controller_state.m',...
    'models/controller_sfun.m','models/plant_sfun.m','models/reference_sfun.m','models/simulation_context.m',...
    'scripts/prepare_simulation.m','scripts/load_project_robot.m','scripts/reference_trajectory.m','config/project_config.m','robot/processed/xarm6_dynamics.urdf'};
sources=struct('path',{},'sha256',{});
for k=1:numel(sourceFiles), sources(k)=struct('path',sourceFiles{k},'sha256',fileHash(fullfile(root,sourceFiles{k}))); end
audit=struct('status','PASS','uniqueCases',40,'feasibleCases',35,'infeasibleCases',5,...
    'maxTorqueReplayError_Nm',maxOutput,'maxMassReplayError_kg',maxMass,'maxReferenceReplayError',maxRef,...
    'maxMetricRecomputeError',maxMetric,'jointRMSEImprovement_2kg_percent',100*(1-adaptive.JointRMSE_Mean_rad/nominal.JointRMSE_Mean_rad),...
    'circleCartesianRMSE_mm',1000*circle.CartesianPositionRMSE_m,'sources',sources,...
    'provenanceMethod','All saved final-state controller requests and estimator histories replayed using current code; saved final configs and worker logs cross-checked. Original runs did not stamp per-run source hashes.');
save(fullfile(root,'results','data','resume_dataset_audit.mat'),'audit','rows');
fid=fopen(fullfile(root,'results','data','resume_dataset_audit.json'),'w'); fprintf(fid,'%s',jsonencode(audit,'PrettyPrint',true)); fclose(fid);
fprintf('RESUME_DATASET_AUDIT_PASSED: 40 unique final-code cases, 35 feasible / 5 infeasible\n'); diary off;
end
function hash=fileHash(path)
fid=fopen(path,'rb'); bytes=fread(fid,inf,'*uint8'); fclose(fid); hash=byteHash(bytes);
end
function hash=textHash(value)
hash=byteHash(unicode2native(value,'UTF-8'));
end
function hash=byteHash(bytes)
md=java.security.MessageDigest.getInstance('SHA-256'); md.update(typecast(uint8(bytes(:)),'int8'));
hash=lower(reshape(dec2hex(typecast(int8(md.digest()),'uint8'),2).',1,[]));
end
