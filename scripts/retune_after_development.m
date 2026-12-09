function retune_after_development()
% Reuse unchanged PID training at 0/1kg; extend it to 4kg. CTC is rerun.
cfg=setup_project(); diary(fullfile(cfg.root,'results','logs','payload_robust_tuning.txt'));
old=load(fullfile(cfg.root,'results','development_integral_ctc','tuning.mat'),'tuning');
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
build_model(cfg);
train=cfg; train.duration=6; train.reference.duration=6; train.reference.rampDuration=1.5;
train.reference.amplitude=.7*cfg.reference.amplitude; train.skipKinematics=true;
tuning=struct('mode',{},'scale',{},'cost',{},'data',{},'cfg',{}); best=[inf inf inf]; chosen={cfg.controller cfg.controller cfg.controller}; index=0;
for mode=1:3
    scales=[.75 1 1.3]; if mode==3, scales=[1 4 9 16]; end
    for scale=scales
        c=train;
        if mode<=2
            c.controller.pidKp=cfg.controller.pidKp*scale; c.controller.pidKd=cfg.controller.pidKd*sqrt(scale); c.controller.pidKi=cfg.controller.pidKi*scale;
            ix=find([old.tuning.mode]==mode & abs([old.tuning.scale]-scale)<1e-9,1);
            trials=old.tuning(ix).data; % same PID source, trajectory, sensors, 0/1kg
            masses=4;
        else
            c.controller.ctcKp=cfg.controller.ctcKp*scale; c.controller.ctcKd=cfg.controller.ctcKd*sqrt(scale);
            trials=struct('data',{},'payloadMass',{}); masses=[0 1 4];
        end
        for mass=masses
            c.plant.payloadMass=mass; fprintf('ROBUST_TUNE mode%d scale%g mass%g\n',mode,scale,mass);
            d=simulate_case(c,mode,nom);
            trials(end+1)=struct('data',d,'payloadMass',mass); %#ok<AGROW>
        end
        costs=zeros(1,numel(trials)); feasible=true;
        for k=1:numel(trials)
            d=trials(k).data;
            costs(k)=mean((d.q-d.qr).^2,'all')+1e-5*mean((d.tau./c.torqueLimit').^2,'all');
            feasible=feasible && max(abs(d.dq),[],'all')<3.14;
        end
        if mode==3
            c.plant.payloadMass=4; fprintf('ADAPTIVE_TRAINING_SPEED_CHECK scale%g\n',scale);
            safety=simulate_case(c,4,nom);
            fprintf('ADAPTIVE_TRAINING peakSpeed %.5g maxError %.5g finalMass %.4g\n',max(abs(safety.dq),[],'all'),max(abs(safety.q-safety.qr),[],'all'),safety.mhat(end));
            feasible=feasible && max(abs(safety.dq),[],'all')<3.14;
            save(fullfile(cfg.root,'results','data',sprintf('adaptive_training_scale_%g.mat',scale)),'safety','c');
        end
        cost=max(costs); if ~feasible, cost=inf; end
        index=index+1; tuning(index)=struct('mode',mode,'scale',scale,'cost',cost,'data',trials,'cfg',c); %#ok<AGROW>
        if cost<best(mode), best(mode)=cost; chosen{mode}=c.controller; end
    end
end
assert(all(isfinite(best)),'No feasible controller candidate.');
cfg.tunedPID=[chosen{1} chosen{2}]; cfg.controller.ctcKp=chosen{3}.ctcKp; cfg.controller.ctcKd=chosen{3}.ctcKd;
save(fullfile(cfg.root,'results','data','tuning.mat'),'tuning','cfg','best');
writetable(table([tuning.mode]',[tuning.scale]',[tuning.cost]','VariableNames',{'ControllerMode','GainScale','WorstTrainingCost'}),fullfile(cfg.root,'results','data','tuning_summary.csv'));
scenarios=scenario_matrix(cfg,nom.base); runs=struct([]);
save(fullfile(cfg.root,'results','data','all_runs.mat'),'runs','cfg','scenarios','-v7.3');
fprintf('PAYLOAD_ROBUST_TUNING_COMPLETE\n'); close_system('six_dof_control',0); diary off;
end
