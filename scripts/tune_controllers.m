function [cfg,tuning]=tune_controllers(cfg,nom)
% Small deterministic grid; validation trajectory and masses are held out.
train=cfg; train.duration=6; train.reference.duration=6;
train.reference.rampDuration=1.5;
train.skipKinematics=true;
train.reference.amplitude=0.7*cfg.reference.amplitude;
% Joint PID coefficients are scaled together. Both PID baselines are tuned.
tuning=struct('mode',{},'scale',{},'cost',{},'data',{},'cfg',{}); best=[inf inf inf]; bestCfg={cfg cfg cfg}; ix=0;
for mode=1:3
    scales=[0.75 1 1.3];
    if mode==3, scales=[1 4 9 16]; end
    for scale=scales
        c=train;
        if mode<=2
            c.controller.pidKp=cfg.controller.pidKp*scale;
            c.controller.pidKd=cfg.controller.pidKd*sqrt(scale);
            c.controller.pidKi=cfg.controller.pidKi*scale;
        else
            c.controller.ctcKp=cfg.controller.ctcKp*scale;
            c.controller.ctcKd=cfg.controller.ctcKd*sqrt(scale);
            c.controller.ctcKi=cfg.controller.ctcKi*scale;
        end
        masses=[0 1 4]; costs=zeros(1,3); trials=repmat(struct('data',struct(),'payloadMass',0),1,3);
        for mi=1:3
            c.plant.payloadMass=masses(mi);
            fprintf('TUNE mode %d scale %.2f payload %g kg\n',mode,scale,c.plant.payloadMass);
            d=simulate_case(c,mode,nom);
            assert(max(abs(d.dq),[],'all')<3.14,'Training joint speed exceeds source limit.');
            % Training-only robust objective, evaluated at both light and loaded plant.
            costs(mi)=mean((d.q-d.qr).^2,'all')+1e-5*mean((d.tau./c.torqueLimit').^2,'all');
            trials(mi).data=d; trials(mi).payloadMass=c.plant.payloadMass;
        end
        score=max(costs);
        if mode==3
            c.plant.payloadMass=4; safety=simulate_case(c,4,nom);
            if max(abs(safety.dq),[],'all')>=3.14, score=inf; end
        end
        ix=ix+1; tuning(ix)=struct('mode',mode,'scale',scale,'cost',score,'data',trials,'cfg',c); %#ok<AGROW>
        if score<best(mode), best(mode)=score; bestCfg{mode}=c; end
    end
end
% Store per-mode PID settings; adaptive gets the same gains as nominal CTC.
cfg.tunedPID(1)=bestCfg{1}.controller;
cfg.tunedPID(2)=bestCfg{2}.controller;
cfg.controller.ctcKp=bestCfg{3}.controller.ctcKp;
cfg.controller.ctcKd=bestCfg{3}.controller.ctcKd;
cfg.controller.ctcKi=bestCfg{3}.controller.ctcKi;
save(fullfile(cfg.root,'results','data','tuning.mat'),'tuning','cfg','best');
writetable(table([tuning.mode]',[tuning.scale]',[tuning.cost]','VariableNames',{'ControllerMode','GainScale','WorstTrainingCost'}),fullfile(cfg.root,'results','data','tuning_summary.csv'));
fprintf('TUNING_COMPLETE best costs: %.5g %.5g %.5g\n',best);
end
