function cfg=live_config()
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'config'));
cfg=project_config(root);
cfg.Ts=0.02; % 50 Hz interactive servo/reference updates
cfg.solver.name='ode3'; cfg.solver.step=0.01; % verified against the 5 ms live plant
cfg.controller.ctcKp=64*ones(6,1); cfg.controller.ctcKd=16*ones(6,1);
cfg.controller.nominalPayload=0; cfg.plant.payloadMass=0;
cfg.interactive.lower=[-180;-90;-120;-180;-60;-180]*pi/180;
cfg.interactive.upper=[180;60;-10;180;150;180]*pi/180;
cfg.interactive.velocityLimit=0.35*ones(6,1);
cfg.interactive.accelerationLimit=0.6*ones(6,1);
cfg.interactive.refK=1.5;
cfg.interactive.visualize=true;
cfg.interactive.graphicsSampleTime=0.2; % 5 Hz graphics, separate from servo
cfg.interactive.enablePacing=true;
cfg.interactive.pacingRate=1;
cfg.interactive.maxTrackingError=0.5;
end
