function cfg = ext_config(root)
%EXT_CONFIG Extension configuration layered on config/project_config.m (which is not modified).
% Tuned gains reproduce the research study's final selections (see PROGRESS.md / tuning_summary.csv):
% PID and PID+gravity scale 1.3 (Kp*1.3, Kd*sqrt(1.3), Ki*1.3); computed torque scale 16
% (Kp*16, Kd*sqrt(16)); the payload-adaptive law shares the nominal-CTC gains.
if nargin<1, root=ext_root(); end
addpath(fullfile(root,'config'));
cfg=project_config(root);
cfg.controller.pidKp=cfg.controller.pidKp*1.3; cfg.controller.pidKd=cfg.controller.pidKd*sqrt(1.3);
cfg.controller.pidKi=cfg.controller.pidKi*1.3;
cfg.controller.ctcKp=cfg.controller.ctcKp*16; cfg.controller.ctcKd=cfg.controller.ctcKd*4;
e.qLower=[-180;-90;-120;-180;-60;-180]*pi/180;   % verified live-model joint envelope (interactive/live_config.m)
e.qUpper=[ 180; 60; -10; 180; 150; 180]*pi/180;
e.derate=0.9;                                    % planner uses 90% of study velocity/acceleration limits
e.vmax=e.derate*cfg.velocityLimit(:); e.amax=e.derate*cfg.accelerationLimit(:);
e.torqueMargin=0.90;                             % feasibility check keeps |tau| <= 90% of assumed limits
e.planClearance=0.02;                            % m, safety padding used by the planner
e.checkResolution=0.05;                          % rad, upper bound on joint step in edge checks
e.sigmaMin=0.05;                                 % singularity-awareness threshold (smallest singular value)
e.planPayloadMass=3;                             % kg; planning torque check uses this worst-case payload (assumed 32 N*m joint-3 limit cannot hold 4-5 kg at home with 10% margin)
e.detectionDelay=0.10;                           % s, simulated obstacle perception latency
e.tcpOffset=[0;0;0];                             % TCP = link6 flange frame (project convention)
cfg.ext=e;
end
