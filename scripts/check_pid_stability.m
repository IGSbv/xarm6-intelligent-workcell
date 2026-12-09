function stability = check_pid_stability(cfg)
% Local sampled linearization, including the velocity-filter dynamics.
% Linear check screens tuning candidates; nonlinear runs remain decisive.
robot=load_project_robot(cfg,0); q=cfg.q0; M=massMatrix(robot,q);
D=diag(cfg.controller.pidKd); K=diag(cfg.controller.pidKp); I=diag(cfg.controller.pidKi);
F=diag(cfg.friction.viscous+cfg.friction.coulomb/cfg.friction.smoothingVelocity);
Ac=[zeros(6) eye(6);zeros(6) -M\F]; Bc=[zeros(6);M\eye(6)];
E=expm([Ac Bc; zeros(6,18)]*cfg.Ts); A=E(1:12,1:12); B=E(1:12,13:18);
a=1-exp(-2*pi*cfg.sensor.velocityFilterHz*cfg.Ts);
% state [q,dq,xi,dqFilteredPrevious]; torque=-Kq-aD*dq+Ixi-(1-a)D*dqf.
feedback=[-K -a*D I -(1-a)*D];
Ad=[A zeros(12)]+B*feedback;
Ad=[Ad; -cfg.Ts*eye(6) zeros(6) eye(6) zeros(6);zeros(6) a*eye(6) zeros(6) (1-a)*eye(6)];
stability=struct('maxDiscretePoleMagnitude',max(abs(eig(Ad))),...
    'maxDampingRate',max(eig(M\D)),'Ts',cfg.Ts,'massMatrix',M);
disp(stability);
end
