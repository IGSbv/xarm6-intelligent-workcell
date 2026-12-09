function data = simulate_case(cfg,mode,nom)
cfg.root=fileparts(fileparts(mfilename('fullpath'))); % relocate archived configurations
if nargin<3, nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1); end
mdl='six_dof_control';
if ~bdIsLoaded(mdl), load_system(fullfile(cfg.root,'models',[mdl '.slx'])); end
prepare_simulation(cfg,mode,nom);
out=sim(mdl,'SimulationMode','normal');
log=out.simlog;
v=log.signals.values;
data.t=log.time; data.q=v(:,1:6); data.dq=v(:,7:12);
data.qr=v(:,13:18); data.dqr=v(:,19:24); data.ddqr=v(:,25:30);
data.tau=v(:,31:36); data.disturbance=v(:,37:42); data.rawTorque=v(:,43:48);
data.mhat=v(:,49); data.integratorNorm=v(:,50);
data.trueMass=cfg.plant.payloadMass*ones(size(data.t));
data.mode=mode;
if ~isfield(cfg,'skipKinematics') || ~cfg.skipKinematics
    robot=nom.base;
    data.cartesianPosition=zeros(numel(data.t),3); data.cartesianReference=data.cartesianPosition;
    for k=1:numel(data.t)
        T=getTransform(robot,data.q(k,:)',cfg.endEffector); Tr=getTransform(robot,data.qr(k,:)',cfg.endEffector);
        data.cartesianPosition(k,:)=T(1:3,4)'; data.cartesianReference(k,:)=Tr(1:3,4)';
    end
end
assert(all(isfinite(v),'all'),'Simulation contains NaN/Inf.');
assert(max(abs(data.tau)-cfg.torqueLimit',[],'all')<1e-9,'Actuator limit violated.');
end
