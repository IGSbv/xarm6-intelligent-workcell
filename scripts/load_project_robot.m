function robot = load_project_robot(cfg,mass,massScale,inertiaScale,visuals)
% Mesh files describe appearance only. Dynamics come from URDF inertial tags.
if nargin<2, mass=0; end
if nargin<3, massScale=1; end
if nargin<4, inertiaScale=1; end
if nargin<5, visuals=false; end
root=fileparts(fileparts(mfilename('fullpath'))); % saved cfg.root is historical metadata
persistent template templatePath templateDate
if visuals, filename='xarm6.urdf'; else, filename='xarm6_dynamics.urdf'; end
path=fullfile(root,'robot','processed',filename); info=dir(path);
if isempty(template) || ~strcmp(templatePath,path) || templateDate~=info.datenum
    template=importrobot(path,'DataFormat','column','MeshPath',fullfile(root,'robot','meshes'));
    templatePath=path; templateDate=info.datenum;
end
robot=copy(template);
robot.Gravity=cfg.gravity;
for k=1:robot.NumBodies
    body=robot.Bodies{k};
    body.Mass=body.Mass*massScale;
    body.Inertia=body.Inertia*inertiaScale;
end
payload=rigidBody('study_payload');
payload.Joint=rigidBodyJoint('study_payload_fixed','fixed');
setFixedTransform(payload.Joint,eye(4));
payload.Mass=mass;
payload.CenterOfMass=cfg.payload.com;
payload.Inertia=mass*cfg.payload.inertiaPerKg;
if visuals && mass>0
    % Assumed spherical study payload: I/m = 2*r^2/5, r=0.05 m.
    % The small mounting spacer is visual only; its separate mass is omitted.
    addVisual(payload,'Cylinder',[0.008 0.03],trvec2tform([0 0 0.015]),'FaceColor',[0.4 0.4 0.4]);
    addVisual(payload,'Sphere',sqrt(2.5*cfg.payload.inertiaPerKg(1)),...
        trvec2tform(cfg.payload.com),'FaceColor',[0.85 0.25 0.12]);
end
addBody(robot,payload,cfg.endEffector);
end
