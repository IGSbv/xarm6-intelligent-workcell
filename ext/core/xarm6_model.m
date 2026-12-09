function m = xarm6_model(root)
%XARM6_MODEL Parse robot/processed/xarm6_dynamics.urdf with base MATLAB only.
% No Robotics System Toolbox objects are used, so the kinematic and dynamic
% core can be tested independently of rigidBodyTree. Units: m, rad, kg, N*m.
% Joint i frame = parent frame * T0(:,:,i) * Rz(q_i); link i is attached to it.
if nargin<1, root=ext_root(); end
txt=fileread(fullfile(root,'robot','processed','xarm6_dynamics.urdf'));
txt=strrep(txt,sprintf('\r'),'');
jt=regexp(txt,'<joint name="(\w+)" type="(\w+)">(.*?)</joint>','tokens');
lk=regexp(txt,'<link name="(\w+)">(.*?)</link>','tokens');
m.T0=zeros(4,4,6); m.axis=zeros(3,6); m.lower=zeros(6,1); m.upper=zeros(6,1);
m.vmaxVendor=zeros(6,1); m.effortVendor=zeros(6,1);
k=0;
for i=1:numel(jt)
    if ~strcmp(jt{i}{2},'revolute'), continue; end
    k=k+1; b=jt{i}{3};
    xyz=attr(b,'<origin xyz="([^"]*)"'); rpy=attr(b,'rpy="([^"]*)"');
    T=eye(4); T(1:3,1:3)=rpy2rot(rpy); T(1:3,4)=xyz; m.T0(:,:,k)=T;
    m.axis(:,k)=attr(b,'<axis xyz="([^"]*)"');
    m.lower(k)=attr(b,'lower="([^"]*)"'); m.upper(k)=attr(b,'upper="([^"]*)"');
    m.vmaxVendor(k)=attr(b,'velocity="([^"]*)"'); m.effortVendor(k)=attr(b,'effort="([^"]*)"');
end
assert(k==6,'xarm6_model:joints','Expected six revolute joints, found %d.',k);
assert(all(all(abs(m.axis-repmat([0;0;1],1,6))<1e-12)),'All joint axes are expected to be local z.');
m.mass=zeros(1,6); m.com=zeros(3,6); m.I=zeros(3,3,6); n=0;
for i=1:numel(lk)
    name=lk{i}{1}; if isempty(regexp(name,'^link[1-6]$','once')), continue; end
    idx=str2double(name(5)); b=lk{i}{2}; n=n+1;
    m.mass(idx)=attr(b,'<mass value="([^"]*)"'); m.com(:,idx)=attr(b,'<origin xyz="([^"]*)"');
    v=@(a) attr(b,[a '="([^"]*)"']);
    m.I(:,:,idx)=[v('ixx') v('ixy') v('ixz'); v('ixy') v('iyy') v('iyz'); v('ixz') v('iyz') v('izz')];
end
assert(n==6);
% Payload: rigid body at the link6 frame, COM [0 0 0.08] m, 0.001 kg*m^2 per kg (project_config).
% CONVENTION FINDING: rigidBody.Inertia is relative to the BODY frame, so the research plant
% (load_project_robot) holds 0.001*mass about the flange origin, i.e. 0.001-|c|^2 = -0.0054 kg*m^2/kg
% about the payload COM (physically inconsistent, torque effect < 0.3%). Validated against the
% recorded Simulink plant (residual 3e-4 N*m vs 7e-2 N*m for the 'physical' convention).
% Default 'as_implemented' reproduces the verified plant; 'physical' uses 0.001 about the COM.
m.payloadCom=[0;0;0.08]; m.payloadSphereRadius=0.05;
m=xarm6_payload_convention(m,'as_implemented');
m.lower_vendor=m.lower; m.upper_vendor=m.upper;
m.gravity=[0;0;-9.81];
end
function v=attr(b,pat)
t=regexp(b,pat,'tokens','once'); assert(~isempty(t),'xarm6_model:parse','Pattern not found: %s',pat);
v=sscanf(t{1},'%f'); 
end
function R=rpy2rot(r)
cr=cos(r(1)); sr=sin(r(1)); cp=cos(r(2)); sp=sin(r(2)); cy=cos(r(3)); sy=sin(r(3));
R=[cy -sy 0; sy cy 0; 0 0 1]*[cp 0 sp; 0 1 0; -sp 0 cp]*[1 0 0; 0 cr -sr; 0 sr cr];
end
