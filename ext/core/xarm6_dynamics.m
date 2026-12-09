function varargout = xarm6_dynamics(op,m,q,varargin)
%XARM6_DYNAMICS Independent rigid-body dynamics (recursive Newton-Euler, world frame).
%   tau = xarm6_dynamics('inverse',m,q,dq,ddq,payloadMass)   % includes gravity
%   M   = xarm6_dynamics('mass',m,q,payloadMass)
%   ddq = xarm6_dynamics('forward',m,q,dq,tau,payloadMass)  % tau = net joint torque
%   g   = xarm6_dynamics('gravity',m,q,payloadMass)
% Payload (kg) is a rigid body at the link6 frame: COM m.payloadCom, inertia
% m.payloadInertiaPerKg*mass about its own COM (project study assumption).
% This is NOT the rigidBodyTree plant; it is an independent implementation used
% for portable tests, feasibility checks and the Octave surrogate simulation.
switch op
    case 'inverse'
        dq=varargin{1}(:); ddq=varargin{2}(:); pm=varargin{3};
        geo=geometry(m,q,pm); varargout{1}=rne(geo,dq,ddq,-m.gravity);
    case 'gravity'
        geo=geometry(m,q,varargin{1}); varargout{1}=rne(geo,zeros(6,1),zeros(6,1),-m.gravity);
    case 'mass'
        geo=geometry(m,q,varargin{1}); varargout{1}=massmat(geo);
    case 'forward'
        dq=varargin{1}(:); tau=varargin{2}(:); pm=varargin{3};
        geo=geometry(m,q,pm); z=zeros(6,1);
        M=massmat(geo); h=rne(geo,dq,z,-m.gravity);
        varargout{1}=M\(tau(:)-h);
    otherwise, error('xarm6_dynamics:op','Unknown operation.');
end
end

function geo = geometry(m,q,pm)
[T,~]=xarm6_fk(m,q); geo.R=T(1:3,1:3,:); geo.o=squeeze(T(1:3,4,:));
geo.z=squeeze(T(1:3,3,:)); geo.M=m.mass; geo.rc=zeros(3,6); geo.Iw=zeros(3,3,6);
for i=1:6
    Mi=m.mass(i); c=m.com(:,i); Ii=m.I(:,:,i);
    if i==6 && pm>0   % composite link6 + payload about the composite COM
        mp=pm; cp=m.payloadCom; Ip=m.payloadInertiaPerKg*mp;
        Mi=m.mass(6)+mp; cc=(m.mass(6)*c+mp*cp)/Mi;
        d1=c-cc; d2=cp-cc;
        Ii=Ii+m.mass(6)*(dot(d1,d1)*eye(3)-d1*d1')+Ip+mp*(dot(d2,d2)*eye(3)-d2*d2');
        c=cc;
    end
    geo.M(i)=Mi; geo.rc(:,i)=geo.R(:,:,i)*c;
    geo.Iw(:,:,i)=geo.R(:,:,i)*Ii*geo.R(:,:,i)';
end
end

function M = massmat(geo)
% M = sum_i m_i Jvc_i'Jvc_i + Jw_i' Iw_i Jw_i   (COM Jacobians, world frame)
M=zeros(6,6);
for i=1:6
    Z=geo.z(:,1:i); pc=geo.o(:,i)+geo.rc(:,i); D=repmat(pc,1,i)-geo.o(:,1:i);
    Jv=[Z(2,:).*D(3,:)-Z(3,:).*D(2,:); Z(3,:).*D(1,:)-Z(1,:).*D(3,:); Z(1,:).*D(2,:)-Z(2,:).*D(1,:)];
    M(1:i,1:i)=M(1:i,1:i)+geo.M(i)*(Jv'*Jv)+Z'*geo.Iw(:,:,i)*Z;
end
M=0.5*(M+M');
end

function tau = rne(geo,dq,ddq,a0)
% Inline cross products (cx) for speed; identical math to the textbook recursion.
F=zeros(3,6); N=zeros(3,6);
wp=[0;0;0]; alp=[0;0;0]; ap=a0; op=geo.o(:,1);
for i=1:6
    z=geo.z(:,i); r=geo.o(:,i)-op; rc=geo.rc(:,i); zd=z*dq(i);
    c1=[alp(2)*r(3)-alp(3)*r(2); alp(3)*r(1)-alp(1)*r(3); alp(1)*r(2)-alp(2)*r(1)];
    t=[wp(2)*r(3)-wp(3)*r(2); wp(3)*r(1)-wp(1)*r(3); wp(1)*r(2)-wp(2)*r(1)];
    c2=[wp(2)*t(3)-wp(3)*t(2); wp(3)*t(1)-wp(1)*t(3); wp(1)*t(2)-wp(2)*t(1)];
    ai=ap+c1+c2;
    wi=wp+zd;
    c3=[wp(2)*zd(3)-wp(3)*zd(2); wp(3)*zd(1)-wp(1)*zd(3); wp(1)*zd(2)-wp(2)*zd(1)];
    ali=alp+z*ddq(i)+c3;
    c4=[ali(2)*rc(3)-ali(3)*rc(2); ali(3)*rc(1)-ali(1)*rc(3); ali(1)*rc(2)-ali(2)*rc(1)];
    t=[wi(2)*rc(3)-wi(3)*rc(2); wi(3)*rc(1)-wi(1)*rc(3); wi(1)*rc(2)-wi(2)*rc(1)];
    c5=[wi(2)*t(3)-wi(3)*t(2); wi(3)*t(1)-wi(1)*t(3); wi(1)*t(2)-wi(2)*t(1)];
    acc=ai+c4+c5; Fi=geo.M(i)*acc; F(:,i)=Fi;
    Iw=geo.Iw(:,:,i); Iwv=Iw*wi;
    c6=[wi(2)*Iwv(3)-wi(3)*Iwv(2); wi(3)*Iwv(1)-wi(1)*Iwv(3); wi(1)*Iwv(2)-wi(2)*Iwv(1)];
    N(:,i)=Iw*ali+c6;
    wp=wi; alp=ali; ap=ai; op=geo.o(:,i);
end
tau=zeros(6,1); f=[0;0;0]; n=[0;0;0];
for i=6:-1:1
    if i<6, rn=geo.o(:,i+1)-geo.o(:,i); else, rn=[0;0;0]; end
    rc=geo.rc(:,i); Fi=F(:,i);
    cA=[rc(2)*Fi(3)-rc(3)*Fi(2); rc(3)*Fi(1)-rc(1)*Fi(3); rc(1)*Fi(2)-rc(2)*Fi(1)];
    cB=[rn(2)*f(3)-rn(3)*f(2); rn(3)*f(1)-rn(1)*f(3); rn(1)*f(2)-rn(2)*f(1)];
    n=N(:,i)+cA+n+cB; f=Fi+f; tau(i)=geo.z(:,i)'*n;
end
end
