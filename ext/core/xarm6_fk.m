function [T,Ttool] = xarm6_fk(m,q)
%XARM6_FK World-frame transforms of joint/link frames 1..6 (base frame = world).
% T(:,:,i) is link i's frame. Ttool = link6 flange frame (project end effector).
q=q(:); T=zeros(4,4,6); P=eye(4);
for i=1:6
    c=cos(q(i)); s=sin(q(i)); Rz=[c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
    P=P*m.T0(:,:,i)*Rz; T(:,:,i)=P;
end
Ttool=T(:,:,6);
end
