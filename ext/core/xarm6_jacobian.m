function [J,p] = xarm6_jacobian(m,q,tcpOffset)
%XARM6_JACOBIAN 6x6 world-frame geometric Jacobian [Jv;Jw] of the link6 frame
% plus an optional tool-frame offset (3x1, default zero).
if nargin<3, tcpOffset=zeros(3,1); end
T=xarm6_fk(m,q); R6=T(1:3,1:3,6); p=T(1:3,4,6)+R6*tcpOffset(:);
J=zeros(6,6);
for i=1:6
    z=T(1:3,3,i); o=T(1:3,4,i);
    J(1:3,i)=cross(z,p-o); J(4:6,i)=z;
end
end
