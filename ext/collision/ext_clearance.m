function [cl,info] = ext_clearance(ctx,world,q,includeSelf)
%EXT_CLEARANCE Minimum signed separation (m) between robot sphere covers and the environment.
% Negative = penetration of the (conservative) sphere cover. info.env, info.self, info.P (sphere
% centres), and the worst environment sphere index are returned. ctx.padding inflates robot spheres
% for environment checks only (self-collision uses the un-padded covers).
if nargin<4, includeSelf=true; end
T=xarm6_fk(ctx.m,q); n=numel(ctx.r); P=zeros(n,3);
for s=1:n
    L=ctx.link(s);
    if L==0, P(s,:)=ctx.c(s,:); else, P(s,:)=(T(1:3,1:3,L)*ctx.c(s,:)'+T(1:3,4,L))'; end
end
r=ctx.r+ctx.padding; env=inf; worst=0;
% ground plane and table (the fixed base, link 0, is mounted on the table)
d=P(:,3)-r-world.groundZ; [v,i]=min(d); if v<env, env=v; worst=i; end
mask=ctx.link~=0;
if any(mask), d=boxsd(P(mask,:),world.table.center,world.table.half,world.table.yaw)-r(mask);
    [v,i]=min(d); idx=find(mask); if v<env, env=v; worst=idx(i); end, end
for k=1:numel(world.obstacles)
    o=world.obstacles(k); if ~o.active, continue; end
    if strcmp(o.type,'sphere')
        d=sqrt(sum((P-repmat(o.center',n,1)).^2,2))-o.radius-r;
    else
        d=boxsd(P,o.center,o.half,o.yaw)-r;
    end
    [v,i]=min(d); if v<env, env=v; worst=i; end
end
self=inf;
if includeSelf && ~isempty(ctx.pairA)
    D=P(ctx.pairA,:)-P(ctx.pairB,:); d=sqrt(sum(D.^2,2))-ctx.r(ctx.pairA)-ctx.r(ctx.pairB); self=min(d); % padding is environment-only
end
cl=min(env,self); info=struct('env',env,'self',self,'P',P,'worstSphere',worst);
end
function sd=boxsd(P,c,h,yaw)
cy=cos(yaw); sy=sin(yaw); Rt=[cy sy 0; -sy cy 0; 0 0 1];   % world -> box frame
L=(P-repmat(c(:)',size(P,1),1))*Rt'; Q=abs(L)-repmat(h(:)',size(P,1),1);
out=sqrt(sum(max(Q,0).^2,2)); ins=min(max(Q,[],2),0); sd=out+ins;
end
