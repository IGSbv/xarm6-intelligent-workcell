function ctx = ext_collision_ctx(m,root,opts)
%EXT_COLLISION_CTX Collision context: link sphere covers, allowed-pair matrix, motion bounds.
% opts.padding (m, default 0), opts.payload (kg, >0 adds the payload sphere to link 6).
if nargin<2||isempty(root), root=ext_root(); end
if nargin<3, opts=struct; end
S=dlmread(fullfile(root,'ext','data','link_spheres.csv'));
ctx.m=m; ctx.link=S(:,1); ctx.c=S(:,2:4); ctx.r=S(:,5);
ctx.padding=getd(opts,'padding',0); ctx.payload=getd(opts,'payload',0);
if ctx.payload>0   % known payload geometry (sphere r=0.05 at COM); mass is unknown to the controller
    ctx.link(end+1)=6; ctx.c(end+1,:)=m.payloadCom'; ctx.r(end+1)=m.payloadSphereRadius;
end
acmFile=fullfile(root,'ext','data','acm_link_pairs.csv'); ctx.allowed=zeros(0,2);
if exist(acmFile,'file'), A=dlmread(acmFile); if ~isempty(A), ctx.allowed=A; end, end
n=numel(ctx.r); [ia,ib]=find(triu(true(n),1)); keep=false(size(ia));
for k=1:numel(ia)
    la=ctx.link(ia(k)); lb=ctx.link(ib(k));
    if abs(la-lb)<2, continue; end
    if ~isempty(ctx.allowed) && any(ctx.allowed(:,1)==min(la,lb) & ctx.allowed(:,2)==max(la,lb)), continue; end
    keep(k)=true;
end
ctx.pairA=ia(keep); ctx.pairB=ib(keep);
% Bound on sphere motion per radian of each joint j (conservative advancement).
t=zeros(1,6); for k=1:6, t(k)=norm(m.T0(1:3,4,k)); end
ctx.Rj=zeros(6,1);
for j=1:6
    for s=1:n
        L=ctx.link(s); if L<j, continue; end
        chain=0; for k=j+1:L, chain=chain+t(k); end
        ctx.Rj(j)=max(ctx.Rj(j),chain+norm(ctx.c(s,:))+ctx.r(s));
    end
end
end
function v=getd(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
