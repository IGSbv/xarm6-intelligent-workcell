function path = ext_shortcut(ctx,world,path,nIter,seed)
%EXT_SHORTCUT Shortcut smoothing that preserves the clearance requirement and minimises waypoints.
% (1) random shortcuts between points drawn uniformly along joint-space arclength, (2) exact removal
% of collinear vertices after every success (the path is unchanged, only redundant stops disappear),
% (3) a greedy visibility pass linking each vertex to the farthest vertex it sees. Every new edge is
% validated with ext_edge_valid, so ctx.padding clearance holds on the returned straight segments.
ext_rng('seed',seed); path=merge_collinear(path);
for it=1:nIter
    K=size(path,2); if K<=2, break; end
    seg=sqrt(sum(diff(path,1,2).^2,1)); cum=[0 cumsum(seg)]; L=cum(end);
    u=sort(ext_rng('uniform',2))*L; if u(2)-u(1)<1e-3, continue; end
    [pa,ia]=at(path,cum,u(1)); [pb,ib]=at(path,cum,u(2));
    if ib<=ia && norm(pa-pb)<1e-9, continue; end
    if ext_edge_valid(ctx,world,pa,pb), path=merge_collinear([path(:,1:ia) pa pb path(:,ib+1:end)]); end
end
i=1;                      % greedy visibility pass
while i<size(path,2)-1
    K=size(path,2); moved=false;
    for j=K:-1:i+2
        if ext_edge_valid(ctx,world,path(:,i),path(:,j)), path=[path(:,1:i) path(:,j:end)]; moved=true; break; end
    end
    i=i+1;
end
path=merge_collinear(path);
end
function p=merge_collinear(p)
keep=[true sqrt(sum(diff(p,1,2).^2,1))>1e-9]; p=p(:,keep); k=2;
while k<size(p,2)
    a=p(:,k)-p(:,k-1); b=p(:,k+1)-p(:,k);
    if dot(a,b)>=(1-1e-9)*norm(a)*norm(b), p(:,k)=[]; else, k=k+1; end
end
end
function [p,i]=at(path,cum,s)
i=find(cum<=s,1,'last'); if i>=numel(cum), i=numel(cum)-1; end
f=(s-cum(i))/max(cum(i+1)-cum(i),1e-12); p=path(:,i)+f*(path(:,i+1)-path(:,i));
end
